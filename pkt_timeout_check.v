// =============================================================================
// pkt_timeout_check.v
// 功能：基于QPN的超时检测模块，集成XPM RAM和FIFO管理
// 从pkt_send.v中提取的独立模块，增加可配置超时阈值寄存器
//
// 超时后触发重传: 输出 retransmit_qpn(retransmit_full_qpn) + retransmit_s_una(PSN)
// 供 pkt_send 通过 CAM 恢复 WQE_ID 和 VALUE 后重新发送
// =============================================================================

module pkt_timeout_check #(
    parameter QPN_INDEX_WIDTH = 8,      // QPN索引位宽（默认256个QPN slot）
    parameter QPN_WIDTH       = 16,     // 完整QPN位宽（用于输出）
    parameter PSN_WIDTH       = 24,     // PSN序列号位宽
    parameter FIFO_DEPTH      = 256     // vld_qpn_fifo深度
)(
    input  wire                        clk,
    input  wire                        rst_n,               // 低有效复位

    // ====================================================================
    // 配置接口: 超时阈值寄存器 (时钟周期数)
    // 取代原硬编码 TIMEOUT_THRESH 参数
    // ====================================================================
    input  wire [31:0]                 cfg_timeout_thresh,  // 超时阈值

    // ====================================================================
    // 与connect模块的接口：vld状态查询
    // ====================================================================
    output wire [QPN_INDEX_WIDTH-1:0]  get_qpn_vld_addr,
    input  wire                        get_qpn_vld_data,

    // ====================================================================
    // 与connect模块的接口：vld_qpn_fifo写入
    // ====================================================================
    input  wire [QPN_INDEX_WIDTH-1:0]  vld_qpn_din,
    input  wire                        vld_qpn_wr_en,
    output wire                        vld_qpn_full,

    // ====================================================================
    // 与pkt_send模块的接口：qpn_snd_info_ram更新
    // ====================================================================
    input  wire [QPN_INDEX_WIDTH-1:0]  ram_update_addr,
    input  wire [PSN_WIDTH-1:0]        ram_update_s_una,
    input  wire [PSN_WIDTH-1:0]        ram_update_s_nxt,
    input  wire [31:0]                 ram_update_timestamp,
    input  wire                        ram_update_we,

    // ====================================================================
    // 重传触发接口 (PSN = s_una 即最老的未确认序号)
    // ====================================================================
    output reg  [QPN_INDEX_WIDTH-1:0]  retransmit_qpn,       // 索引QPN
    output reg  [QPN_WIDTH-1:0]        retransmit_full_qpn,  // 完整QPN (供pkt_send直连)
    output reg  [PSN_WIDTH-1:0]        retransmit_s_una,     // 待重传起始PSN
    output reg  [PSN_WIDTH-1:0]        retransmit_s_nxt,     // 当前s_nxt (辅助信息)
    output reg                         retransmit_valid,
    input  wire                        retransmit_ready,

    // ====================================================================
    // 状态监控接口
    // ====================================================================
    output reg  [7:0]                  monitor_timeout_count
);

// =============================================================================
// 内部参数和信号定义
// =============================================================================

// 状态定义：独热码编码（6个状态，6位）
localparam [5:0] ST_IDLE           = 6'b000001;
localparam [5:0] ST_FETCH_QPN      = 6'b000010;
localparam [5:0] ST_QUERY_VLD      = 6'b000100;
localparam [5:0] ST_CHECK_TIMEOUT  = 6'b001000;
localparam [5:0] ST_TRIGGER_RETX   = 6'b010000;
localparam [5:0] ST_REINSERT_VALID = 6'b100000;

// 状态寄存器
reg [5:0] current_state;
reg [5:0] next_state;

// FIFO控制信号
wire fifo_rd_en;
wire [QPN_INDEX_WIDTH-1:0] fifo_dout;
wire fifo_empty;
wire fifo_full;

// RAM读写信号
wire [PSN_WIDTH*2+32-1:0] ram_porta_din;
wire [PSN_WIDTH*2+32-1:0] ram_portb_dout;
reg  [QPN_INDEX_WIDTH-1:0] ram_read_addr;

// 当前处理的QPN信息
reg [QPN_INDEX_WIDTH-1:0] current_qpn;
reg [QPN_WIDTH-1:0]       current_full_qpn;   // 完整QPN (由connect模块填入)
reg [PSN_WIDTH-1:0]       current_s_una;
reg [PSN_WIDTH-1:0]       current_s_nxt;
reg [31:0]                current_timestamp;

// 全局计时器
reg [31:0] global_timer;

// 超时判断信号 (使用可配置寄存器 cfg_timeout_thresh 替代硬编码参数)
wire timeout_occurred;

// 重新插入控制信号
reg reinsert_en;

// =============================================================================
// 连续赋值和信号初始化
// =============================================================================

assign get_qpn_vld_addr = current_qpn;
assign ram_porta_din = {ram_update_s_una, ram_update_s_nxt, ram_update_timestamp};
assign timeout_occurred = (global_timer - current_timestamp) > cfg_timeout_thresh;
assign vld_qpn_full = fifo_full || (current_state != ST_IDLE);

// 完整QPN: 由上层在 ram_update 时提供 QPN[15:0], 此处从 ram 内容取
// 若 ram 存储了完整 QPN 信息, 可在后续扩展; 目前映射: full_qpn = {8'b0, index_qpn}
// 改进建议: connect 模块在 vld_qpn_din 或 ram_update_addr 中提供完整 QPN
always @(*) begin
    current_full_qpn = {{QPN_WIDTH-QPN_INDEX_WIDTH{1'b0}}, current_qpn};
end

// =============================================================================
// XPM True Dual Port RAM 实例化
// =============================================================================

xpm_memory_tdpram #(
    .ADDR_WIDTH_A       (QPN_INDEX_WIDTH),
    .ADDR_WIDTH_B       (QPN_INDEX_WIDTH),
    .BYTE_WRITE_WIDTH_A (PSN_WIDTH*2+32),
    .MEMORY_SIZE        ((PSN_WIDTH*2+32) * (2**QPN_INDEX_WIDTH)),
    .MEMORY_PRIMITIVE   ("block"),
    .CLOCKING_MODE      ("common_clock"),
    .READ_LATENCY_A     (1),
    .READ_LATENCY_B     (1),
    .WRITE_DATA_WIDTH_A (PSN_WIDTH*2+32),
    .READ_DATA_WIDTH_B  (PSN_WIDTH*2+32)
) qpn_snd_info_ram_inst (
    .clka  (clk),
    .clkb  (clk),
    .ena   (1'b1),
    .enb   (1'b1),
    .wea   (ram_update_we),
    .web   (1'b0),
    .addra (ram_update_addr),
    .addrb (ram_read_addr),
    .dina  (ram_porta_din),
    .dinb  (0),
    .douta (),
    .doutb (ram_portb_dout)
);

// RAM输出数据解析
always @(*) begin
    current_s_una = ram_portb_dout[PSN_WIDTH*2+31:PSN_WIDTH+32];
    current_s_nxt = ram_portb_dout[PSN_WIDTH+31:32];
    current_timestamp = ram_portb_dout[31:0];
end

// =============================================================================
// vld_qpn_fifo 实例化和写入仲裁逻辑
// =============================================================================

// 写入使能仲裁：vld_qpn_wr_en 优先于 reinsert_en
wire vld_qpn_fifo_wen;
assign vld_qpn_fifo_wen = vld_qpn_wr_en ? 1'b1 : (reinsert_en ? 1'b1 : 1'b0);

// 写入数据仲裁：vld_qpn_wr_en 为高时使用 vld_qpn_din，否则使用 current_qpn
wire [QPN_INDEX_WIDTH-1:0] vld_qpn_fifo_din;
assign vld_qpn_fifo_din = vld_qpn_wr_en ? vld_qpn_din : (reinsert_en ? current_qpn : {QPN_INDEX_WIDTH{1'b0}});

xpm_fifo_sync #(
    .FIFO_DEPTH       (FIFO_DEPTH),
    .DATA_WIDTH       (QPN_INDEX_WIDTH),
    .READ_MODE        ("fwft"),
    .PROG_FULL_THRESH (FIFO_DEPTH - 8)
) vld_qpn_fifo_inst (
    .clk   (clk),
    .rst   (~rst_n),
    .din   (vld_qpn_fifo_din),
    .wr_en (vld_qpn_fifo_wen),
    .rd_en (fifo_rd_en),
    .dout  (fifo_dout),
    .full  (fifo_full),
    .empty (fifo_empty)
);

// =============================================================================
// 状态机控制逻辑（独热码编码）
// =============================================================================

// 状态寄存器更新
always @(posedge clk) begin
    if (!rst_n) begin
        current_state <= ST_IDLE;
    end else begin
        current_state <= next_state;
    end
end

// 下一状态逻辑
always @(*) begin
    next_state = current_state;
    
    casez (current_state)
        ST_IDLE: begin
            if (!fifo_empty) begin
                next_state = ST_FETCH_QPN;
            end
        end
        
        ST_FETCH_QPN: begin
            next_state = ST_QUERY_VLD;
        end
        
        ST_QUERY_VLD: begin
            if (get_qpn_vld_data) begin
                next_state = ST_CHECK_TIMEOUT;
            end else begin
                next_state = ST_IDLE;
            end
        end
        
        ST_CHECK_TIMEOUT: begin
            if (timeout_occurred) begin
                next_state = ST_TRIGGER_RETX;
            end else begin
                next_state = ST_REINSERT_VALID;
            end
        end
        
        ST_TRIGGER_RETX: begin
            if (retransmit_ready) begin
                next_state = ST_REINSERT_VALID;
            end
        end
        
        ST_REINSERT_VALID: begin
            next_state = ST_IDLE;
        end
        
        default: begin
            next_state = ST_IDLE;
        end
    endcase
end

// =============================================================================
// 数据路径和控制信号生成
// =============================================================================

// 全局计时器
always @(posedge clk) begin
    if (!rst_n) begin
        global_timer <= 0;
        monitor_timeout_count <= 0;
    end else begin
        global_timer <= global_timer + 1;
        if ((current_state == ST_TRIGGER_RETX) && retransmit_ready) begin
            monitor_timeout_count <= monitor_timeout_count + 1;
        end
    end
end

// FIFO读使能控制
assign fifo_rd_en = (current_state == ST_FETCH_QPN);

// RAM读取地址控制
always @(posedge clk) begin
    if (!rst_n) begin
        ram_read_addr <= 0;
        current_qpn <= 0;
    end else begin
        if (current_state == ST_FETCH_QPN) begin
            ram_read_addr <= fifo_dout;
            current_qpn <= fifo_dout;
        end
    end
end

// 重新插入使能生成
always @(posedge clk) begin
    if (!rst_n) begin
        reinsert_en <= 0;
    end else begin
        reinsert_en <= (current_state == ST_REINSERT_VALID);
    end
end

// 重传触发逻辑
always @(posedge clk) begin
    if (!rst_n) begin
        retransmit_valid    <= 0;
        retransmit_qpn      <= 0;
        retransmit_full_qpn <= 0;
        retransmit_s_una    <= 0;
        retransmit_s_nxt    <= 0;
    end else begin
        if (current_state == ST_TRIGGER_RETX) begin
            retransmit_valid    <= 1'b1;
            retransmit_qpn      <= current_qpn;
            retransmit_full_qpn <= current_full_qpn;
            retransmit_s_una    <= current_s_una;
            retransmit_s_nxt    <= current_s_nxt;
        end else begin
            retransmit_valid <= 1'b0;
        end
    end
end

endmodule
