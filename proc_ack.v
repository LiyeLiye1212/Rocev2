// =============================================================================
// proc_ack.v
// 功能：处理RDMA ACK信息，内部管理Expected PSN RAM，构造ack_info_req发送给pkt_send
// 特性：
//   - 内置Expected PSN RAM：完全内部管理，无外部接口
//   - 处理所有类型的READ_RESP（ONLY、LAST、FIRST、MIDDLE），但只对ONLY和LAST反馈为READ_RESP状态
//   - 增强数据路由：提供PSN和数据分离接口
//   - 流控制：确保数据完整路由
// =============================================================================

module proc_ack #(
    parameter QPN_WIDTH        = 16,    // QPN位宽（64位ACK_INFO可容纳）
    parameter PSN_WIDTH        = 24,    // PSN位宽
    parameter DATA_WIDTH       = 256,   // 数据位宽（READ_RESP数据）
    parameter FIFO_DEPTH       = 32,    // FIFO深度
    parameter EXP_PSN_DEPTH    = 256    // Expected PSN BRAM 深度 (实际 QP 数，非 2^QPN_WIDTH)
)(
    // 时钟和复位
    input wire clk,
    input wire rst_n,              // 低有效复位（与其他模块统一）

    // 输入接口：来自rdma_pkt_parser的ACK信息
    input wire                     ack_info_vld,
    input wire [63:0]              ack_info_data,
    output wire                    ack_info_afull,

    input wire                     ack_data_vld,
    input wire                     ack_data_eop,
    input wire [287:0]             ack_data_data,
    output wire                    ack_data_afull,

    // 输出接口：到pkt_send的ack_info_req
    output wire [QPN_WIDTH-1:0]    ack_info_req_qpn,
    output wire [PSN_WIDTH-1:0]    ack_info_req_psn,
    output wire [1:0]              ack_info_req_status, // 0: ACK, 1: NAK, 2: READ_RESP
    output wire                    ack_info_req_vld,
    input wire                     ack_info_req_rdy,

    // 输出接口：READ_RESP信息到SQ模块（包含QPN和PSN）
    output wire                    rdma_resp_info_vld,
    output wire [QPN_WIDTH+PSN_WIDTH-1:0] rdma_resp_info_data,
    input wire                     rdma_resp_info_afull,

    // 输出接口：READ_RESP数据到SQ模块
    output wire                    rdma_resp_data_vld,
    output wire [DATA_WIDTH-1:0]   rdma_resp_data_data,
    input wire                     rdma_resp_data_afull,

    // 状态输出（可选）
    output wire [15:0]            proc_ack_status
);

// =============================================================================
// 内部参数定义
// =============================================================================

// 状态机状态定义（独热码编码）
localparam STATE_IDLE              = 5'b00001;
localparam STATE_READ_ACK_INFO     = 5'b00010;
localparam STATE_QUERY_EXP_PSN    = 5'b00100;
localparam STATE_PROCESS_ACK       = 5'b01000;
localparam STATE_PROCESS_READ_RESP = 5'b10000;

// ACK状态定义
localparam ACK_STATUS_ACK        = 2'b00;
localparam ACK_STATUS_NAK        = 2'b01;
localparam ACK_STATUS_READ_RESP  = 2'b10;

// READ_RESP操作码定义
localparam BTH_OPCODE_RDMA_READ_RESPONSE_FIRST  = 8'b00001101;
localparam BTH_OPCODE_RDMA_READ_RESPONSE_MIDDLE = 8'b00001110;
localparam BTH_OPCODE_RDMA_READ_RESPONSE_LAST   = 8'b00001111;
localparam BTH_OPCODE_RDMA_READ_RESPONSE_ONLY   = 8'b00010000;

// =============================================================================
// 内部信号声明
// =============================================================================

// 状态机信号
reg [4:0] current_state;
reg [4:0] next_state;

// FIFO信号
wire [63:0] ackinfo_fifo_dout;
wire ackinfo_fifo_empty;
wire ackinfo_fifo_rd_en;

wire [287:0] ackdata_fifo_dout;
wire ackdata_fifo_empty;
wire ackdata_fifo_rd_en;

// 解析后的ACK信息
reg [QPN_WIDTH-1:0] current_qpn;
reg [PSN_WIDTH-1:0] current_psn;
reg [7:0] current_opcode;
reg current_nak;
reg current_payload_vld;
reg [15:0] current_payload_len;

// Expected PSN: 由 XPM SDPRAM u_exp_psn_ram 实现 (BRAM, 深度2^QPN_WIDTH)
reg [PSN_WIDTH-1:0] expected_psn; // 当前查询到的Expected PSN
wire psn_match;
wire psn_continuous;

// 输出寄存器
reg [QPN_WIDTH-1:0] ack_info_req_qpn_reg;
reg [PSN_WIDTH-1:0] ack_info_req_psn_reg;
reg [1:0] ack_info_req_status_reg;
reg ack_info_req_vld_reg;

reg rdma_resp_info_vld_reg;
reg [QPN_WIDTH+PSN_WIDTH-1:0] rdma_resp_info_data_reg;
reg rdma_resp_data_vld_reg;
reg [DATA_WIDTH-1:0] rdma_resp_data_data_reg;

// Expected PSN更新信号
reg exp_psn_update_en;
reg [PSN_WIDTH-1:0] exp_psn_new;

// 数据路由控制
reg data_routing_active;
reg eop_detected;

// READ_RESP类型检测信号
wire is_read_resp; // 用于数据路由：所有READ_RESP类型
wire determined_read_resp; // 用于状态确定：仅ONLY和LAST

// =============================================================================
// FIFO实例化
// =============================================================================

// ackinfo FIFO实例化（缓冲ACK信息）
xpm_fifo_sync #(
    .FIFO_DEPTH       (FIFO_DEPTH),
    .DATA_WIDTH       (64),
    .READ_MODE        ("fwft"),
    .PROG_FULL_THRESH (FIFO_DEPTH - 4)
) ackinfo_fifo_inst (
    .clk       (clk),
    .rst       (~rst_n),     // xpm_fifo 使用高有效复位
    .din       (ack_info_data),
    .wr_en     (ack_info_vld),
    .rd_en     (ackinfo_fifo_rd_en),
    .dout      (ackinfo_fifo_dout),
    .full      (),
    .prog_full (ack_info_afull),
    .empty     (ackinfo_fifo_empty)
);

// ackdata FIFO实例化（缓冲READ_RESP数据）
xpm_fifo_sync #(
    .FIFO_DEPTH       (FIFO_DEPTH),
    .DATA_WIDTH       (288),
    .READ_MODE        ("fwft"),
    .PROG_FULL_THRESH (FIFO_DEPTH - 4)
) ackdata_fifo_inst (
    .clk       (clk),
    .rst       (~rst_n),    // xpm_fifo 使用高有效复位
    .din       ({ack_data_eop, ack_data_data}),
    .wr_en     (ack_data_vld),
    .rd_en     (ackdata_fifo_rd_en),
    .dout      (ackdata_fifo_dout),
    .full      (),
    .prog_full (ack_data_afull),
    .empty     (ackdata_fifo_empty)
);

// =============================================================================
// 状态机控制逻辑
// =============================================================================

// 状态寄存器更新
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        current_state <= STATE_IDLE;
        // Expected PSN RAM 由 XPM SDPRAM 的 rstb 初始化为 0，无需软件初始化
    end else begin
        current_state <= next_state;
    end
end

// 下一状态逻辑
always @(*) begin
    next_state = current_state;
    case (current_state)
        STATE_IDLE: begin
            if (!ackinfo_fifo_empty) begin
                next_state = STATE_READ_ACK_INFO;
            end
        end
        
        STATE_READ_ACK_INFO: begin
            next_state = STATE_QUERY_EXP_PSN;
        end
        
        STATE_QUERY_EXP_PSN: begin
            // 内部RAM读取立即完成，根据是否为READ_RESP决定下一状态
            if (is_read_resp && current_payload_vld) begin
                next_state = STATE_PROCESS_READ_RESP;
            end else begin
                next_state = STATE_PROCESS_ACK;
            end
        end
        
        STATE_PROCESS_ACK: begin
            if ((ack_info_req_rdy || !ack_info_req_vld_reg)) begin
                next_state = STATE_IDLE;
            end
        end
        
        STATE_PROCESS_READ_RESP: begin
            if (eop_detected && !rdma_resp_info_afull) begin
                next_state = STATE_IDLE;
            end
        end
        
        default: begin
            next_state = STATE_IDLE;
        end
    endcase
end

// FIFO读使能控制
assign ackinfo_fifo_rd_en = (current_state == STATE_IDLE) && (next_state == STATE_READ_ACK_INFO);
assign ackdata_fifo_rd_en = (current_state == STATE_PROCESS_READ_RESP) && !ackdata_fifo_empty && !rdma_resp_data_afull;

// =============================================================================
// ACK信息解析
// =============================================================================

// 解析ackinfo_fifo_dout格式：16b QPN, 24b PSN, 8b opcode, 1b NAK, 1b payload_vld, 14b payload_len
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        current_qpn <= 0;
        current_psn <= 0;
        current_opcode <= 0;
        current_nak <= 0;
        current_payload_vld <= 0;
        current_payload_len <= 0;
    end else if (ackinfo_fifo_rd_en) begin
        current_qpn <= ackinfo_fifo_dout[15:0];            // ACK info 16b QPN
        current_psn <= ackinfo_fifo_dout[39:16];
        current_opcode <= ackinfo_fifo_dout[47:40];
        current_nak <= ackinfo_fifo_dout[48];
        current_payload_vld <= ackinfo_fifo_dout[49];
        current_payload_len <= ackinfo_fifo_dout[63:50];
    end
end

// =============================================================================
// READ_RESP类型检测
// =============================================================================

// 检查是否为所有READ_RESP类型（用于数据路由）
assign is_read_resp = (current_opcode == BTH_OPCODE_RDMA_READ_RESPONSE_FIRST) ||
                     (current_opcode == BTH_OPCODE_RDMA_READ_RESPONSE_MIDDLE) ||
                     (current_opcode == BTH_OPCODE_RDMA_READ_RESPONSE_LAST) ||
                     (current_opcode == BTH_OPCODE_RDMA_READ_RESPONSE_ONLY);

// 检查是否为需要反馈的READ_RESP类型（ONLY或LAST）
assign determined_read_resp = (current_opcode == BTH_OPCODE_RDMA_READ_RESPONSE_ONLY) ||
                             (current_opcode == BTH_OPCODE_RDMA_READ_RESPONSE_LAST);

// =============================================================================
// Expected PSN RAM内部管理 (使用XPM SDPRAM替代原始寄存器阵列)
// QPN_WIDTH=16时深度为65536，必须使用BRAM实现
// =============================================================================

// XPM SDPRAM: Port A = 写 (exp_psn_update_en), Port B = 读 (连续读取)
wire [PSN_WIDTH-1:0] exp_psn_ram_dout;

// FIX: BYTE_WRITE_WIDTH_A 由 8 改为 PSN_WIDTH (24)，使用整体写使能模式
//      当 BYTE_WRITE_WIDTH_A = WRITE_DATA_WIDTH_A 时，wea 端口宽度 = 1
//      原配置 BYTE_WRITE_WIDTH_A=8 导致 wea 需 3-bit，1'b1 只驱动 bit0，
//      PSN 高 16 位永远不被更新
xpm_memory_sdpram #(
    .ADDR_WIDTH_A       ($clog2(EXP_PSN_DEPTH)),
    .ADDR_WIDTH_B       ($clog2(EXP_PSN_DEPTH)),
    .BYTE_WRITE_WIDTH_A (PSN_WIDTH),                       // FIX: 整体写使能，wea=1-bit
    .MEMORY_SIZE        (EXP_PSN_DEPTH * PSN_WIDTH),       // 参数化深度，默认 256×24b
    .MEMORY_PRIMITIVE   ("block"),
    .CLOCKING_MODE      ("common_clock"),
    .READ_LATENCY_B     (1),
    .WRITE_DATA_WIDTH_A (PSN_WIDTH),   // 24位
    .READ_DATA_WIDTH_B  (PSN_WIDTH),    // 24位
    .WRITE_MODE_B       ("no_change")
) u_exp_psn_ram (
    .clka           (clk),
    .clkb           (clk),
    .ena            (1'b1),
    .enb            (1'b1),
    .wea            (exp_psn_update_en),   // FIX: 整体写使能，1-bit 合法
    .web            (1'b0),
    .addra          (current_qpn),
    .addrb          (current_qpn),
    .dina           (exp_psn_new),
    .dinb           ({PSN_WIDTH{1'b0}}),
    .doutb          (exp_psn_ram_dout),
    .injectdbiterra (1'b0),
    .injectsbiterra (1'b0),
    .regceb         (1'b1),
    .rstb           (~rst_n),
    .sleep          (1'b0)
);

// Expected PSN读取：BRAM延迟1拍，因此始终捕获doutb
// 当current_qpn稳定时（仅在ackinfo_fifo_rd_en时变化），expected_psn跟随BRAM输出
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        expected_psn <= 0;
    end else begin
        expected_psn <= exp_psn_ram_dout;  // 每拍捕获BRAM输出
    end
end

// PSN比较逻辑
assign psn_match = (current_psn == expected_psn);
assign psn_continuous = (current_psn == expected_psn) || (current_psn == expected_psn + 1); // 简单连续判断

// Expected PSN更新逻辑
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        exp_psn_update_en <= 0;
        exp_psn_new <= 0;
    end else if (current_state == STATE_PROCESS_ACK) begin
        if (psn_continuous && !current_nak) begin
            exp_psn_update_en <= 1'b1;
            exp_psn_new <= current_psn + 1; // 更新为下一个PSN
        end else begin
            exp_psn_update_en <= 1'b0;
        end
    end else if (current_state == STATE_PROCESS_READ_RESP && eop_detected) begin
        if (psn_continuous && !current_nak && determined_read_resp) begin
            exp_psn_update_en <= 1'b1;
            exp_psn_new <= current_psn + 1; // 更新为下一个PSN
        end else begin
            exp_psn_update_en <= 1'b0;
        end
    end else begin
        exp_psn_update_en <= 1'b0;
    end
end

// =============================================================================
// ACK处理逻辑
// =============================================================================

// 确定ACK状态
reg [1:0] determined_status;

always @(*) begin
    if (current_nak) begin
        determined_status = ACK_STATUS_NAK;
    end else if (determined_read_resp) begin  // 使用determined_read_resp（仅ONLY和LAST）
        determined_status = ACK_STATUS_READ_RESP;
    end else begin
        determined_status = ACK_STATUS_ACK;
    end
end

// 输出到pkt_send的ack_info_req
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        ack_info_req_qpn_reg <= 0;
        ack_info_req_psn_reg <= 0;
        ack_info_req_status_reg <= 0;
        ack_info_req_vld_reg <= 0;
    end else if (current_state == STATE_PROCESS_ACK) begin
        if (psn_continuous) begin // 只有连续的PSN才处理
            ack_info_req_qpn_reg <= current_qpn;
            ack_info_req_psn_reg <= current_psn;
            ack_info_req_status_reg <= determined_status;
            ack_info_req_vld_reg <= 1'b1;
        end else begin
            ack_info_req_vld_reg <= 1'b0; // PSN不连续，丢弃
        end
    end else if (current_state == STATE_PROCESS_READ_RESP && eop_detected) begin
        if (psn_continuous && determined_read_resp) begin // 只有连续的PSN且是ONLY/LAST才处理
            ack_info_req_qpn_reg <= current_qpn;
            ack_info_req_psn_reg <= current_psn;
            ack_info_req_status_reg <= ACK_STATUS_READ_RESP;
            ack_info_req_vld_reg <= 1'b1;
        end else begin
            ack_info_req_vld_reg <= 1'b0; // PSN不连续或不是ONLY/LAST，丢弃
        end
    end else if (ack_info_req_rdy) begin
        ack_info_req_vld_reg <= 1'b0; // 握手完成，拉低有效信号
    end
end

// 输出赋值
assign ack_info_req_qpn = ack_info_req_qpn_reg;
assign ack_info_req_psn = ack_info_req_psn_reg;
assign ack_info_req_status = ack_info_req_status_reg;
assign ack_info_req_vld = ack_info_req_vld_reg;

// =============================================================================
// READ_RESP数据处理和路由
// =============================================================================

// 数据路由激活信号：在STATE_PROCESS_READ_RESP状态激活
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        data_routing_active <= 0;
    end else if (current_state == STATE_PROCESS_READ_RESP) begin
        data_routing_active <= 1'b1;
    end else begin
        data_routing_active <= 1'b0;
    end
end

// EOP检测：ackdata_fifo_dout[287]表示EOP
always @(posedge clk or negedge rst_n) begin
   if (!rst_n) begin
        eop_detected <= 0;
    end else if (ackdata_fifo_rd_en && ackdata_fifo_dout[287]) begin
        eop_detected <= 1'b1;
    end else if (current_state == STATE_IDLE) begin
        eop_detected <= 1'b0;
    end
end

// 信息路由输出（包含QPN和PSN）- 在EOP后输出
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        rdma_resp_info_vld_reg <= 0;
        rdma_resp_info_data_reg <= 0;
    end else if (eop_detected && current_state == STATE_PROCESS_READ_RESP && !rdma_resp_info_afull) begin
        rdma_resp_info_vld_reg <= 1'b1;
        rdma_resp_info_data_reg <= {current_qpn, current_psn};
    end else begin
        rdma_resp_info_vld_reg <= 1'b0;
    end
end

assign rdma_resp_info_vld = rdma_resp_info_vld_reg;
assign rdma_resp_info_data = rdma_resp_info_data_reg;

// 数据路由输出
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        rdma_resp_data_vld_reg <= 0;
        rdma_resp_data_data_reg <= 0;
    end else if (ackdata_fifo_rd_en) begin
        rdma_resp_data_vld_reg <= 1'b1;
        rdma_resp_data_data_reg <= ackdata_fifo_dout[255:0]; // 提取数据部分
    end else begin
        rdma_resp_data_vld_reg <= 1'b0;
    end
end

assign rdma_resp_data_vld = rdma_resp_data_vld_reg;
assign rdma_resp_data_data = rdma_resp_data_data_reg;

// =============================================================================
// 状态输出
// =============================================================================

reg [15:0] status_reg;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        status_reg <= 0;
    end else begin
        status_reg <= {
            ackinfo_fifo_empty,
            ackdata_fifo_empty,
            current_state,
            ack_info_req_vld_reg,
            rdma_resp_info_vld_reg,
            rdma_resp_data_vld_reg,
            psn_match,
            psn_continuous
        };
    end
end

assign proc_ack_status = status_reg;

endmodule