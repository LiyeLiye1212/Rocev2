// =============================================================================
// sq_request.v
// 功能：RDMA发送队列请求处理模块，支持所有SQE类型的分段处理
// 特性：
//   - 处理所有类型的SQE（SEND、WRITE、READ），支持MTU分段
//   - 为每个WQE分配唯一的wqe_id，用于CQ完成事件关联
//   - 只有READ_REQUEST产生的RESPONSE分段需要写入CAM存储
//   - 使用PSN RAM管理PSN序列号和可能的辅助信息
//   - 死锁保护: CAM 写超时(256拍), SEND_PKT 下游反压超时(256拍)
// =============================================================================

module sq_request #(
    parameter QPN_WIDTH        = 16,    // QP数量位宽
    parameter PSN_WIDTH        = 24,    // PSN序列号位宽
    parameter ADDR_WIDTH       = 48,    // 地址位宽
    parameter DATA_WIDTH       = 512,   // 数据位宽
    parameter WQE_ID_WIDTH     = 16,    // WQE ID位宽
    parameter MTU_SIZE         = 1024,  // MTU大小(字节)
    parameter MAX_PAYLOAD      = 4096,  // 最大负载大小(字节)
    parameter SQ_DEPTH         = 256,   // SQ深度
    parameter PSN_RAM_DEPTH    = 1024,  // PSN RAM深度
    parameter PSN_DATA_WIDTH   = 32     // PSN RAM数据位宽(PSN+辅助信息)
)(
    // 时钟和复位
    input wire clk,
    input wire rst_n,
    
    // 用户接口
    input wire [7:0]           sq_user_op,      // 操作码: SEND, WRITE, READ
    input wire [ADDR_WIDTH-1:0] sq_user_local_addr, // 本地地址
    input wire [ADDR_WIDTH-1:0] sq_user_remote_addr, // 远程地址
    input wire [31:0]          sq_user_length,  // 数据长度
    input wire [QPN_WIDTH-1:0] sq_user_qpn,     // QP号
    input wire [WQE_ID_WIDTH-1:0] sq_user_wqe_id, // WQE ID
    input wire                 sq_user_vld,      // 有效信号
    output wire                sq_user_afull,    // 几乎满信号
    
    // 到pkt_send的接口
    output wire [DATA_WIDTH-1:0] sq_pkt_data,
    output wire [QPN_WIDTH-1:0]  sq_pkt_qpn,
    output wire [PSN_WIDTH-1:0]  sq_pkt_psn,
    output wire [WQE_ID_WIDTH-1:0] sq_pkt_wqe_id, // WQE ID输出
    output wire                  sq_pkt_vld,
    input wire                   sq_pkt_rdy,
    
    // 到key_value_cam的接口(仅用于READ_REQUEST产生的RESPONSE分段存储)
    output wire [QPN_WIDTH+PSN_WIDTH-1:0] 	sq_rdresp_cam_key_in,      // 键: qpn + PSN
    output wire [ADDR_WIDTH+32-1:0] 		sq_rdresp_cam_value_in,     // 值: local_addr + len
    output wire                  			sq_rdresp_cam_wr_en,        // 写使能
    input wire                   			sq_rdresp_cam_wr_ok,        // 写完成确认
    
    // 状态输出
    output wire [31:0]           sq_status
);

// =============================================================================
// 内部参数定义
// =============================================================================

// 操作码定义
localparam [7:0] OPCODE_SEND_ONLY              = 8'b00000100;
localparam [7:0] OPCODE_SEND_FIRST            = 8'b00000000;
localparam [7:0] OPCODE_SEND_MIDDLE           = 8'b00000001;
localparam [7:0] OPCODE_SEND_LAST             = 8'b00000010;
localparam [7:0] OPCODE_WRITE_ONLY            = 8'b00001010;
localparam [7:0] OPCODE_WRITE_FIRST           = 8'b00000110;
localparam [7:0] OPCODE_WRITE_MIDDLE          = 8'b00000111;
localparam [7:0] OPCODE_WRITE_LAST            = 8'b00001000;
localparam [7:0] OPCODE_READ                  = 8'b00001100;

// 状态机状态定义
localparam [3:0] STATE_IDLE             = 4'b0000;
localparam [3:0] STATE_READ_REQ         = 4'b0001;
localparam [3:0] STATE_SPLIT            = 4'b0010;  // 通用分段状态
localparam [3:0] STATE_WRITE_CAM        = 4'b0011;  // 仅用于READ_REQUEST产生的RESPONSE
localparam [3:0] STATE_SEND_PKT         = 4'b0100;
localparam [3:0] STATE_UPDATE_PSN       = 4'b0101;  // 更新PSN RAM状态

// 死锁保护超时阈值
localparam [7:0] TIMEOUT_THRESH = 8'd255;

// =============================================================================
// 内部信号声明
// =============================================================================

// FIFO信号
// FIX: sq_user_op 为 input [7:0] (8-bit)，宽度由 7 改为 8，修复操作码最高位被截断的问题
localparam FIFO_DATA_WIDTH = 8 + ADDR_WIDTH + ADDR_WIDTH + 32 + QPN_WIDTH + WQE_ID_WIDTH;
wire [FIFO_DATA_WIDTH-1:0] sq_fifo_din;
wire [FIFO_DATA_WIDTH-1:0] sq_fifo_dout;
wire sq_fifo_wr_en;
wire sq_fifo_rd_en;
wire sq_fifo_full;
wire sq_fifo_afull;
wire sq_fifo_empty;

// 当前处理的请求
reg [7:0] current_opcode;
reg [ADDR_WIDTH-1:0] current_local_addr;
reg [ADDR_WIDTH-1:0] current_remote_addr;
reg [31:0] current_length;
reg [QPN_WIDTH-1:0] current_qpn;
reg [WQE_ID_WIDTH-1:0] current_wqe_id;

// PSN管理
reg [PSN_WIDTH-1:0] current_psn;
reg [PSN_WIDTH-1:0] next_psn_value;
reg [PSN_DATA_WIDTH-1:0] current_psn_data;
reg [PSN_DATA_WIDTH-1:0] next_psn_data;

// 分段处理
reg [31:0] remaining_length;
reg [ADDR_WIDTH-1:0] current_segment_addr;
reg [PSN_WIDTH-1:0] operation_start_psn;
reg [31:0] segment_count;
reg [31:0] current_segment;

// 状态机
reg [3:0] current_state;
reg [3:0] next_state;

// 输出寄存器
reg [DATA_WIDTH-1:0] sq_pkt_data_reg;
reg [QPN_WIDTH-1:0] sq_pkt_qpn_reg;
reg [PSN_WIDTH-1:0] sq_pkt_psn_reg;
reg [WQE_ID_WIDTH-1:0] sq_pkt_wqe_id_reg;
reg sq_pkt_vld_reg;

// CAM接口寄存器（仅用于READ_REQUEST产生的RESPONSE）
reg [QPN_WIDTH+PSN_WIDTH-1:0] sq_rdresp_cam_key_in_reg;
reg [ADDR_WIDTH+32-1:0] sq_rdresp_cam_value_in_reg;
reg sq_rdresp_cam_wr_en_reg;

// PSN RAM接口信号（内部使用）
wire [PSN_DATA_WIDTH-1:0] psn_ram_dout;
reg [QPN_WIDTH-1:0] psn_ram_addr_reg;
reg [PSN_DATA_WIDTH-1:0] psn_ram_din_reg;
reg psn_ram_wr_en_reg;

// 操作类型标志
wire is_read_request;
wire is_write_request;
wire is_send_request;
wire needs_segmentation;
wire is_last_segment;
wire is_only_segment;

// 分段操作码生成
reg [7:0] segment_opcode;

// 死锁保护: CAM 写入超时
reg [7:0] cam_wr_cnt;
reg       cam_wr_timeout;

// 死锁保护: SEND_PKT 下游反压超时
reg [7:0] send_pkt_cnt;
reg       send_pkt_timeout;

// =============================================================================
// 输入FIFO实例化
// =============================================================================

xpm_fifo_sync #(
    .FIFO_DEPTH       (SQ_DEPTH),
    .DATA_WIDTH       (FIFO_DATA_WIDTH),
    .READ_MODE        ("fwft"),
    .PROG_FULL_THRESH (SQ_DEPTH - 8)
) sq_fifo_inst (
    .clk       (clk),
    .rst       (~rst_n),
    .din       (sq_fifo_din),
    .wr_en     (sq_fifo_wr_en),
    .rd_en     (sq_fifo_rd_en),
    .dout      (sq_fifo_dout),
    .full      (sq_fifo_full),
    .prog_full (sq_fifo_afull),
    .empty     (sq_fifo_empty)
);

// FIFO输入连接
assign sq_fifo_din = {
    sq_user_op,
    sq_user_local_addr,
    sq_user_remote_addr,
    sq_user_length,
    sq_user_qpn,
    sq_user_wqe_id
};
assign sq_fifo_wr_en = sq_user_vld && !sq_fifo_afull;
assign sq_user_afull = sq_fifo_afull;

// =============================================================================
// PSN RAM实例化（内部使用）
// =============================================================================

xpm_memory_sdpram #(
    .ADDR_WIDTH_A(QPN_WIDTH),      // 地址宽度
    .ADDR_WIDTH_B(QPN_WIDTH),      // 地址宽度
    .AUTO_SLEEP_TIME(0),           // 禁用自动睡眠
    .BYTE_WRITE_WIDTH_A(PSN_DATA_WIDTH), // 字节写宽度
    .CASCADE_HEIGHT(0),            // 无级联
    .CLOCKING_MODE("common_clock"), // 共用时钟
    .ECC_MODE("no_ecc"),           // 禁用ECC
    .MEMORY_INIT_FILE("none"),     // 无初始化文件
    .MEMORY_INIT_PARAM("0"),       // 无初始化参数
    .MEMORY_OPTIMIZATION("true"),  // 内存优化
    .MEMORY_PRIMITIVE("auto"),     // 自动选择内存类型
    .MEMORY_SIZE(PSN_RAM_DEPTH * PSN_DATA_WIDTH), // 内存大小
    .MESSAGE_CONTROL(0),           // 禁用消息控制
    .READ_DATA_WIDTH_B(PSN_DATA_WIDTH), // 读数据宽度
    .READ_LATENCY_B(1),            // 读延迟
    .READ_RESET_VALUE_B("0"),      // 读复位值
    .RST_MODE_A("SYNC"),           // 同步复位
    .RST_MODE_B("SYNC"),           // 同步复位
    .SIM_ASSERT_CHK(0),            // 禁用仿真断言检查
    .USE_MEM_INIT(1),              // 使用内存初始化
    .WAKEUP_TIME("disable_sleep"), // 禁用睡眠
    .WRITE_DATA_WIDTH_A(PSN_DATA_WIDTH), // 写数据宽度
    .WRITE_MODE_B("no_change")     // 写模式
) psn_ram_inst (
    .dbiterrb(),                   // 留空
    .doutb(psn_ram_dout),          // 读数据输出
    .sbiterrb(),                   // 留空
    .addra(psn_ram_addr_reg),      // 写地址
    .addrb(psn_ram_addr_reg),      // 读地址
    .clka(clk),                    // 时钟
    .clkb(clk),                    // 时钟
    .dina(psn_ram_din_reg),        // 写数据
    .ena(1'b1),                    // 总是使能
    .enb(1'b1),                    // 总是使能
    .injectdbiterra(1'b0),         // 禁用
    .injectsbiterra(1'b0),         // 禁用
    .regceb(1'b1),                 // 总是使能输出寄存器
    .rstb(~rst_n),                 // 复位（低有效）
    .sleep(1'b0),                  // 禁用睡眠
    .wea(psn_ram_wr_en_reg)        // 写使能
);

// =============================================================================
// 状态机控制逻辑
// =============================================================================

// 状态寄存器
always @(posedge clk) begin
    if (~rst_n) begin
        current_state <= STATE_IDLE;
        cam_wr_cnt <= 8'd0;
        cam_wr_timeout <= 1'b0;
        send_pkt_cnt <= 8'd0;
        send_pkt_timeout <= 1'b0;
    end else begin
        current_state <= next_state;
        
        // CAM 写超时计数器
        if (current_state == STATE_WRITE_CAM) begin
            cam_wr_cnt <= cam_wr_cnt + 1'b1;
            cam_wr_timeout <= (cam_wr_cnt == TIMEOUT_THRESH);
        end else begin
            cam_wr_cnt <= 8'd0;
            cam_wr_timeout <= 1'b0;
        end
        
        // SEND_PKT 反压超时计数器
        if (current_state == STATE_SEND_PKT) begin
            send_pkt_cnt <= send_pkt_cnt + 1'b1;
            send_pkt_timeout <= (send_pkt_cnt == TIMEOUT_THRESH);
        end else begin
            send_pkt_cnt <= 8'd0;
            send_pkt_timeout <= 1'b0;
        end
    end
end

// 下一状态逻辑
always @(*) begin
    next_state = current_state;
    
    case (current_state)
        STATE_IDLE: begin
            if (!sq_fifo_empty) begin
                next_state = STATE_READ_REQ;
            end
        end
        
        STATE_READ_REQ: begin
            // 读取PSN RAM完成，进入下一步
            next_state = STATE_SPLIT;
        end
        
        STATE_SPLIT: begin
            // 所有操作都需要检查是否需要分段
            if (needs_segmentation) begin
                // 只有READ_REQUEST产生的RESPONSE需要写CAM
                if (is_read_request) begin
                    next_state = STATE_WRITE_CAM;
                end else begin
                    next_state = STATE_SEND_PKT;
                end
            end else begin
                next_state = STATE_SEND_PKT;
            end
        end
        
        STATE_WRITE_CAM: begin
            if (sq_rdresp_cam_wr_ok) begin
                next_state = STATE_SEND_PKT;
            end else if (cam_wr_timeout) begin
                // CAM 写超时保护: 丢弃当前分段, 返回 IDLE
                next_state = STATE_IDLE;
            end
        end
        
        STATE_SEND_PKT: begin
            if (sq_pkt_rdy) begin
                if (remaining_length > 0) begin
                    next_state = STATE_SPLIT;
                end else begin
                    next_state = STATE_UPDATE_PSN;
                end
            end else if (send_pkt_timeout) begin
                // 下游反压超时保护: 丢弃当前 WQE, 返回 IDLE
                next_state = STATE_IDLE;
            end
        end
        
        STATE_UPDATE_PSN: begin
            // PSN RAM更新完成，返回IDLE
            next_state = STATE_IDLE;
        end
    endcase
end

// =============================================================================
// 数据处理逻辑
// =============================================================================

// FIFO读使能
assign sq_fifo_rd_en = (current_state == STATE_IDLE) && !sq_fifo_empty;

// 请求解析
always @(posedge clk) begin
    if (~rst_n) begin
        current_opcode <= 0;
        current_local_addr <= 0;
        current_remote_addr <= 0;
        current_length <= 0;
        current_qpn <= 0;
        current_wqe_id <= 0;
    end else if (sq_fifo_rd_en) begin
        {
            current_opcode,
            current_local_addr,
            current_remote_addr,
            current_length,
            current_qpn,
            current_wqe_id
        } <= sq_fifo_dout;
    end
end

// 操作类型判断
assign is_read_request = (current_opcode == OPCODE_READ);
assign is_write_request = (current_opcode == OPCODE_WRITE_ONLY || current_opcode == OPCODE_WRITE_FIRST);
assign is_send_request = (current_opcode == OPCODE_SEND_ONLY || current_opcode == OPCODE_SEND_FIRST);
assign needs_segmentation = (current_length > MTU_SIZE);
assign is_last_segment = (remaining_length <= MTU_SIZE);
assign is_only_segment = (segment_count == 1);

// 分段操作码生成
always @(*) begin
    case (current_opcode)
        OPCODE_SEND_ONLY, OPCODE_SEND_FIRST: begin
            if (needs_segmentation) begin
                if (current_segment == 0) begin
                    segment_opcode = OPCODE_SEND_FIRST;
                end else if (is_last_segment) begin
                    segment_opcode = OPCODE_SEND_LAST;
                end else begin
                    segment_opcode = OPCODE_SEND_MIDDLE;
                end
            end else begin
                segment_opcode = OPCODE_SEND_ONLY;
            end
        end
        
        OPCODE_WRITE_ONLY, OPCODE_WRITE_FIRST: begin
            if (needs_segmentation) begin
                if (current_segment == 0) begin
                    segment_opcode = OPCODE_WRITE_FIRST;
                end else if (is_last_segment) begin
                    segment_opcode = OPCODE_WRITE_LAST;
                end else begin
                    segment_opcode = OPCODE_WRITE_MIDDLE;
                end
            end else begin
                segment_opcode = OPCODE_WRITE_ONLY;
            end
        end
        
        OPCODE_READ: begin
            segment_opcode = OPCODE_READ; // READ操作不改变操作码
        end
        
        default: begin
            segment_opcode = current_opcode;
        end
    endcase
end

// PSN RAM读取
always @(posedge clk) begin
    if (~rst_n) begin
        current_psn_data <= 0;
        current_psn <= 0;
        psn_ram_addr_reg <= 0;
        psn_ram_wr_en_reg <= 0;
    end else begin
        case (current_state)
            STATE_IDLE: begin
                if (!sq_fifo_empty) begin
                    // 准备读取PSN RAM
                    psn_ram_addr_reg <= sq_fifo_dout[QPN_WIDTH-1:0]; // 提取QPN
                    psn_ram_wr_en_reg <= 0;
                end
            end
            
            STATE_READ_REQ: begin
                // 读取PSN RAM数据
                current_psn_data <= psn_ram_dout;
                current_psn <= psn_ram_dout[PSN_WIDTH-1:0];
            end
            
            STATE_UPDATE_PSN: begin
                // 更新PSN RAM
                psn_ram_din_reg <= next_psn_data;
                psn_ram_wr_en_reg <= 1;
            end
            
            default: begin
                psn_ram_wr_en_reg <= 0;
            end
        endcase
    end
end

// 下一PSN值计算
always @(*) begin
    next_psn_data = current_psn_data;
    next_psn_value = current_psn;
    
    if (sq_pkt_vld_reg && sq_pkt_rdy) begin
        // 更新PSN
        if (is_read_request) begin
            // READ_REQUEST产生的RESPONSE: PSN保持不变，等待响应
            next_psn_value = current_psn;
        end else begin
            // 其他操作: PSN递增
            next_psn_value = current_psn + 1;
        end
        
        // 更新PSN RAM数据
        next_psn_data[PSN_WIDTH-1:0] = next_psn_value;
    end
end

// 分段处理（适用于所有操作类型）
always @(posedge clk) begin
    if (~rst_n) begin
        remaining_length <= 0;
        current_segment_addr <= 0;
        operation_start_psn <= 0;
        segment_count <= 0;
        current_segment <= 0;
    end else if (sq_fifo_rd_en) begin
        remaining_length <= current_length;
        current_segment_addr <= current_local_addr;
        operation_start_psn <= current_psn; // 使用从RAM读取的PSN
        segment_count <= (current_length + MTU_SIZE - 1) / MTU_SIZE;
        current_segment <= 0;
    end else if (current_state == STATE_SPLIT) begin
        if (remaining_length > MTU_SIZE) begin
            remaining_length <= remaining_length - MTU_SIZE;
            current_segment_addr <= current_segment_addr + MTU_SIZE;
            current_segment <= current_segment + 1;
        end
    end
end

// CAM接口（仅用于READ_REQUEST产生的RESPONSE）
always @(posedge clk) begin
    if (~rst_n) begin
        sq_rdresp_cam_key_in_reg <= 0;
        sq_rdresp_cam_value_in_reg <= 0;
        sq_rdresp_cam_wr_en_reg <= 0;
    end else if (current_state == STATE_WRITE_CAM && is_read_request && !cam_wr_timeout) begin
        // 生成CAM键值: qpn + PSN
        sq_rdresp_cam_key_in_reg <= {current_qpn, operation_start_psn + current_segment};
        
        // 生成CAM值: local_addr + len
        sq_rdresp_cam_value_in_reg <= {
            current_segment_addr, 
            (remaining_length > MTU_SIZE) ? MTU_SIZE : remaining_length
        };
        
        sq_rdresp_cam_wr_en_reg <= 1;
    end else begin
        sq_rdresp_cam_wr_en_reg <= 0;
    end
end

assign sq_rdresp_cam_key_in = sq_rdresp_cam_key_in_reg;
assign sq_rdresp_cam_value_in = sq_rdresp_cam_value_in_reg;
assign sq_rdresp_cam_wr_en = sq_rdresp_cam_wr_en_reg;

// 输出到pkt_send
// 保护: valid 必须在 rdy 握手后清零, 且超时时强制清零
always @(posedge clk) begin
    if (~rst_n) begin
        sq_pkt_data_reg <= 0;
        sq_pkt_qpn_reg <= 0;
        sq_pkt_psn_reg <= 0;
        sq_pkt_wqe_id_reg <= 0;
        sq_pkt_vld_reg <= 0;
    end else if (current_state == STATE_SEND_PKT && !send_pkt_timeout) begin
        // 构建输出数据包
        case (current_opcode)
            OPCODE_SEND_ONLY, OPCODE_SEND_FIRST: begin
                sq_pkt_data_reg <= {
                    segment_opcode,        // 分段操作码
                    current_segment_addr,  // 当前分段地址
                    current_remote_addr,   // 远程地址
                    (remaining_length > MTU_SIZE) ? MTU_SIZE : remaining_length, // 当前分段长度
                    current_wqe_id,        // WQE ID
                    64'h0                 // 预留
                };
            end
            
            OPCODE_WRITE_ONLY, OPCODE_WRITE_FIRST: begin
                sq_pkt_data_reg <= {
                    segment_opcode,        // 分段操作码
                    current_segment_addr,  // 当前分段地址
                    current_remote_addr,   // 远程地址
                    (remaining_length > MTU_SIZE) ? MTU_SIZE : remaining_length, // 当前分段长度
                    current_wqe_id,        // WQE ID
                    64'h0                 // 预留
                };
            end
            
            OPCODE_READ: begin
                sq_pkt_data_reg <= {
                    segment_opcode,        // 操作码
                    current_segment_addr,  // 当前分段地址
                    current_remote_addr,   // 远程地址
                    (remaining_length > MTU_SIZE) ? MTU_SIZE : remaining_length, // 当前分段长度
                    current_wqe_id,        // WQE ID
                    64'h0                 // 预留
                };
            end
            
            default: begin
                sq_pkt_data_reg <= 0;
            end
        endcase
        
        sq_pkt_qpn_reg <= current_qpn;
        sq_pkt_psn_reg <= operation_start_psn + current_segment;
        sq_pkt_wqe_id_reg <= current_wqe_id;
        sq_pkt_vld_reg <= 1;
    end else if ((sq_pkt_rdy && sq_pkt_vld_reg) || send_pkt_timeout) begin
        // 握手完成 或 超时: 拉低 valid
        sq_pkt_vld_reg <= 0;
    end
end

assign sq_pkt_data = sq_pkt_data_reg;
assign sq_pkt_qpn = sq_pkt_qpn_reg;
assign sq_pkt_psn = sq_pkt_psn_reg;
assign sq_pkt_wqe_id = sq_pkt_wqe_id_reg;
assign sq_pkt_vld = sq_pkt_vld_reg;

// =============================================================================
// 状态输出和调试
// =============================================================================

reg [31:0] sq_status_reg;

always @(posedge clk) begin
    if (~rst_n) begin
        sq_status_reg <= 0;
    end else begin
        sq_status_reg <= {
            4'(current_state),
            8'(current_opcode),
            8'(current_qpn),
            8'(segment_count),
            4'(0)
        };
    end
end

assign sq_status = sq_status_reg;

endmodule