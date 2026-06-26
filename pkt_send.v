// =============================================================================
// pkt_send.v
// 功能：基于事件驱动的数据包发送管理模块，集成key_value_cam用于键值管理
// 特性：
//   - 处理三种事件类型：新数据包请求、ACK信息、重传请求
//   - 添加wqe_id支持，用于关联请求和完成事件
//   - 使用FIFO缓冲事件，确保流控制
//   - 状态机管理事件处理流程
//   - 针对READ_RESP和ACK状态直接删除CAM条目，优化处理效率
//   - 为READ_RESP状态生成CQE反馈（已在rcv_ack模块确认过ONLY/LAST类型）
//   - CQ接口移除PSN输出，用户不关心内部PSN信息
//   - 正确处理cq_rdy信号，确保完成事件可靠传输
// =============================================================================

module pkt_send #(
    parameter QPN_WIDTH        		= 16,    // QPN位宽
    parameter PSN_WIDTH        		= 24,    // PSN位宽
    parameter VALUE_WIDTH      		= 128,   // 值宽度（WQE元数据）
    parameter WQE_ID_WIDTH     		= 16,    // WQE ID位宽
    parameter KV_MAXNUM        		= 32,    // 最大键值对数量
    parameter FIFO_DEPTH       		= 32,    // FIFO深度
    parameter RETRY_COUNT_WIDTH 	= 4     // 重试计数位宽
)(
    // 时钟和复位
    input wire clk,
    input wire rst_n,               // 低有效复位（与其他模块统一）

    // req_pkt_info接口（数据包请求）
    input wire [QPN_WIDTH-1:0]     req_pkt_qpn,
    input wire [PSN_WIDTH-1:0]     req_pkt_psn,
    input wire [VALUE_WIDTH-1:0]   req_pkt_value,
    input wire [WQE_ID_WIDTH-1:0]  req_pkt_wqe_id, // WQE ID
    input wire                     req_pkt_vld,
    output wire                    req_pkt_rdy,

    // req_ack_info接口（ACK信息）
    input wire [QPN_WIDTH-1:0]     req_ack_qpn,
    input wire [PSN_WIDTH-1:0]     req_ack_psn,
    input wire [1:0]               req_ack_status, // 状态码: 2'b00=ACK, 2'b01=NAK, 2'b10=READ_RESP
    input wire                     req_ack_vld,
    output wire                    req_ack_rdy,

    // req_retrans_info接口（重传请求）
    input wire [QPN_WIDTH-1:0]     req_retrans_qpn,
    input wire [PSN_WIDTH-1:0]     req_retrans_psn,
    input wire                     req_retrans_vld,
    output wire                    req_retrans_rdy,

    // 输出到pkt_create模块（报文创建）
    output wire [QPN_WIDTH-1:0]    pkt_create_qpn,
    output wire [PSN_WIDTH-1:0]    pkt_create_psn,
    output wire [VALUE_WIDTH-1:0]  pkt_create_value,
    output wire                    pkt_create_vld,
    input wire                     pkt_create_rdy,

    // 完成事件输出（CQ）- 移除PSN输出
    output wire [QPN_WIDTH-1:0]    cq_qpn,
    output wire [WQE_ID_WIDTH-1:0] cq_wqe_id, // WQE ID
    output wire [1:0]              cq_status,
    output wire                    cq_vld,
    input wire                     cq_rdy
);

// =============================================================================
// 内部参数定义
// =============================================================================

// 状态机状态定义（独热码编码）
localparam STATE_IDLE               = 6'b000001;
localparam STATE_PROCESS_NEW_PKT    = 6'b000010;
localparam STATE_PROCESS_ACK        = 6'b000100;
localparam STATE_PROCESS_RETRANSMIT = 6'b001000;
localparam STATE_PKT_CREATE         = 6'b010000;
localparam STATE_CQ_OUTPUT          = 6'b100000; // 新增：CQ输出状态

// FIFO宽度计算
localparam REQ_PKT_FIFO_WIDTH = QPN_WIDTH + PSN_WIDTH + VALUE_WIDTH + WQE_ID_WIDTH;
localparam REQ_ACK_FIFO_WIDTH = QPN_WIDTH + PSN_WIDTH + 2; // status占2位
localparam REQ_RETRANS_FIFO_WIDTH = QPN_WIDTH + PSN_WIDTH;

// 操作码定义（从VALUE中提取）
localparam [7:0] OPCODE_SEND_ONLY         = 8'b00000100;
localparam [7:0] OPCODE_SEND_FIRST        = 8'b00000000;
localparam [7:0] OPCODE_SEND_MIDDLE       = 8'b00000001;
localparam [7:0] OPCODE_SEND_LAST         = 8'b00000010;
localparam [7:0] OPCODE_WRITE_ONLY        = 8'b00001010;
localparam [7:0] OPCODE_WRITE_FIRST       = 8'b00000110;
localparam [7:0] OPCODE_WRITE_MIDDLE      = 8'b00000111;
localparam [7:0] OPCODE_WRITE_LAST        = 8'b00001000;
localparam [7:0] OPCODE_READ_REQUEST      = 8'b00001100;

// ACK状态码定义
localparam [1:0] ACK_STATUS_ACK          = 2'b00; // ACK
localparam [1:0] ACK_STATUS_NAK          = 2'b01; // NAK
localparam [1:0] ACK_STATUS_READ_RESP    = 2'b10; // READ_RESP

// CQE状态码定义
localparam [1:0] CQE_STATUS_SUCCESS      = 2'b00; // 成功
localparam [1:0] CQE_STATUS_ERROR        = 2'b01; // 错误
localparam [1:0] CQE_STATUS_READ_COMPLETE = 2'b10; // READ操作完成

// =============================================================================
// 内部信号声明
// =============================================================================

// 状态机信号
reg [5:0] current_state;
reg [5:0] next_state;

// FIFO信号 - req_pkt_info
wire [REQ_PKT_FIFO_WIDTH-1:0] req_pkt_fifo_din;
wire [REQ_PKT_FIFO_WIDTH-1:0] req_pkt_fifo_dout;
wire req_pkt_fifo_wr_en;
wire req_pkt_fifo_rd_en;
wire req_pkt_fifo_full;
wire req_pkt_fifo_afull;
wire req_pkt_fifo_empty;
wire req_pkt_fifo_vld;

// FIFO信号 - req_ack_info
wire [REQ_ACK_FIFO_WIDTH-1:0] req_ack_fifo_din;
wire [REQ_ACK_FIFO_WIDTH-1:0] req_ack_fifo_dout;
wire req_ack_fifo_wr_en;
wire req_ack_fifo_rd_en;
wire req_ack_fifo_full;
wire req_ack_fifo_afull;
wire req_ack_fifo_empty;
wire req_ack_fifo_vld;

// FIFO信号 - req_retrans_info
wire [REQ_RETRANS_FIFO_WIDTH-1:0] req_retrans_fifo_din;
wire [REQ_RETRANS_FIFO_WIDTH-1:0] req_retrans_fifo_dout;
wire req_retrans_fifo_wr_en;
wire req_retrans_fifo_rd_en;
wire req_retrans_fifo_full;
wire req_retrans_fifo_afull;
wire req_retrans_fifo_empty;
wire req_retrans_fifo_vld;

// key_value_cam信号
wire [QPN_WIDTH+PSN_WIDTH-1:0] cam_key_in;
wire [VALUE_WIDTH+WQE_ID_WIDTH-1:0] cam_value_in;
wire                          cam_wr_en;
wire                          cam_del_en;
wire                          cam_busy;
wire [QPN_WIDTH+PSN_WIDTH-1:0] cam_get_key;
wire [VALUE_WIDTH+WQE_ID_WIDTH-1:0] cam_get_value;
wire                          cam_get_ok;

// 临时寄存器
reg [QPN_WIDTH-1:0] current_qpn;
reg [PSN_WIDTH-1:0] current_psn;
reg [VALUE_WIDTH-1:0] current_value;
reg [WQE_ID_WIDTH-1:0] current_wqe_id;
reg [1:0] current_status;
reg current_is_retransmit;

// CQ输出寄存器
reg cq_trigger;
reg [1:0] cq_status_reg;
reg [WQE_ID_WIDTH-1:0] cq_wqe_id_reg;
reg [QPN_WIDTH-1:0] cq_qpn_reg;

// CAM值缓存（用于重传情况）
reg [VALUE_WIDTH-1:0] cam_value_data_reg;
reg [WQE_ID_WIDTH-1:0] cam_value_wqe_id_reg;

// 操作码解析
wire [7:0] current_opcode;
wire is_send_only;
wire is_send_last;
wire is_write_only;
wire is_write_last;
wire is_read_request;
wire should_generate_cqe;

// CAM值解析
wire [VALUE_WIDTH-1:0] cam_get_value_data;
wire [WQE_ID_WIDTH-1:0] cam_get_value_wqe_id;

// =============================================================================
// FIFO实例化
// =============================================================================

// req_pkt_info_fifo实例化
xpm_fifo_sync #(
    .FIFO_DEPTH       (FIFO_DEPTH),
    .DATA_WIDTH       (REQ_PKT_FIFO_WIDTH),
    .READ_MODE        ("fwft"),
    .PROG_FULL_THRESH (FIFO_DEPTH - 4)
) req_pkt_fifo_inst (
        .clk       (clk),
    .rst       (~rst_n),     // xpm_fifo 使用高有效复位
    .din       (req_pkt_fifo_din),
    .wr_en     (req_pkt_fifo_wr_en),
    .rd_en     (req_pkt_fifo_rd_en),
    .dout      (req_pkt_fifo_dout),
    .full      (req_pkt_fifo_full),
    .prog_full (req_pkt_fifo_afull),
    .empty     (req_pkt_fifo_empty)
);

assign req_pkt_fifo_din = {req_pkt_qpn, req_pkt_psn, req_pkt_value, req_pkt_wqe_id};
assign req_pkt_fifo_wr_en = req_pkt_vld && req_pkt_rdy;
assign req_pkt_rdy = !req_pkt_fifo_afull;
assign req_pkt_fifo_vld = !req_pkt_fifo_empty;

// req_ack_info_fifo实例化
xpm_fifo_sync #(
    .FIFO_DEPTH       (FIFO_DEPTH),
    .DATA_WIDTH       (REQ_ACK_FIFO_WIDTH),
    .READ_MODE        ("fwft"),
    .PROG_FULL_THRESH (FIFO_DEPTH - 4)
) req_ack_fifo_inst (
    .clk       (clk),
    .rst       (~rst_n),     // xpm_fifo 使用高有效复位
    .din       (req_ack_fifo_din),
    .wr_en     (req_ack_fifo_wr_en),
    .rd_en     (req_ack_fifo_rd_en),
    .dout      (req_ack_fifo_dout),
    .full      (req_ack_fifo_full),
    .prog_full (req_ack_fifo_afull),
    .empty     (req_ack_fifo_empty)
);

assign req_ack_fifo_din = {req_ack_qpn, req_ack_psn, req_ack_status};
assign req_ack_fifo_wr_en = req_ack_vld && req_ack_rdy;
assign req_ack_rdy = !req_ack_fifo_afull;
assign req_ack_fifo_vld = !req_ack_fifo_empty;

// req_retrans_info_fifo实例化
xpm_fifo_sync #(
    .FIFO_DEPTH       (FIFO_DEPTH),
    .DATA_WIDTH       (REQ_RETRANS_FIFO_WIDTH),
    .READ_MODE        ("fwft"),
    .PROG_FULL_THRESH (FIFO_DEPTH - 4)
) req_retrans_fifo_inst (
    .clk       (clk),
    .rst       (~rst_n),     // xpm_fifo 使用高有效复位
    .din       (req_retrans_fifo_din),
    .wr_en     (req_retrans_fifo_wr_en),
    .rd_en     (req_retrans_fifo_rd_en),
    .dout      (req_retrans_fifo_dout),
    .full      (req_retrans_fifo_full),
    .prog_full (req_retrans_fifo_afull),
    .empty     (req_retrans_fifo_empty)
);

assign req_retrans_fifo_din = {req_retrans_qpn, req_retrans_psn};
assign req_retrans_fifo_wr_en = req_retrans_vld && req_retrans_rdy;
assign req_retrans_rdy = !req_retrans_fifo_afull;
assign req_retrans_fifo_vld = !req_retrans_fifo_empty;

// =============================================================================
// key_value_cam实例化（扩展为包含wqe_id）
// =============================================================================

key_value_cam #(
    .KEY_WIDTH   (QPN_WIDTH + PSN_WIDTH),
    .VALUE_WIDTH (VALUE_WIDTH + WQE_ID_WIDTH),
    .KV_MAXNUM   (KV_MAXNUM)
) kv_cam_inst (
    .clk           (clk),
    .rst           (~rst_n),   // key_value_cam 使用高有效复位
    .set_key_in    (cam_key_in),
    .set_value_in  (cam_value_in),
    .set_wr_in     (cam_wr_en),
    .set_del_in    (cam_del_en),
    .set_busy      (cam_busy),
    .get_key_in    (cam_get_key),
    .get_value_out (cam_get_value),
    .get_ok        (cam_get_ok)
);

// CAM值解析
assign cam_get_value_data = cam_get_value[VALUE_WIDTH+WQE_ID_WIDTH-1:WQE_ID_WIDTH];
assign cam_get_value_wqe_id = cam_get_value[WQE_ID_WIDTH-1:0];

// =============================================================================
// 状态机控制逻辑
// =============================================================================

// 状态寄存器更新
always @(posedge clk) begin
    if (!rst_n) begin
        current_state <= STATE_IDLE;
    end else begin
        current_state <= next_state;
    end
end

// 下一状态逻辑
always @(*) begin
    next_state = current_state;
    
    case (current_state)
        STATE_IDLE: begin
            if (req_pkt_fifo_vld) begin
                next_state = STATE_PROCESS_NEW_PKT;
            end else if (req_ack_fifo_vld) begin
                next_state = STATE_PROCESS_ACK;
            end else if (req_retrans_fifo_vld) begin
                next_state = STATE_PROCESS_RETRANSMIT;
            end
        end
        
        STATE_PROCESS_NEW_PKT: begin
            if (!cam_busy) begin
                next_state = STATE_PKT_CREATE;
            end
        end
        
        STATE_PROCESS_ACK: begin
            if (current_status == ACK_STATUS_NAK) begin // NAK
                next_state = STATE_PROCESS_RETRANSMIT;
            end else begin
                if (!cam_busy) begin
                    // 检查是否需要生成CQE
                    if (should_generate_cqe) begin
                        next_state = STATE_CQ_OUTPUT;
                    end else begin
                        next_state = STATE_IDLE;
                    end
                end
            end
        end
        
        STATE_PROCESS_RETRANSMIT: begin
            if (!cam_busy) begin
                next_state = STATE_PKT_CREATE;
            end
        end
        
        STATE_PKT_CREATE: begin
            if (pkt_create_rdy) begin
                next_state = STATE_IDLE;
            end
        end
        
        STATE_CQ_OUTPUT: begin
            // 等待用户准备好接收CQE
            if (cq_rdy && cq_vld) begin
                next_state = STATE_IDLE;
            end
        end
        
        default: begin
            next_state = STATE_IDLE;
        end
    endcase
end

// FIFO读使能控制
assign req_pkt_fifo_rd_en = (current_state == STATE_IDLE) && (next_state == STATE_PROCESS_NEW_PKT);
assign req_ack_fifo_rd_en = (current_state == STATE_IDLE) && (next_state == STATE_PROCESS_ACK);
assign req_retrans_fifo_rd_en = (current_state == STATE_IDLE) && (next_state == STATE_PROCESS_RETRANSMIT);

// 临时寄存器更新
always @(posedge clk) begin
    if (!rst_n) begin
        current_qpn <= 0;
        current_psn <= 0;
        current_value <= 0;
        current_wqe_id <= 0;
        current_status <= 0;
        current_is_retransmit <= 0;
        cam_value_data_reg <= 0;
        cam_value_wqe_id_reg <= 0;
    end else begin
        if (req_pkt_fifo_rd_en) begin
            {current_qpn, current_psn, current_value, current_wqe_id} <= req_pkt_fifo_dout;
            current_is_retransmit <= 0;
        end else if (req_ack_fifo_rd_en) begin
            {current_qpn, current_psn, current_status} <= req_ack_fifo_dout;
            current_is_retransmit <= 0;
        end else if (req_retrans_fifo_rd_en) begin
            {current_qpn, current_psn} <= req_retrans_fifo_dout;
            current_is_retransmit <= 1;
        end
        
        // 缓存CAM值（用于重传情况）
        if (cam_get_ok && current_is_retransmit) begin
            cam_value_data_reg <= cam_get_value_data;
            cam_value_wqe_id_reg <= cam_get_value_wqe_id;
        end
    end
end

// 操作码解析
assign current_opcode = current_value[7:0];
assign is_send_only = (current_opcode == OPCODE_SEND_ONLY);
assign is_send_last = (current_opcode == OPCODE_SEND_LAST);
assign is_write_only = (current_opcode == OPCODE_WRITE_ONLY);
assign is_write_last = (current_opcode == OPCODE_WRITE_LAST);
assign is_read_request = (current_opcode == OPCODE_READ_REQUEST);

// CQE生成条件判断
// 对于ACK状态：只有SEND/WRITE的ONLY/LAST操作生成CQE
// 对于READ_RESP状态：所有READ_RESP都生成CQE（已在rcv_ack模块确认过ONLY/LAST类型）
assign should_generate_cqe = 
    ((current_status == ACK_STATUS_ACK) && (is_send_only || is_send_last || is_write_only || is_write_last)) ||
    (current_status == ACK_STATUS_READ_RESP);

// key_value_cam控制信号
assign cam_key_in = {current_qpn, current_psn};
assign cam_value_in = {current_value, current_wqe_id};
assign cam_wr_en = (current_state == STATE_PROCESS_NEW_PKT);
assign cam_del_en = (current_state == STATE_PROCESS_ACK) && (current_status != ACK_STATUS_NAK);
assign cam_get_key = {current_qpn, current_psn};

// 输出到pkt_create模块
assign pkt_create_qpn = current_qpn;
assign pkt_create_psn = current_psn;
assign pkt_create_value = current_value;
assign pkt_create_vld = (current_state == STATE_PKT_CREATE);

// 完成事件生成
always @(posedge clk) begin
    if (!rst_n) begin
        cq_trigger <= 0;
        cq_status_reg <= 0;
        cq_wqe_id_reg <= 0;
        cq_qpn_reg <= 0;
    end else begin
        case (current_state)
            STATE_PROCESS_ACK: begin
                if (!cam_busy && (current_status != ACK_STATUS_NAK) && should_generate_cqe) begin
                    // 准备CQE信息
                    cq_trigger <= 1;
                    cq_qpn_reg <= current_qpn;
                    
                    // CQE状态码映射
                    case (current_status)
                        ACK_STATUS_ACK: begin
                            // ACK状态：成功完成SEND/WRITE操作
                            cq_status_reg <= CQE_STATUS_SUCCESS;
                            cq_wqe_id_reg <= current_wqe_id;
                        end
                        ACK_STATUS_READ_RESP: begin
                            // READ_RESP状态：成功完成READ操作
                            cq_status_reg <= CQE_STATUS_READ_COMPLETE;
                            // 对于重传情况，从CAM中获取WQE ID
                            if (current_is_retransmit) begin
                                cq_wqe_id_reg <= cam_value_wqe_id_reg;
                            end else begin
                                cq_wqe_id_reg <= current_wqe_id;
                            end
                        end
                        default: begin
                            cq_status_reg <= CQE_STATUS_SUCCESS;
                            cq_wqe_id_reg <= current_wqe_id;
                        end
                    endcase
                end
            end
            
            STATE_CQ_OUTPUT: begin
                // 保持CQE信息直到用户确认
                if (cq_rdy && cq_trigger) begin
                    // 用户已准备好，可以清除CQE触发信号
                    cq_trigger <= 0;
                end
            end
            
            default: begin
                // 其他状态保持CQE信息不变
            end
        endcase
    end
end

// CQ输出接口（移除PSN输出）
assign cq_qpn = cq_qpn_reg;
assign cq_wqe_id = cq_wqe_id_reg;
assign cq_status = cq_status_reg;
assign cq_vld = cq_trigger;

endmodule