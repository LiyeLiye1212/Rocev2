// =============================================================================
// resp_ack_gen.v
// 功能：Responder ACK 生成器
// RDMA Write 完成后发回 ACK; 校验失败发回 NAK (Remote Access Error)
// 输出标准 BTH ACK 格式信息, 对接 packet_builder
// =============================================================================

module resp_ack_gen #(
    parameter QPN_WIDTH = 16,
    parameter PSN_WIDTH = 24
) (
    input  wire                     clk,
    input  wire                     rst_n,

    // ACK 触发
    input  wire                     ack_trigger,        // 脉冲触发
    input  wire [QPN_WIDTH-1:0]     ack_qpn_in,
    input  wire [PSN_WIDTH-1:0]     ack_psn_in,
    input  wire [7:0]              ack_syndrome,       // 0=ACK, 8=NAK(Remote Access Error)
    input  wire [23:0]             ack_msn_in,         // Message Sequence Number
    input  wire                     ack_is_nak,         // 1=NAK

    // 输出到 packet_builder
    output wire                     pkt_req_valid,
    input  wire                     pkt_req_ready,
    output wire [QPN_WIDTH-1:0]     pkt_qpn,
    output wire [PSN_WIDTH-1:0]     pkt_psn,
    output wire [127:0]             pkt_wqe_info,       // 简化的 WQE 信息

    // 状态
    output wire                     ack_busy,
    output wire                     ack_sent
);

localparam ST_IDLE   = 2'd0;
localparam ST_SEND   = 2'd1;
localparam ST_DONE   = 2'd2;

reg [1:0] state;
reg [1:0] next_state;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n)
        state <= ST_IDLE;
    else
        state <= next_state;
end

always @(*) begin
    next_state = state;
    case (state)
        ST_IDLE:
            if (ack_trigger)
                next_state = ST_SEND;

        ST_SEND:
            if (pkt_req_valid && pkt_req_ready)
                next_state = ST_DONE;

        ST_DONE:
            next_state = ST_IDLE;

        default:
            next_state = ST_IDLE;
    endcase
end

// 输出 (组合逻辑, 在 ST_SEND 有效)
assign pkt_req_valid = (state == ST_SEND);
assign pkt_qpn       = ack_qpn_in;
assign pkt_psn       = ack_psn_in;

// WQE info: packet_builder 只取其中的 syndrome 字段 ([111:104]) 构造 AETH,
// opcode 由 packet_builder 自己用 OPCODE_ACK(8'h11) 填, 故此处高 8 位留 0
// wqe_info layout (128b): [127:120]=0, [119:112]=0, [111:104]=syndrome, [103:80]=MSN, [79:0]=0
assign pkt_wqe_info  = {16'd0, ack_syndrome, ack_msn_in, 80'd0};

assign ack_busy = (state != ST_IDLE);
assign ack_sent = (state == ST_DONE);

endmodule