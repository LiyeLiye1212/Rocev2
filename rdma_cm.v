// =============================================================================
// rdma_cm.v (修正版: 移除内部 BRAM, 暴露外部 QP Context 写端口)
// FIX: 合并 state 驱动到单一 always 块，消除多驱动错误
// =============================================================================

module rdma_cm #(
    parameter QPN_WIDTH        = 8,
    parameter NET_INFO_WIDTH   = 192,
    parameter FIFO_DEPTH       = 256,
    parameter CM_INFO_WIDTH    = 128
) (
    input  wire                         clk,
    input  wire                         rst_n,

        // 可配置 CM 超时阈值 (时钟周期数, 对应原硬编码 10M)
    input  wire [31:0]                  cfg_cm_timeout,

    input  wire                         cm_valid,
    input  wire [CM_INFO_WIDTH-1:0]     cm_info,
    input  wire [23:0]                  cm_remote_qpn,
    input  wire [15:0]                  cm_remote_pkey,
    input  wire [7:0]                   cm_remote_sl,
    input  wire [47:0]                  cm_local_mac,
    input  wire [47:0]                  cm_remote_mac,
    input  wire [31:0]                  cm_local_ip,
    input  wire [31:0]                  cm_remote_ip,
    input  wire [15:0]                  cm_local_port,
    input  wire [15:0]                  cm_remote_port,
    output wire                         cm_ready,

    output reg  [1:0]                   qp_state,
    output reg  [23:0]                  local_qpn,
    output reg                          cm_connected,
    output reg                          cm_error,
    output reg  [3:0]                   error_code,

    // 外部 QP Context BRAM 写端口
    output wire [QPN_WIDTH-1:0]         qpctx_wr_addr,
    output wire [NET_INFO_WIDTH-1:0]    qpctx_wr_data,
    output wire                         qpctx_wr_en
);

    localparam QP_RESET = 2'b00,
               QP_INIT  = 2'b01,
               QP_RTR   = 2'b10,
               QP_RTS   = 2'b11;

    localparam ERR_NONE          = 4'h0,
               ERR_TIMEOUT       = 4'h1,
               ERR_INVALID_PARAM = 4'h2,
               ERR_QPN_EXHAUSTED = 4'h3;

    localparam ST_IDLE      = 4'd0,
               ST_ALLOC_QPN = 4'd1,
               ST_QP_INIT   = 4'd2,
               ST_WAIT_INIT = 4'd3,
               ST_QP_RTR    = 4'd4,
               ST_WAIT_RTR  = 4'd5,
               ST_QP_RTS    = 4'd6,
               ST_WAIT_RTS  = 4'd7,
               ST_CONNECTED = 4'd8,
               ST_ERROR     = 4'd9;

    localparam OPCODE_CM_CONNECT_REQUEST  = 8'h01,
               OPCODE_CM_CONNECT_RESPONSE = 8'h02,
               OPCODE_CM_DISCONNECT       = 8'h04;

    wire [QPN_WIDTH-1:0] qpn_fifo_din;
    wire [QPN_WIDTH-1:0] qpn_fifo_dout;
    wire                 qpn_fifo_wr_en;
    wire                 qpn_fifo_rd_en;
    wire                 qpn_fifo_full;
    wire                 qpn_fifo_empty;

    xpm_fifo_sync #(
        .FIFO_DEPTH        (FIFO_DEPTH),
        .WRITE_DATA_WIDTH  (QPN_WIDTH),
        .READ_DATA_WIDTH   (QPN_WIDTH),
        .READ_MODE         ("fwft"),
        .FIFO_WRITE_DEPTH  (FIFO_DEPTH),
        .PROG_FULL_THRESH  (FIFO_DEPTH - 8),
        .PROG_EMPTY_THRESH (8),
        .DOUT_RESET_VALUE  ("0"),
        .CDC_SYNC_STAGES   (2)
    ) u_qpn_fifo (
        .clk        (clk),
        .rst        (~rst_n),
        .din        (qpn_fifo_din),
        .wr_en      (qpn_fifo_wr_en),
        .rd_en      (qpn_fifo_rd_en),
        .dout       (qpn_fifo_dout),
        .full       (qpn_fifo_full),
        .empty      (qpn_fifo_empty),
        .prog_full  (),
        .prog_empty ()
    );

    reg                 fifo_initialized;
    reg [QPN_WIDTH-1:0] init_counter;

    always @(posedge clk or negedge rst_n) begin
        if (~rst_n) begin
            fifo_initialized <= 0;
            init_counter     <= 0;
        end else if (!fifo_initialized) begin
            if (init_counter < FIFO_DEPTH)
                init_counter <= init_counter + 1;
            else
                fifo_initialized <= 1;
        end
    end

    assign qpn_fifo_wr_en = !fifo_initialized && !qpn_fifo_full;
    assign qpn_fifo_din   = init_counter;
    assign qpn_fifo_rd_en = (state == ST_ALLOC_QPN) && !qpn_fifo_empty;

    wire [7:0] cm_opcode = cm_info[127:120];
    reg        cm_ready_reg;
    reg        cm_start_reg;
    assign cm_ready = cm_ready_reg;

    always @(posedge clk or negedge rst_n) begin
        if (~rst_n) begin
            cm_ready_reg <= 0;
            cm_start_reg <= 0;
        end else begin
            cm_ready_reg <= 1;
            if (cm_valid && cm_ready_reg) begin
                case (cm_opcode)
                    OPCODE_CM_CONNECT_REQUEST: cm_start_reg <= 1;
                    OPCODE_CM_DISCONNECT:      cm_start_reg <= 0;
                endcase
            end else if (state == ST_CONNECTED || state == ST_ERROR) begin
                cm_start_reg <= 0;
            end
        end
    end

        // 衍生超时阈值: retry = 5x base, safety = 10x base (保持原始 1:5:10 比例)
    wire [31:0] cm_timeout_retry = cfg_cm_timeout * 5'd5;
    wire [31:0] cm_timeout_safe  = cfg_cm_timeout * 4'd10;

    // FIX: 组合信号 timeout_flag，由 timeout_counter 溢出产生，供主状态机使用
    //      替代原来在 timeout_counter always 块中直接驱动 state 的方式，消除多驱动冲突
    wire timeout_flag;
    assign timeout_flag = (timeout_counter >= cm_timeout_safe);

    reg [3:0]  state;
    reg [31:0] timeout_counter;
    reg [2:0]  retry_count;

    // FIX: timeout_counter 只负责计数，不再驱动 state 和 error_code
    //      超时检测通过组合信号 timeout_flag 传递到主状态机中统一处理
    always @(posedge clk or negedge rst_n) begin
        if (~rst_n) begin
            timeout_counter <= 0;
        end else if (state != ST_IDLE && state != ST_CONNECTED && state != ST_ERROR) begin
            if (timeout_counter < cm_timeout_safe)
                timeout_counter <= timeout_counter + 1;
            // FIX: 计数器到达阈值后保持，由 timeout_flag 触发主状态机跳转到 ST_ERROR
        end else begin
            timeout_counter <= 0;
        end
    end

    // FIX: 主状态机统一处理所有 state 驱动，包括超时跳转到 ST_ERROR
    always @(posedge clk or negedge rst_n) begin
        if (~rst_n) begin
            state        <= ST_IDLE;
            qp_state     <= QP_RESET;
            local_qpn    <= 0;
            cm_connected <= 0;
            cm_error     <= 0;
            error_code   <= ERR_NONE;
            retry_count  <= 0;
        end else begin
            case (state)
                ST_IDLE: begin
                    if (cm_start_reg) begin
                        state       <= ST_ALLOC_QPN;
                        retry_count <= 0;
                    end
                end

                ST_ALLOC_QPN: begin
                    if (qpn_fifo_empty) begin
                        state      <= ST_ERROR;
                        error_code <= ERR_QPN_EXHAUSTED;
                    end else begin
                        local_qpn <= {16'h100, qpn_fifo_dout};
                        state     <= ST_QP_INIT;
                    end
                end

                ST_QP_INIT: begin
                    qp_state <= QP_INIT;
                    state    <= ST_WAIT_INIT;
                end

                // FIX: 在等待状态中检测 timeout_flag，超时跳转到 ST_ERROR
                ST_WAIT_INIT: begin
                    if (timeout_flag) begin
                        state      <= ST_ERROR;
                        error_code <= ERR_TIMEOUT;
                    end else if (cm_valid && cm_opcode == OPCODE_CM_CONNECT_RESPONSE) begin
                        state <= ST_QP_RTR;
                    end
                end

                ST_QP_RTR: begin
                    qp_state <= QP_RTR;
                    state    <= ST_WAIT_RTR;
                end

                // FIX: 在等待状态中检测 timeout_flag，超时跳转到 ST_ERROR
                ST_WAIT_RTR: begin
                    if (timeout_flag) begin
                        state      <= ST_ERROR;
                        error_code <= ERR_TIMEOUT;
                    end else if (cm_valid && cm_opcode == OPCODE_CM_CONNECT_RESPONSE) begin
                        state <= ST_QP_RTS;
                    end
                end

                ST_QP_RTS: begin
                    qp_state <= QP_RTS;
                    state    <= ST_WAIT_RTS;
                end

                // FIX: 在等待状态中检测 timeout_flag，超时跳转到 ST_ERROR
                ST_WAIT_RTS: begin
                    if (timeout_flag) begin
                        state      <= ST_ERROR;
                        error_code <= ERR_TIMEOUT;
                    end else if (cm_valid && cm_opcode == OPCODE_CM_CONNECT_RESPONSE) begin
                        state        <= ST_CONNECTED;
                        cm_connected <= 1;
                    end
                end

                ST_CONNECTED: begin
                    if (!cm_start_reg) begin
                        cm_connected <= 0;
                        state        <= ST_IDLE;
                    end
                end

                ST_ERROR: begin
                    cm_error <= 1;
                    if (!cm_start_reg) begin
                        state    <= ST_IDLE;
                        cm_error <= 0;
                    end
                end
            endcase
        end
    end

    reg wr_en_r;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            wr_en_r <= 0;
        else
            wr_en_r <= (state == ST_QP_INIT) || (state == ST_QP_RTR) || (state == ST_QP_RTS);
    end

    assign qpctx_wr_addr = local_qpn[QPN_WIDTH-1:0];
    // [31:16] 由 cm_remote_port 改存 pd_id(=local_qpn[15:0]), 供 responder MPT 的 PD 校验;
    // 远端 UDP 端口固定 4791, 由 packet_builder 直接用常量, 故不再存于 QP Context
    assign qpctx_wr_data = {cm_remote_mac, cm_local_mac, cm_remote_ip, cm_local_ip, local_qpn[15:0], cm_local_port};
    assign qpctx_wr_en   = wr_en_r;

endmodule