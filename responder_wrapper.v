// =============================================================================

// responder_wrapper.v
// 功能：Responder 完整集成 wrapper
// 整合 MPT lookup → 校验 → MTT 翻译 → DMA 写 → ACK
// 这是可直接实例化到顶层 FPGA 设计的完整模块
// =============================================================================

module responder_wrapper #(
    parameter MPT_DEPTH        = 256,
    parameter MTT_DEPTH        = 4096,
        parameter MAX_MTT_SEGMENTS = 4,
    parameter PAGE_SHIFT       = 12,
    parameter PAGE_SIZE        = 4096,
    parameter DMA_DATA_WIDTH   = 512,
    parameter DMA_ADDR_WIDTH   = 64,
    parameter QPN_WIDTH        = 16,
    parameter PSN_WIDTH        = 24
) (
    input  wire                         clk,
    input  wire                         rst_n,

    // ========================================================================
    // 来自 parser 的 RDMA 请求 (WRITE / ATOMIC / SEND)
    // ========================================================================
    input  wire                         recv_req_valid,
    output wire                         recv_req_ready,
    input  wire [63:0]                  recv_va,
    input  wire [31:0]                  recv_rkey,
    input  wire [31:0]                  recv_dma_len,
    input  wire [QPN_WIDTH-1:0]         recv_dqpn,
    input  wire [PSN_WIDTH-1:0]         recv_psn,
    input  wire [7:0]                   recv_opcode,  // RC opcode: FIRST/MIDDLE/LAST/ONLY/ATOMIC
    // ========================================================================
    // AtomicETH 头字段 (ATOMIC 包专用)
    // ========================================================================
    input  wire [63:0]                  recv_atomic_swap,    // AtomicETH.Swap (待写入值)
    input  wire [63:0]                  recv_atomic_compare, // AtomicETH.Compare (比较值)

    // ========================================================================
    // MPT BRAM: 256 entries × 256 bits
    // 由软件/驱动在 MR 注册时写入
    // ========================================================================
    // MPT 结构: {valid, key[7:0], pd_id[15:0], access[3:0], base_va[63:0],
    //            length[63:0], seg_cnt[7:0], reserved[90:0]}
    // access: bit3=LOCAL_WRITE, bit2=REMOTE_ATOMIC,
    //         bit1=REMOTE_READ, bit0=REMOTE_WRITE

    // ========================================================================
    // MTT Segment BRAM: (MPT_DEPTH * MAX_MTT_SEGMENTS) × 128 bits
    // ========================================================================
    // 段结构: {start_page[31:0], mtt_base[31:0], page_count[31:0], resv[31:0]}

    // ========================================================================
    // MTT BRAM: MTT_DEPTH × 64 bits (物理页地址)
    // ========================================================================

    // ========================================================================
    // 网络接收 payload 数据
    // ========================================================================
    input  wire [DMA_DATA_WIDTH-1:0]    net_rx_data,
    input  wire                         net_rx_valid,
    input  wire                         net_rx_eop,   // 当前包 payload 最后一拍
    output wire                         net_rx_ready,

        // ========================================================================
        // PCIe DMA 写接口
        // ========================================================================
        output wire                         pcie_wr_valid,
        input  wire                         pcie_wr_ready,
        output wire [DMA_ADDR_WIDTH-1:0]    pcie_wr_addr,
        output wire [DMA_DATA_WIDTH-1:0]    pcie_wr_data,
        output wire [DMA_DATA_WIDTH/8-1:0]  pcie_wr_strb,
        output wire                         pcie_wr_last,

        // ========================================================================
        // PCIe DMA 读接口 (Atomic RMW 用 — 未来接入 pcie_dma_reader)
        // ========================================================================
        output wire                         pcie_rd_req_valid,
        input  wire                         pcie_rd_req_ready,
        output wire [DMA_ADDR_WIDTH-1:0]    pcie_rd_req_addr,
        output wire [5:0]                   pcie_rd_req_len,     // 固定 8 字节 (64-bit)
        input  wire                         pcie_rd_resp_valid,
        input  wire [DMA_DATA_WIDTH-1:0]    pcie_rd_resp_data,

        // ========================================================================
        // ACK 输出
        // ========================================================================
        output wire                         ack_req_valid,
        output wire [QPN_WIDTH-1:0]         ack_qpn,
        output wire [PSN_WIDTH-1:0]         ack_psn,
        output wire [127:0]                 ack_wqe_info,
        input  wire                         ack_req_ready,

        // ========================================================================
        // Atomic 操作完成指示 (统计调试用)
        // ========================================================================
        output wire                         atomic_op_done        // 脉冲: Atomic Compare & Swap 完成

    // ========================================================================
    // 外部 BRAM 接口 (由顶层实例化并连接)
    // ========================================================================
    // MPT
    input  wire [255:0]                 ext_mpt_rdata,
    output wire [7:0]                   ext_mpt_raddr,
    // MTT Seg
    input  wire [127:0]                 ext_mttseg_rdata,
    output wire [7:0]                   ext_mttseg_raddr,
    // MTT
    input  wire [63:0]                  ext_mtt_rdata,
    output wire [11:0]                  ext_mtt_raddr,
    // QP Context
    input  wire [31:0]                  ext_qpctx_rdata,
    output wire [7:0]                   ext_qpctx_raddr
);

// ============================================================================
// 子模块互连信号
// ============================================================================

// Atomic 操作码 (IBTA Vol1 Table 96: 0x13 = Compare & Swap)
localparam OPCODE_ATOMIC_CMP_SWAP = 8'h13;

// MPT lookup → 校验结果
wire        mpt_result_valid;
wire        mpt_result_pass;
wire [3:0]  mpt_result_flags;
wire [7:0]  mpt_error_code;
wire [63:0] mr_base_va;
wire [63:0] mr_length;
wire [7:0]  mr_seg_cnt;
wire [15:0] mr_pd_id;

// 地址翻译
wire [63:0] va_offset_calc;
wire        xlat_done;
wire        xlat_error;
wire [63:0] phys_page_base;

localparam DMA_BYTES_PER_BEAT = DMA_DATA_WIDTH / 8;

// pcie_dma_writer 跨页翻译信号
wire        dma_next_page_req;
wire        dma_next_page_ready;
wire [63:0] dma_next_phys_page;

// pcie_dma_writer 控制/状态
wire        dma_busy;
wire        dma_done;
wire        dma_error;
reg         dma_start_pulse;
reg [63:0]  dma_start_pa;
reg [31:0]  dma_start_len;
reg [5:0]   dma_first_off_r;
reg         dma_xlat_err;

// 状态机
reg  [3:0]  fsm_state;
localparam FSM_IDLE      = 4'd0;
localparam FSM_MPT       = 4'd1;
localparam FSM_CHECK     = 4'd2;
localparam FSM_MTT       = 4'd3;
localparam FSM_DMA       = 4'd4;
localparam FSM_ACK       = 4'd5;
localparam FSM_ERR       = 4'd6;
localparam FSM_WAIT_CONT = 4'd7;
localparam FSM_ATOMIC     = 4'd8;  // Atomic RMW 序列专用状态

reg  [63:0] va_latched;
reg  [31:0] rkey_latched;
reg  [31:0] dma_len_latched;
reg  [QPN_WIDTH-1:0] dqpn_latched;
reg  [PSN_WIDTH-1:0] psn_latched;
reg  [7:0]  opcode_latched;       // 当前包 opcode
reg  [PSN_WIDTH-1:0] exp_psn;     // 多包传输期望的下一个 PSN
reg  [23:0] msn_r;          // ACK Message Sequence Number
reg  ack_trigger_reg;
reg  ack_nak;
reg  [7:0] ack_synd;

// Atomic 专用寄存器
reg  [63:0] atomic_swap_r;       // 锁存的 AtomicETH.Swap
reg  [63:0] atomic_compare_r;    // 锁存的 AtomicETH.Compare
reg  [63:0] atomic_orig_val_r;   // RMW 前从内存读出的原始值
reg  [1:0]  atomic_sub_state;    // FSM_ATOMIC 内部子状态
// FIX: 新增 atomic_dma_issued 标志，替代原 dma_start_pa != '0 判断
//      避免物理地址为 0 时（合法 MR 起始地址 0）误判为"未发起 DMA 写"
reg         atomic_dma_issued;   // Atomic CMP 匹配后已发起 DMA 写
localparam ATOMIC_SUB_READ    = 2'd0;  // 发 PCIe 读请求
localparam ATOMIC_SUB_WAIT    = 2'd1;  // 等待读响应
localparam ATOMIC_SUB_CMP     = 2'd2;  // 比较 + 发起 DMA 写
localparam ATOMIC_SUB_ACK     = 2'd3;  // 等 DMA 写完 + 发 AtomicACK

// Atomic PCIe 读超时计数器 (可配置阈值, 默认 4096 个周期)
parameter ATOMIC_RD_TIMEOUT_CYCLES = 4096;
reg [11:0] atomic_rd_timeout_cnt;   // 12-bit 计数器, 覆盖 0~4095

// PCIe 读响应错误标志 (pcie_rd_req_ready 超时未 assert 或响应丢失)
reg        atomic_rd_err;

// ============================================================================
// FSM
// ============================================================================
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        fsm_state       <= FSM_IDLE;
        va_latched      <= 0;
        rkey_latched    <= 0;
        dma_len_latched <= 0;
        dqpn_latched    <= 0;
        psn_latched     <= 0;
        opcode_latched  <= 0;
        exp_psn         <= 0;
        msn_r           <= 24'd0;
                ack_trigger_reg <= 0;
        ack_nak         <= 0;
        ack_synd        <= 0;
        atomic_swap_r    <= 64'd0;
        atomic_compare_r <= 64'd0;
        atomic_orig_val_r <= 64'd0;
        atomic_sub_state <= ATOMIC_SUB_READ;
        atomic_rd_timeout_cnt <= 12'd0;
        atomic_rd_err   <= 1'b0;
        atomic_dma_issued <= 1'b0;
    end else begin
        case (fsm_state)
            FSM_IDLE: begin
                ack_trigger_reg <= 0;
                // FIX: 返回 IDLE 时清零 atomic_dma_issued
                atomic_dma_issued <= 1'b0;
                if (recv_req_valid) begin
                    va_latched      <= recv_va;
                    rkey_latched    <= recv_rkey;
                    dma_len_latched <= recv_dma_len;
                    dqpn_latched    <= recv_dqpn;
                    psn_latched     <= recv_psn;
                    opcode_latched  <= recv_opcode;
                    // Atomic 包: 锁存 AtomicETH 头字段
                    if (recv_opcode == OPCODE_ATOMIC_CMP_SWAP) begin
                        atomic_swap_r    <= recv_atomic_swap;
                        atomic_compare_r <= recv_atomic_compare;
                    end
                    exp_psn         <= recv_psn + 1'b1;  // 首包 PSN+1 = 期望下一包
                    fsm_state       <= FSM_MPT;
                end
            end

            FSM_MPT: begin
                fsm_state <= FSM_CHECK;
            end

            FSM_CHECK: begin
                if (mpt_result_pass) begin
                    if (dma_len_latched == 0) begin
                        fsm_state <= FSM_ACK;
                        ack_nak   <= 0;
                        ack_synd  <= 8'h00;
                    end else begin
                        fsm_state <= FSM_MTT;
                    end
                end else begin
                    fsm_state <= FSM_ERR;
                    ack_nak   <= 1'b1;
                    ack_synd  <= 8'h62;  // Remote Access Error NAK (AETH: 3'b110+5'b00010)
                end
            end

                        FSM_MTT: begin
                            if (xlat_done) begin
                                if (opcode_latched == OPCODE_ATOMIC_CMP_SWAP) begin
                                    // Atomic: 地址翻译完成, 进入 ATOMIC 状态进行 RMW
                                    // 不启动 DMA 写, 先发 PCIe 读
                                    dma_start_pulse <= 1'b0;
                                    atomic_sub_state <= ATOMIC_SUB_READ;
                                    fsm_state        <= FSM_ATOMIC;
                                end else begin
                                    // WRITE/SEND: 翻译完成, 准备 DMA 起始参数
                                    dma_start_pa    <= phys_page_base + ((va_latched - mr_base_va) & (PAGE_SIZE - 1));
                                    dma_start_len   <= dma_len_latched;
                                    dma_first_off_r <= (phys_page_base + ((va_latched - mr_base_va) & (PAGE_SIZE - 1)))[5:0];
                                    dma_xlat_err    <= 1'b0;
                                    dma_start_pulse <= 1'b1;
                                    fsm_state       <= FSM_DMA;
                                end
                            end else if (xlat_error) begin
                                fsm_state <= FSM_ERR;
                                ack_nak   <= 1'b1;
                                ack_synd  <= 8'h62;  // Remote Access Error NAK
                            end else begin
                                dma_start_pulse <= 1'b0;
                            end
                        end

            FSM_DMA: begin
                dma_start_pulse <= 1'b0;  // 单拍脉冲
                if (dma_xlat_err) begin
                    fsm_state <= FSM_ERR;
                    ack_nak   <= 1'b1;
                    ack_synd  <= 8'h62;
                end else if (dma_done) begin
                    // pcie_dma_writer 完成整个传输
                    fsm_state <= FSM_ACK;
                    ack_nak   <= 1'b0;
                    ack_synd  <= 8'h00;
                end else if (dma_error) begin
                    fsm_state <= FSM_ERR;
                    ack_nak   <= 1'b1;
                    ack_synd  <= 8'h62;
                end else if (net_rx_eop && net_rx_valid && net_rx_ready
                             && (dma_start_len > DMA_BYTES_PER_BEAT)) begin
                    // 当前网络包 payload 消耗完, 但总传输未结束
                    // → 等待 WRITE_MIDDLE/LAST 续包
                    fsm_state <= FSM_WAIT_CONT;
                end
            end

            FSM_WAIT_CONT: begin
                // 等待 WRITE_MIDDLE 或 WRITE_LAST 续包
                ack_trigger_reg <= 0;
                if (recv_req_valid) begin
                    if (recv_psn != exp_psn) begin
                        // PSN 乱序 → Out-of-Sequence NAK (AETH syndrome 0x60)
                        fsm_state <= FSM_ERR;
                        ack_nak   <= 1'b1;
                        ack_synd  <= 8'h60;
                    end else begin
                        psn_latched    <= recv_psn;
                        opcode_latched <= recv_opcode;
                        exp_psn        <= recv_psn + 1'b1;
                        fsm_state      <= FSM_DMA;
                    end
                end
            end

            FSM_ACK: begin
                ack_trigger_reg <= 1'b1;
                if (ack_req_ready) begin
                    fsm_state <= FSM_IDLE;
                    if (!ack_nak)
                        msn_r <= msn_r + 1'b1;  // 每次 WRITE 完成 ACK, MSN 递增
                end
            end

                        // ================================================================
            // FSM_ATOMIC: Atomic RMW 序列
            // 在 MTT 完成地址翻译后进入, 内部按子状态推进
            // ================================================================
            FSM_ATOMIC: begin
                case (atomic_sub_state)
                    ATOMIC_SUB_READ: begin
                        // 发 PCIe 读请求 (8 字节, 目标物理地址 = phys_page_base + offset)
                        if (pcie_rd_req_valid && pcie_rd_req_ready) begin
                            atomic_rd_timeout_cnt <= 12'd0;
                            atomic_rd_err         <= 1'b0;
                            atomic_sub_state <= ATOMIC_SUB_WAIT;
                        end else if (atomic_rd_timeout_cnt >= ATOMIC_RD_TIMEOUT_CYCLES) begin
                            // pcie_rd_req_ready 长时间不响应 → FSM_ERR + NAK
                            ack_nak   <= 1'b1;
                            ack_synd  <= 8'h62;
                            fsm_state <= FSM_ERR;
                            atomic_sub_state <= ATOMIC_SUB_READ;
                        end else begin
                            atomic_rd_timeout_cnt <= atomic_rd_timeout_cnt + 1'b1;
                        end
                    end

                    ATOMIC_SUB_WAIT: begin
                        // 等待 PCIe 读响应 (pcie_rd_resp_valid)
                        // 带超时计数器: 超过 ATOMIC_RD_TIMEOUT_CYCLES 个周期 → FSM_ERR + NAK
                        if (pcie_rd_resp_valid) begin
                            atomic_orig_val_r <= pcie_rd_resp_data[63:0];  // 取前 8 字节
                            atomic_sub_state  <= ATOMIC_SUB_CMP;
                        end else if (atomic_rd_timeout_cnt >= ATOMIC_RD_TIMEOUT_CYCLES) begin
                            ack_nak   <= 1'b1;
                            ack_synd  <= 8'h62;
                            fsm_state <= FSM_ERR;
                            atomic_sub_state <= ATOMIC_SUB_READ;
                        end else begin
                            atomic_rd_timeout_cnt <= atomic_rd_timeout_cnt + 1'b1;
                        end
                    end

                    ATOMIC_SUB_CMP: begin
                        // 比较: 原始值 == AtomicETH.Compare ?
                        if (atomic_orig_val_r == atomic_compare_r) begin
                            // 匹配 → 发起 DMA 写 (swap 值写入目标地址)
                            // 复用 pcie_dma_writer: 单 8 字节写, len=8, off=0
                            dma_start_pa    <= phys_page_base + ((va_latched - mr_base_va) & (PAGE_SIZE - 1));
                            dma_start_len   <= 32'd8;
                            dma_first_off_r <= (phys_page_base + ((va_latched - mr_base_va) & (PAGE_SIZE - 1)))[5:0];
                            dma_xlat_err    <= 1'b0;
                            dma_start_pulse <= 1'b1;
                            // 替换 DMA writer 的内联数据源: 注入 swap 值
                            atomic_sub_state <= ATOMIC_SUB_ACK;
                            // FIX: 记录 DMA 写已发起，避免 dma_start_pa==0 时误判
                            atomic_dma_issued <= 1'b1;
                        end else begin
                            // 不匹配 → 不写, 直接发 AtomicACK (返回原始值)
                            dma_start_pulse <= 1'b0;
                            atomic_sub_state <= ATOMIC_SUB_ACK;
                            // FIX: 未发起 DMA 写，保持清零
                            atomic_dma_issued <= 1'b0;
                        end
                    end

                    ATOMIC_SUB_ACK: begin
                        dma_start_pulse <= 1'b0;
                        // 超时回退路径: PCIe 读超时, 发 NAK
                        if (atomic_rd_err) begin
                            ack_trigger_reg <= 1'b1;
                            ack_nak         <= 1'b1;
                            ack_synd        <= 8'h60;  // Out-of-Sequence / timeout NAK
                            if (ack_req_ready) begin
                                fsm_state        <= FSM_IDLE;
                                atomic_sub_state <= ATOMIC_SUB_READ;
                            end
                        // 若发起了 DMA 写, 需等待写入完成
                        // FIX: 使用 atomic_dma_issued 代替 dma_start_pa != '0 判断
                        //      避免物理地址恰好为 0 时（合法 Host MR 起始地址）被误判为"未发起 DMA 写"
                        end else if (atomic_dma_issued) begin
                            // swap 写情况: 等待 dma_done
                            if (dma_done) begin
                                ack_trigger_reg <= 1'b1;
                                ack_nak         <= 1'b0;
                                ack_synd        <= 8'h00;  // AtomicACK success
                                if (ack_req_ready) begin
                                    fsm_state        <= FSM_IDLE;
                                    msn_r            <= msn_r + 1'b1;
                                    atomic_sub_state <= ATOMIC_SUB_READ;
                                end
                            end else if (dma_error) begin
                                fsm_state <= FSM_ERR;
                                ack_nak   <= 1'b1;
                                ack_synd  <= 8'h62;
                            end
                        end else begin
                            // 不匹配: 不发 DMA, 直接 ACK
                            ack_trigger_reg <= 1'b1;
                            ack_nak         <= 1'b0;
                            ack_synd        <= 8'h00;
                            if (ack_req_ready) begin
                                fsm_state        <= FSM_IDLE;
                                msn_r            <= msn_r + 1'b1;
                                atomic_sub_state <= ATOMIC_SUB_READ;
                            end
                        end
                    end

                    default: begin
                        atomic_sub_state <= ATOMIC_SUB_READ;
                        fsm_state        <= FSM_ERR;
                        ack_nak          <= 1'b1;
                        ack_synd         <= 8'h60;
                    end
                endcase
            end

            FSM_ERR: begin
                ack_trigger_reg <= 1'b1;
                if (ack_req_ready)
                    fsm_state <= FSM_IDLE;
            end

            default:
                fsm_state <= FSM_IDLE;
        endcase
    end
end

assign recv_req_ready = (fsm_state == FSM_IDLE) || (fsm_state == FSM_WAIT_CONT);

// ============================================================================
// MPT 查表实例
// ============================================================================

// va_offset = VA - base_va (组合逻辑计算)
assign va_offset_calc = va_latched - mr_base_va;

mpt_lookup #(
    .MPT_DEPTH     (MPT_DEPTH),
    .MPT_IDX_WIDTH (8),
    .PD_WIDTH      (16),
    .ENTRY_WIDTH   (256)
) u_mpt_lookup (
    .clk              (clk),
    .rst_n            (rst_n),
    .lookup_valid     (fsm_state == FSM_MPT),
    .lookup_ready     (),
    .lookup_rkey      (rkey_latched),
    .lookup_va        (va_latched),
    .lookup_dma_len   (dma_len_latched),
    .lookup_qp_pd     (ext_qpctx_rdata[31:16]),
    .mpt_addr         (ext_mpt_raddr),
    .mpt_rdata        (ext_mpt_rdata),
    .result_valid     (mpt_result_valid),
    .result_pass      (mpt_result_pass),
    .result_flags     (mpt_result_flags),
    .result_error_code(mpt_error_code),
    .mr_base_va       (mr_base_va),
    .mr_length        (mr_length),
    .mr_seg_count     (mr_seg_cnt),
    .mr_pd_id         (mr_pd_id)
);

// ============================================================================
// MTT 多段翻译实例
// ============================================================================
mtt_translate #(
    .MAX_SEGMENTS  (MAX_MTT_SEGMENTS),
    .MTT_DEPTH     (MTT_DEPTH),
    .MTT_IDX_WIDTH (12),
    .PAGE_SHIFT    (PAGE_SHIFT),
    .PAGE_SIZE     (PAGE_SIZE)
) u_mtt_translate (
    .clk             (clk),
    .rst_n           (rst_n),
    .xlat_start      (fsm_state == FSM_CHECK && mpt_result_pass),
    .xlat_done       (xlat_done),
    .xlat_error      (xlat_error),
    .xlat_va_offset  (va_offset_calc),
    .xlat_seg_count  (mr_seg_cnt),
    .seg_rd_addr     (ext_mttseg_raddr),
    .seg_rd_data     (ext_mttseg_rdata),
    .mtt_addr        (ext_mtt_raddr),
    .mtt_rdata       (ext_mtt_rdata),
    .phys_page_base  (phys_page_base),
    .mtt_entry_index (),
        .next_page_req   (dma_next_page_req),
    .next_page_ready (dma_next_page_ready),
    .next_phys_page  (dma_next_phys_page),
    .xlat_state      ()
);

// ============================================================================
// ACK 生成实例
// ============================================================================
resp_ack_gen #(
    .QPN_WIDTH (QPN_WIDTH),
    .PSN_WIDTH (PSN_WIDTH)
) u_resp_ack_gen (
    .clk            (clk),
    .rst_n          (rst_n),
    .ack_trigger    (ack_trigger_reg),
    .ack_qpn_in     (dqpn_latched),
    .ack_psn_in     (psn_latched),
    .ack_syndrome   (ack_synd),
    .ack_msn_in     (msn_r),
    .ack_is_nak     (ack_nak),
    .pkt_req_valid  (ack_req_valid),
    .pkt_req_ready  (ack_req_ready),
    .pkt_qpn        (ack_qpn),
    .pkt_psn        (ack_psn),
    .pkt_wqe_info   (ack_wqe_info),
    .ack_busy       (),
    .ack_sent       ()
);

// ============================================================================
// PCIe 读请求生成 (Atomic RMW 用)
// ============================================================================

// pcie_rd_req 仅在 FSM_ATOMIC + ATOMIC_SUB_READ 子状态下有效
assign pcie_rd_req_valid = (fsm_state == FSM_ATOMIC && atomic_sub_state == ATOMIC_SUB_READ);
assign pcie_rd_req_addr  = phys_page_base + ((va_latched - mr_base_va) & (PAGE_SIZE - 1));
assign pcie_rd_req_len   = 6'd8;  // 固定 8 字节 (64-bit compare/swap)

// ============================================================================
// Atomic Swap 数据注入: 当原子操作需写回 swap 值时,
// 通过 pcie_dma_writer 的 atomic_swap_data/atomic_swap_active 端口注入 swap 值
// (而非从 net_rx_data 读取, 因为 net_rx_data 在包接收完毕后已无有效数据)
// ============================================================================

// Atomic swap 写使能: FSM_ATOMIC + ATOMIC_SUB_ACK, 且 compare 匹配
wire atomic_swap_write_active = (fsm_state == FSM_ATOMIC) &&
                                 (atomic_sub_state == ATOMIC_SUB_ACK) &&
                                 (atomic_orig_val_r == atomic_compare_r);

// Atomic 操作完成指示 (统计调试用)
// 脉冲: FSM_ATOMIC 在 ATOMIC_SUB_ACK 成功发送 AtomicACK 时产生
reg atomic_op_done_r;
always @(posedge clk or negedge rst_n) begin
    if (!rst_n)
        atomic_op_done_r <= 1'b0;
    else
        atomic_op_done_r <= (fsm_state == FSM_ATOMIC) &&
                            (atomic_sub_state == ATOMIC_SUB_ACK) &&
                            ack_trigger_reg && ack_req_ready;
end
assign atomic_op_done = atomic_op_done_r;

// ============================================================================
// QP Context 读地址
// ============================================================================
assign ext_qpctx_raddr = dqpn_latched[7:0];

// ============================================================================
// pcie_dma_writer 实例化 (替代内联 DMA 状态机)
// ============================================================================
pcie_dma_writer #(
    .DATA_WIDTH     (DMA_DATA_WIDTH),
    .ADDR_WIDTH     (DMA_ADDR_WIDTH),
    .BYTES_PER_BEAT (DMA_BYTES_PER_BEAT),
    .PAGE_SHIFT     (PAGE_SHIFT),
    .PAGE_SIZE      (PAGE_SIZE)
) u_pcie_dma_writer (
    .clk              (clk),
    .rst_n            (rst_n),
    .dma_start        (dma_start_pulse),
    .dma_busy         (dma_busy),
    .dma_done         (dma_done),
    .dma_start_pa     (dma_start_pa),
    .dma_total_len    (dma_start_len),
    .dma_first_off    (dma_first_off_r),
        .next_page_req    (dma_next_page_req),
    .next_phys_page   (dma_next_phys_page),
    .next_page_valid  (dma_next_page_ready),
    .next_page_error  (xlat_error),       // 翻页翻译错误 (EIO)
        .rx_data          (net_rx_data),
    .rx_valid         (net_rx_valid),
    .rx_ready         (net_rx_ready),
    .atomic_swap_data (atomic_swap_r),
    .atomic_swap_active (atomic_swap_write_active),
    .pcie_wr_valid    (pcie_wr_valid),
    .pcie_wr_ready    (pcie_wr_ready),
    .pcie_wr_addr     (pcie_wr_addr),
    .pcie_wr_data     (pcie_wr_data),
    .pcie_wr_be       (pcie_wr_strb),
    .pcie_wr_last     (pcie_wr_last),
    .dma_error        (dma_error)
);

endmodule