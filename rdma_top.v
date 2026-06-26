// =============================================================================
// rdma_top.v (修正版: 移除内部 u_qpctx_bram, 改用外部 QP Context 读端口)
// SEND 处理已内联至此模块 (resp_vld_r 状态机), 不再使用独立 rq.v 模块.
// =============================================================================

module rdma_top #(
    parameter DATA_WIDTH        = 512,
    parameter QPN_WIDTH         = 16,
    parameter PSN_WIDTH         = 24,
    parameter ADDR_WIDTH        = 64,
    parameter MPT_DEPTH         = 256,
    parameter MTT_DEPTH         = 4096,
    parameter MAX_MTT_SEGMENTS  = 8,
    parameter PAGE_SHIFT        = 12,
    parameter CM_INFO_WIDTH     = 128,
    parameter NET_INFO_WIDTH    = 192
) (
    input  wire                         clk,
    input  wire                         rst_n,
    input  wire [DATA_WIDTH-1:0]        eth_rx_tdata,
    input  wire                         eth_rx_tvalid,
    input  wire                         eth_rx_tlast,
    input  wire [DATA_WIDTH/8-1:0]      eth_rx_tkeep,
    input  wire                         eth_rx_tuser_err,
    output wire                         eth_rx_tready,
    output wire                         ack_tx_req_valid,
    input  wire                         ack_tx_req_ready,
    output wire [QPN_WIDTH-1:0]         ack_tx_qpn,
    output wire [PSN_WIDTH-1:0]         ack_tx_psn,
    output wire [127:0]                 ack_tx_wqe_info,
    output wire                         pcie_wr_valid,
    input  wire                         pcie_wr_ready,
    output wire [ADDR_WIDTH-1:0]        pcie_wr_addr,
    output wire [DATA_WIDTH-1:0]        pcie_wr_data,
    output wire [DATA_WIDTH/8-1:0]      pcie_wr_strb,
    output wire                         pcie_wr_last,
    output wire                         cm_req_valid,
    output wire [CM_INFO_WIDTH-1:0]     cm_req_info,
    output wire [23:0]                  cm_remote_qpn,
    output wire [15:0]                  cm_remote_pkey,
    output wire [7:0]                   cm_remote_sl,
    output wire [47:0]                  cm_local_mac,
    output wire [47:0]                  cm_remote_mac,
    output wire [31:0]                  cm_local_ip,
    output wire [31:0]                  cm_remote_ip,
    output wire [15:0]                  cm_local_port,
    output wire [15:0]                  cm_remote_port,
    input  wire                         cm_ready,
    output wire                         ack_info_vld,
    output wire [63:0]                  ack_info_data,
    output wire                         ack_data_vld,
    output wire                         ack_data_eop,
    output wire [287:0]                 ack_data_data,
    input  wire                         ack_info_afull,
    input  wire                         ack_data_afull,
    // 外部 QP Context BRAM 读端口
    output wire [QPN_WIDTH-1:0]         qpctx_rd_addr,
    input  wire [NET_INFO_WIDTH-1:0]    qpctx_rd_data,
    // MR 注册写端口 (软件控制平面写入 MPT/MTTseg/MTT)
    input  wire                         mr_reg_valid,
    input  wire [1:0]                   mr_reg_table,   // 0=MPT,1=MTTseg,2=MTT
    input  wire [11:0]                  mr_reg_addr,
    input  wire [255:0]                 mr_reg_data,
    output wire                         mr_reg_ready,
            output wire [31:0]                  rdma_top_status,
    // ===== 独立 Atomic 操作完成指示 (替代 rdma_top_status 位提取, 避免硬编码依赖) =====
    output wire                         atomic_op_done,
    // ===== Receive WQE 接口 (SEND inbound) =====
    // Host 预投递接收缓冲区; 每收到一个 SEND 包消耗一条 WQE
    input  wire                         recv_wqe_valid,
    output wire                         recv_wqe_ready,
    input  wire [ADDR_WIDTH-1:0]        recv_wqe_va,    // 本地接收 VA
    input  wire [31:0]                  recv_wqe_lkey,  // 本地 lkey
    input  wire [31:0]                  recv_wqe_len    // 接收缓冲区长度
);

localparam MPT_ADDR_W     = $clog2(MPT_DEPTH);
localparam MTTSEG_DEPTH   = MPT_DEPTH * MAX_MTT_SEGMENTS;
localparam MTTSEG_ADDR_W  = $clog2(MTTSEG_DEPTH);
localparam MTT_ADDR_W     = $clog2(MTT_DEPTH);

wire               parser_rq_info_vld;
wire [191:0]       parser_rq_info_data;
wire               parser_rq_data_vld;
wire               parser_rq_data_eop;
wire [DATA_WIDTH-1:0] parser_rq_data_data;
wire               parser_rq_pkt_has_reth; // RETH 包型标志 (WRITE_FIRST/ONLY)
wire [63:0]        parser_atomic_swap;      // AtomicETH.Swap (从 parser 提取)
wire [63:0]        parser_atomic_compare;   // AtomicETH.Compare (从 parser 提取)
// RQ_INFO 布局 (192b): {opcode[8], dqpn[16], psn[24], va[64], rkey[32], dma_len[32], rsv[16]}
wire [7:0]  rq_opcode  = parser_rq_info_data[191:184];
wire [15:0] rq_dqpn    = parser_rq_info_data[183:168];
wire [23:0] rq_psn     = parser_rq_info_data[167:144];
wire [63:0] rq_va      = parser_rq_info_data[143:80];
wire [31:0] rq_rkey    = parser_rq_info_data[79:48];
wire [31:0] rq_dma_len = parser_rq_info_data[47:16];
// 全部 RC WRITE 变体 (FIRST/MIDDLE/LAST/ONLY)
wire is_write_req = (rq_opcode == 8'h06) || // WRITE_FIRST
                   (rq_opcode == 8'h07) || // WRITE_MIDDLE
                   (rq_opcode == 8'h08) || // WRITE_LAST
                   (rq_opcode == 8'h09) || // WRITE_LAST_IMM
                   (rq_opcode == 8'h0A) || // WRITE_ONLY
                   (rq_opcode == 8'h0B);   // WRITE_ONLY_IMM
// 含 RETH 的包型 (FIRST/ONLY): 需更新 VA/RKey/总DMALen
wire is_write_with_reth = (rq_opcode == 8'h06) || (rq_opcode == 8'h0A) || (rq_opcode == 8'h0B);
// SEND 包型 (无 RETH): 使用 recv_wqe 提供的本地缓冲地址
wire is_send_req = (rq_opcode == 8'h04) || (rq_opcode == 8'h05); // SEND_ONLY / SEND_ONLY_IMM
// Atomic CmpSwap 包型 (0x13): 需传递 swap/compare 值给 responder
wire is_atomic_req = (rq_opcode == 8'h13);

// BRAM (仅 MPT/MTTseg/MTT, QPctx 由顶层提供)
wire [MPT_ADDR_W-1:0]   mpt_raddr;
wire [255:0]            mpt_rdata;
wire [MTTSEG_ADDR_W-1:0] mttseg_raddr;
wire [127:0]            mttseg_rdata;
wire [MTT_ADDR_W-1:0]   mtt_raddr;
wire [63:0]             mtt_rdata;

// MR 注册写: 按 mr_reg_table 选择目标 BRAM 写使能 (单拍写入, 始终 ready)
//   MPT 项(256b):    {valid[1], key[8], pd[16], access[4], base_va[64], len[64], seg_cnt[8], rsv}
//   MTTseg 项(128b): {seg_start_page[32], seg_mtt_off[32], seg_pg_cnt[32], rsv[32]}
//   MTT 项(64b):     物理页基址 (页对齐, 低 PAGE_SHIFT 位被翻译引擎清零)
wire mpt_we    = mr_reg_valid && (mr_reg_table == 2'd0);
wire mttseg_we = mr_reg_valid && (mr_reg_table == 2'd1);
wire mtt_we    = mr_reg_valid && (mr_reg_table == 2'd2);
assign mr_reg_ready = 1'b1;

xpm_memory_sdpram #(
    .ADDR_WIDTH_A       (MPT_ADDR_W),
    .ADDR_WIDTH_B       (MPT_ADDR_W),
    .BYTE_WRITE_WIDTH_A (256),
    .MEMORY_SIZE        (MPT_DEPTH * 256),
    .MEMORY_PRIMITIVE   ("block"),
    .CLOCKING_MODE      ("common_clock"),
    .READ_LATENCY_B     (1),
    .WRITE_DATA_WIDTH_A (256),
    .READ_DATA_WIDTH_B  (256),
    .WRITE_MODE_B       ("no_change")
) u_mpt_bram (
    .clka           (clk),
    .clkb           (clk),
    .ena            (1'b1),
    .enb            (1'b1),
    .wea            (mpt_we),
    .web            (1'b0),
    .addra          (mr_reg_addr[MPT_ADDR_W-1:0]),
    .addrb          (mpt_raddr),
    .dina           (mr_reg_data[255:0]),
    .dinb           (256'd0),
    .doutb          (mpt_rdata),
    .injectdbiterra (1'b0),
    .injectsbiterra (1'b0),
    .regceb         (1'b1),
    .rstb           (~rst_n),
    .sleep          (1'b0)
);

xpm_memory_sdpram #(
    .ADDR_WIDTH_A       (MTTSEG_ADDR_W),
    .ADDR_WIDTH_B       (MTTSEG_ADDR_W),
    .BYTE_WRITE_WIDTH_A (128),
    .MEMORY_SIZE        (MTTSEG_DEPTH * 128),
    .MEMORY_PRIMITIVE   ("block"),
    .CLOCKING_MODE      ("common_clock"),
    .READ_LATENCY_B     (1),
    .WRITE_DATA_WIDTH_A (128),
    .READ_DATA_WIDTH_B  (128),
    .WRITE_MODE_B       ("no_change")
) u_mttseg_bram (
    .clka           (clk),
    .clkb           (clk),
    .ena            (1'b1),
    .enb            (1'b1),
    .wea            (mttseg_we),
    .web            (1'b0),
    .addra          (mr_reg_addr[MTTSEG_ADDR_W-1:0]),
    .addrb          (mttseg_raddr),
    .dina           (mr_reg_data[127:0]),
    .dinb           (128'd0),
    .doutb          (mttseg_rdata),
    .injectdbiterra (1'b0),
    .injectsbiterra (1'b0),
    .regceb         (1'b1),
    .rstb           (~rst_n),
    .sleep          (1'b0)
);

xpm_memory_sdpram #(
    .ADDR_WIDTH_A       (MTT_ADDR_W),
    .ADDR_WIDTH_B       (MTT_ADDR_W),
    .BYTE_WRITE_WIDTH_A (64),
    .MEMORY_SIZE        (MTT_DEPTH * 64),
    .MEMORY_PRIMITIVE   ("block"),
    .CLOCKING_MODE      ("common_clock"),
    .READ_LATENCY_B     (1),
    .WRITE_DATA_WIDTH_A (64),
    .READ_DATA_WIDTH_B  (64),
    .WRITE_MODE_B       ("no_change")
) u_mtt_bram (
    .clka           (clk),
    .clkb           (clk),
    .ena            (1'b1),
    .enb            (1'b1),
    .wea            (mtt_we),
    .web            (1'b0),
    .addra          (mr_reg_addr[MTT_ADDR_W-1:0]),
    .addrb          (mtt_raddr),
    .dina           (mr_reg_data[63:0]),
    .dinb           (64'd0),
    .doutb          (mtt_rdata),
    .injectdbiterra (1'b0),
    .injectsbiterra (1'b0),
    .regceb         (1'b1),
    .rstb           (~rst_n),
    .sleep          (1'b0)
);

// parser
wire p_ack_inf_vld;
wire p_ack_dat_vld;
wire p_ack_dat_eop;
wire p_cm_valid;
wire [63:0]  p_ack_inf_dat;
wire [287:0] p_ack_dat_dat;
wire [CM_INFO_WIDTH-1:0] p_cm_info;

packet_parser #(
    .C_DATA_WIDTH   (DATA_WIDTH),
    .C_QPN_WIDTH    (QPN_WIDTH),
    .C_PSN_WIDTH    (PSN_WIDTH),
    .ACK_INFO_WIDTH (64),
    .ACK_DATA_WIDTH (288),
    .RQ_INFO_WIDTH  (192),
    .RQ_DATA_WIDTH  (DATA_WIDTH),
    .CM_INFO_WIDTH  (CM_INFO_WIDTH)
) u_parser (
    .clk               (clk),
    .rst_n             (rst_n),
    .axis_rx_tdata     (eth_rx_tdata),
    .axis_rx_tvalid    (eth_rx_tvalid),
    .axis_rx_tlast     (eth_rx_tlast),
    .axis_rx_tkeep     (eth_rx_tkeep),
    .axis_rx_tuser_err (eth_rx_tuser_err),
    .axis_rx_tready    (eth_rx_tready),
    .ack_info_vld      (p_ack_inf_vld),
    .ack_info_data     (p_ack_inf_dat),
    .ack_info_afull    (ack_info_afull),
    .ack_data_vld      (p_ack_dat_vld),
    .ack_data_eop      (p_ack_dat_eop),
    .ack_data_data     (p_ack_dat_dat),
    .ack_data_afull    (ack_data_afull),
    .rq_info_vld       (parser_rq_info_vld),
    .rq_info_data      (parser_rq_info_data),
    .rq_info_afull     (1'b0),
    .rq_data_vld       (parser_rq_data_vld),
    .rq_data_eop       (parser_rq_data_eop),
    .rq_data_data      (parser_rq_data_data),
    .rq_data_afull     (pl_afull),
    .rq_pkt_has_reth  (parser_rq_pkt_has_reth),
    .rq_atomic_swap   (parser_atomic_swap),
    .rq_atomic_compare(parser_atomic_compare),
    .cm_valid          (p_cm_valid),
    .cm_info           (p_cm_info),
    .cm_remote_qpn     (cm_remote_qpn),
    .cm_remote_pkey    (cm_remote_pkey),
    .cm_remote_sl      (cm_remote_sl),
    .cm_local_mac      (cm_local_mac),
    .cm_remote_mac     (cm_remote_mac),
    .cm_local_ip       (cm_local_ip),
    .cm_remote_ip      (cm_remote_ip),
    .cm_local_port     (cm_local_port),
    .cm_remote_port    (cm_remote_port),
    .cm_ready          (cm_ready),
    .parser_status     ()
);

assign cm_req_valid   = p_cm_valid;
assign cm_req_info    = p_cm_info;
assign ack_info_vld   = p_ack_inf_vld;
assign ack_info_data  = p_ack_inf_dat;
assign ack_data_vld   = p_ack_dat_vld;
assign ack_data_eop   = p_ack_dat_eop;
assign ack_data_data  = p_ack_dat_dat;

reg                 resp_vld_r;
reg [63:0]          resp_va_r;
reg [31:0]          resp_rk_r;
reg [31:0]          resp_dl_r;
reg [QPN_WIDTH-1:0] resp_qp_r;
reg [PSN_WIDTH-1:0] resp_ps_r;
reg [7:0]           resp_op_r;   // RC opcode，传给 responder_wrapper 判断包型

// ---- recv_wqe 缓冲寄存器 (SEND 包需预投递 WQE, 可能非同一拍有效) ----
reg [ADDR_WIDTH-1:0] recv_wqe_va_r;
reg [31:0]           recv_wqe_lkey_r;
reg [31:0]           recv_wqe_len_r;
reg                   recv_wqe_valid_r;    // 缓冲中有有效 WQE

wire resp_rdy;
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        resp_vld_r <= 0;
        resp_va_r  <= 0;
        resp_rk_r  <= 0;
        resp_dl_r  <= 0;
        resp_qp_r  <= 0;
        resp_ps_r  <= 0;
        resp_op_r  <= 0;
        recv_wqe_va_r    <= 0;
        recv_wqe_lkey_r  <= 0;
        recv_wqe_len_r   <= 0;
        recv_wqe_valid_r <= 0;
    end else begin
        // ---- recv_wqe 缓冲: Host 预投递的 WQE 在 valid&ready 时锁存 ----
        // 若当前周期 WQE 被消耗(recv_wqe_ready), 清缓冲标志
        // 否则若 Host 投递新 WQE 且缓冲为空, 锁存
        if (recv_wqe_ready) begin
            recv_wqe_valid_r <= 1'b0;  // WQE 被 SEND 包消耗
        end else if (recv_wqe_valid && !recv_wqe_valid_r) begin
            recv_wqe_va_r    <= recv_wqe_va;
            recv_wqe_lkey_r  <= recv_wqe_lkey;
            recv_wqe_len_r   <= recv_wqe_len;
            recv_wqe_valid_r <= 1'b1;
        end
        
        // ---- 输入锁存: 当 parser 输出 RQ info 时, 按包型选择来源 ----
        if (parser_rq_info_vld && is_write_req) begin
            // WRITE FIRST/ONLY/MIDDLE/LAST: VA/RKey/DMALen 来自 RETH
            resp_vld_r <= 1;
            resp_op_r  <= rq_opcode;
            resp_qp_r  <= rq_dqpn;
            resp_ps_r  <= rq_psn;
            if (is_write_with_reth) begin
                resp_va_r <= rq_va;
                resp_rk_r <= rq_rkey;
                resp_dl_r <= rq_dma_len;
            end
            // MIDDLE/LAST: 保留 FIRST 写入的 va/rk/dl
                end else if (parser_rq_info_vld && is_send_req && (recv_wqe_valid || recv_wqe_valid_r)) begin
            // SEND_ONLY / SEND_ONLY_IMM: 使用 host 预投递的 WQE 缓冲区
            resp_vld_r <= 1;
            resp_op_r  <= rq_opcode;
            resp_qp_r  <= rq_dqpn;
            resp_ps_r  <= rq_psn;
            resp_va_r  <= recv_wqe_va_r;      // 使用缓冲的 WQE
            resp_rk_r  <= recv_wqe_lkey_r;
            resp_dl_r  <= (rq_dma_len <= recv_wqe_len_r) ? rq_dma_len : recv_wqe_len_r;
        end else if (parser_rq_info_vld && is_atomic_req) begin
            // ATOMIC CmpSwap (0x13): 使用 RETH 中的 VA/RKey, DMA 长度固定 8 字节
            resp_vld_r <= 1;
            resp_op_r  <= rq_opcode;
            resp_qp_r  <= rq_dqpn;
            resp_ps_r  <= rq_psn;
            resp_va_r  <= rq_va;
            resp_rk_r  <= rq_rkey;
            resp_dl_r  <= 32'd8;  // Atomic 操作总是 8 字节
        end else if (resp_vld_r && resp_rdy) begin
            resp_vld_r <= 0;
        end
    end
end

// =====================================================================
// Payload 跨拍缓冲 FIFO (P0-3)
// parser 已在 beat0 完成剥头, 此处只缓冲 payload 拍, 解耦 parser 到达时序
// 与 responder DMA(MPT/MTT 查表占多拍)的消费时序, 并经 rq_data_afull 反压 parser
// =====================================================================
// REFACTOR: 手写 Payload FIFO 替换为 xpm_fifo_sync
//   DATA_WIDTH = DATA_WIDTH+1 ([DATA_WIDTH]=eop, [DATA_WIDTH-1:0]=data)
//   FWFT 组合读, 64 深度, prog_full 阈值 62 保持 2 拍余量
//   SH_FLUSH 期间额外延伸 pl_afull, 防止 parser 在刷出 RETH 余量时把新数据拒入 FIFO
localparam PL_DEPTH = 64;
wire pl_fifo_full;
wire pl_fifo_prog_full;
wire pl_fifo_empty;
wire pl_fifo_rd_en;
wire [DATA_WIDTH:0] pl_fifo_dout;

assign pl_full  = pl_fifo_full;
// REFACTOR: SH_FLUSH 期间延伸 afull，与原有语义保持一致
assign pl_afull = pl_fifo_prog_full || (sh_state == SH_FLUSH);

xpm_fifo_sync #(
    .FIFO_DEPTH       (PL_DEPTH),
    .DATA_WIDTH       (DATA_WIDTH + 1),
    .READ_MODE        ("fwft"),
    .PROG_FULL_THRESH (PL_DEPTH - 2),
    .DOUT_RESET_VALUE ("0"),
    .CDC_SYNC_STAGES  (2)
) u_pl_fifo (
    .clk        (clk),
    .rst        (~rst_n),
    .din        (pl_wr_dat),
    .wr_en      (pl_wr_en),
    .rd_en      (pl_fifo_rd_en),
    .dout       (pl_fifo_dout),
    .full       (pl_fifo_full),
    .empty      (pl_fifo_empty),
    .prog_full  (pl_fifo_prog_full),
    .prog_empty ()
);

// =========================================================================
// Payload Barrel-Shift (3 字节 / 24 bit)
// WRITE_FIRST/ONLY 包 beat1 小端 24 bit = DMALen 残余字节(非 payload).
// 通过 2-beat 滑窗将 payload 对齐, 使 DMA 引擎从 PA(VA)+0 开始正确写入.
// WRITE_MIDDLE/LAST 包不含 RETH, 直通不展.
// =========================================================================
localparam RETH_TAIL = 24;   // 3 字节 RETH 在 beat1 占用的 bit 数

reg [DATA_WIDTH-1:0] sh_buf;  // 前一拍暂存
// 0=空闲, 1=活跃组装中, 2=刚度刷出余量
reg [1:0]            sh_state;
localparam SH_IDLE   = 2'd0;
localparam SH_ACTIVE = 2'd1;
localparam SH_FLUSH  = 2'd2;

// 写入条件
wire sh_passthru = parser_rq_data_vld && !parser_rq_pkt_has_reth
                 && (sh_state == SH_IDLE) && !pl_full;
wire sh_load     = parser_rq_data_vld &&  parser_rq_pkt_has_reth
                 && (sh_state == SH_IDLE);           // 仅缓存 beat1, 不写 FIFO
wire sh_assemble = parser_rq_data_vld && (sh_state == SH_ACTIVE) && !pl_full;
wire sh_flush_ok = (sh_state == SH_FLUSH) && !pl_full;

wire pl_wr_en  = sh_passthru || sh_assemble || sh_flush_ok;

// 组装输出: {cur_beat[23:0], sh_buf[511:24]} = 64 字节对齐 payload
wire [DATA_WIDTH-1:0] sh_assembled =
    {parser_rq_data_data[RETH_TAIL-1:0], sh_buf[DATA_WIDTH-1:RETH_TAIL]};
// 刷出输出: sh_buf 剩余高位、低 24 bit 补零
wire [DATA_WIDTH-1:0] sh_flush_dat =
    {{RETH_TAIL{1'b0}}, sh_buf[DATA_WIDTH-1:RETH_TAIL]};

// eop 语义: 所有网络拍的 eop 延后到 sh_flush 拍发出(对齐后的真正最后一拍)
// 非 RETH 直通包: 保留原始 eop
wire [DATA_WIDTH:0] pl_wr_dat =
    sh_passthru ? {parser_rq_data_eop, parser_rq_data_data}  :
    sh_assemble ? {1'b0,               sh_assembled}          :
    sh_flush_ok ? {1'b1,               sh_flush_dat}          :
                  {(DATA_WIDTH+1){1'b0}};

// REFACTOR: 手写 pl_mem 写逻辑和 pl_wr_ptr 已移除，由 xpm_fifo_sync 管理写入
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        sh_state  <= SH_IDLE;
        sh_buf    <= 0;
    end else begin
        case (sh_state)
            SH_IDLE: begin
                if (sh_load) begin
                    sh_buf   <= parser_rq_data_data;
                    // 如果 beat1 就是 EOP (单拍 payload < 61B), 直接转刺出
                    sh_state <= parser_rq_data_eop ? SH_FLUSH : SH_ACTIVE;
                end
            end
            SH_ACTIVE: begin
                if (sh_assemble) begin
                    sh_buf <= parser_rq_data_data; // 泼动滑窗
                    if (parser_rq_data_eop)
                        sh_state <= SH_FLUSH;  // 最后一拍网络数据已组装(eop=0), 下一拍刷出
                end
            end
            SH_FLUSH: begin
                if (sh_flush_ok)
                    sh_state <= SH_IDLE;
            end
            default: sh_state <= SH_IDLE;
        endcase
    end
end

// REFACTOR: 手写读指针 pl_rd_ptr 和 pl_mem 组合读已移除，由 xpm_fifo_sync FWFT 模式提供
wire net_pl_rdy;
// FWFT 模式: 读使能 = 下游就绪 && FIFO 非空
assign pl_fifo_rd_en = net_pl_rdy && !pl_fifo_empty;

// dout 布局: [DATA_WIDTH]=eop, [DATA_WIDTH-1:0]=payload data
wire [DATA_WIDTH-1:0] net_pl     = pl_fifo_dout[DATA_WIDTH-1:0];
wire                  net_pl_eop = pl_fifo_dout[DATA_WIDTH];
wire                  net_pl_vld = !pl_fifo_empty;

// QP Context 读地址由 responder_wrapper.ext_qpctx_raddr(=dqpn_latched) 单一驱动,
// 消除与 resp_qp_r 的多驱动冲突.
// 时序: FSM_IDLE 拍 dqpn_latched 更新 → BRAM 寻址; FSM_MPT 拍 qpctx_rd_data 有效.
wire [7:0] w_qpctx_raddr;
assign qpctx_rd_addr = {{QPN_WIDTH-8{1'b0}}, w_qpctx_raddr};

wire                 r_ack_vld;
wire [QPN_WIDTH-1:0] r_ack_qp;
wire [PSN_WIDTH-1:0] r_ack_ps;
wire [127:0]         r_ack_wqe;
wire                 r_ack_rdy;

responder_wrapper #(
    .MPT_DEPTH        (MPT_DEPTH),
    .MTT_DEPTH        (MTT_DEPTH),
    .MAX_MTT_SEGMENTS (MAX_MTT_SEGMENTS),
    .PAGE_SHIFT       (PAGE_SHIFT),
    .DMA_DATA_WIDTH   (DATA_WIDTH),
    .DMA_ADDR_WIDTH   (ADDR_WIDTH),
    .QPN_WIDTH        (QPN_WIDTH),
    .PSN_WIDTH        (PSN_WIDTH)
) u_resp_wrapper (
    .clk              (clk),
    .rst_n            (rst_n),
    .recv_req_valid   (resp_vld_r),
    .recv_req_ready   (resp_rdy),
    .recv_va          (resp_va_r),
    .recv_rkey        (resp_rk_r),
    .recv_dma_len     (resp_dl_r),
    .recv_dqpn        (resp_qp_r),
    .recv_psn         (resp_ps_r),
    .recv_opcode      (resp_op_r),
        .recv_atomic_swap    (parser_atomic_swap),
    .recv_atomic_compare (parser_atomic_compare),
    .net_rx_data      (net_pl),
    .net_rx_valid     (net_pl_vld),
    .net_rx_eop       (net_pl_eop),
    .net_rx_ready     (net_pl_rdy),
    .pcie_wr_valid    (pcie_wr_valid),
    .pcie_wr_ready    (pcie_wr_ready),
    .pcie_wr_addr     (pcie_wr_addr),
    .pcie_wr_data     (pcie_wr_data),
    .pcie_wr_strb     (pcie_wr_strb),
    .pcie_wr_last     (pcie_wr_last),
    .ack_req_valid    (r_ack_vld),
    .ack_qpn          (r_ack_qp),
    .ack_psn          (r_ack_ps),
    .ack_wqe_info     (r_ack_wqe),
    .ack_req_ready    (r_ack_rdy),
    .ext_mpt_rdata    (mpt_rdata),
    .ext_mpt_raddr    (mpt_raddr),
    .ext_mttseg_rdata (mttseg_rdata),
    .ext_mttseg_raddr (mttseg_raddr),
    .ext_mtt_rdata    (mtt_rdata),
    .ext_mtt_raddr    (mtt_raddr),
    .ext_qpctx_rdata  ({qpctx_rd_data[31:16], 16'd0}),   // [31:16]=pd_id(CM 写入 [31:16]), 高 16 位送 MPT 做 PD 校验
    .ext_qpctx_raddr  (w_qpctx_raddr),
        .atomic_op_done    (atomic_op_done_w)
    );

    wire atomic_op_done_w;

    assign ack_tx_req_valid = r_ack_vld;
assign ack_tx_qpn       = r_ack_qp;
assign ack_tx_psn       = r_ack_ps;
assign ack_tx_wqe_info  = r_ack_wqe;
assign r_ack_rdy        = ack_tx_req_ready;

// SEND inbound: 在 parser_rq_info_vld && is_send_req 的同一拍消耗 WQE (脉冲)
// 若 recv_wqe_valid_r 有预投递 WQE 则无需 host 同一拍 valid
assign recv_wqe_ready = parser_rq_info_vld && is_send_req && (recv_wqe_valid || recv_wqe_valid_r);

// rdma_top_status 位定义: 手动拼接固定位宽
// atomic_op_done_w 固定在 [23], 后续新增位域只扩展 [31:24] 8-bit 分组,
// 不会导致 atomic_op_done_w 索引漂移
assign rdma_top_status = {
    parser_rq_info_vld, is_atomic_req, is_send_req, recv_wqe_valid,
    resp_vld_r,         resp_rdy,      r_ack_vld,   ack_tx_req_ready,   // [31:24] 8-bit status flags
    atomic_op_done_w,                                                    // [23]    Atomic op done (fixed)
    23'd0                                                                // [22:0]  reserved
};

assign atomic_op_done = atomic_op_done_w;

endmodule