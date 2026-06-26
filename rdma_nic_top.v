// =============================================================================
// rdma_nic_top.v (修正版: 共享 QP Context BRAM + cm_connected 门控)
// =============================================================================

module rdma_nic_top #(
    parameter DATA_WIDTH        = 512,
    parameter QPN_WIDTH         = 16,
    parameter PSN_WIDTH         = 24,
    parameter ADDR_WIDTH        = 64,
    parameter MPT_DEPTH         = 256,
    parameter MTT_DEPTH         = 4096,
    parameter MAX_MTT_SEGMENTS  = 8,
    parameter PAGE_SHIFT        = 12,
    parameter CM_INFO_WIDTH     = 128,
    parameter NET_INFO_WIDTH    = 192,
    parameter QPCTX_DEPTH       = 256,
    // MR 预加载参数 (仿真 bring-up 用; 换 host CSR 时删除此块)
        parameter [63:0] MR_INIT_DMA_BASE  = 64'h0000_0000_1000_0000, // 目标 DMA 物理基址 (页对齐)
    parameter [63:0] MR_INIT_VA_BASE   = 64'h0000_0000_2000_0000, // MR 虚拟地址基址
    parameter [63:0] MR_INIT_LEN       = 64'h0000_0000_0010_0000, // MR 长度 (须 = PAGE_CNT * 4096)
    parameter [31:0] MR_INIT_RKEY      = 32'h0100_00AB,           // [31:24]=MPT 行号=1, [7:0]=key tag
    parameter [15:0] MR_INIT_PD        = 16'h0100,                // rdma_cm: local_qpn={16'h100,qpn}, pd_id={8'h01,qpn[7:0]}; 首条 qpn=0 → 0x0100
        parameter [11:0] MR_INIT_PAGE_CNT  = 12'd256                  // MR_INIT_LEN / PAGE_SIZE
) (
    input  wire                         clk,
    input  wire                         rst_n,

    // ===== 网络 RX =====
    input  wire [DATA_WIDTH-1:0]        eth_rx_tdata,
    input  wire                         eth_rx_tvalid,
    input  wire                         eth_rx_tlast,
    input  wire [DATA_WIDTH/8-1:0]      eth_rx_tkeep,
    input  wire                         eth_rx_tuser_err,
    output wire                         eth_rx_tready,

    // ===== 网络 TX =====
    output wire [DATA_WIDTH-1:0]        eth_tx_tdata,
    output wire                         eth_tx_tvalid,
    output wire                         eth_tx_tlast,
    output wire [DATA_WIDTH/8-1:0]      eth_tx_tkeep,
    input  wire                         eth_tx_tready,

    // ===== Host WQE 输入 =====
    input  wire [QPN_WIDTH-1:0]         host_wqe_qpn,
    input  wire [PSN_WIDTH-1:0]         host_wqe_psn,
    input  wire [127:0]                 host_wqe_value,
    input  wire [15:0]                  host_wqe_id,
    input  wire                         host_wqe_valid,
    output wire                         host_wqe_ready,

    // ===== Host CQE 输出 =====
    output wire [QPN_WIDTH-1:0]         host_cq_qpn,
    output wire [15:0]                  host_cq_wqe_id,
    output wire [1:0]                   host_cq_status,
    output wire                         host_cq_valid,
    input  wire                         host_cq_ready,

    // ===== PCIe DMA 写 =====
    output wire                         pcie_wr_valid,
    input  wire                         pcie_wr_ready,
    output wire [ADDR_WIDTH-1:0]        pcie_wr_addr,
    output wire [DATA_WIDTH-1:0]        pcie_wr_data,
    output wire [DATA_WIDTH/8-1:0]      pcie_wr_strb,
    output wire                         pcie_wr_last,

    // ===== Payload BRAM 写接口 (pre-load data for packet_builder TX) =====
    input  wire [15:0]                  payload_wr_addr,
    input  wire [511:0]                 payload_wr_data,
    input  wire                         payload_wr_en,

    // ===== MR 初始化状态 (预加载完成后拉高) =====
    output wire                         mr_init_done,

        // ===== Receive WQE 接口 (SEND inbound, 透传至 rdma_top) =====
    input  wire                         recv_wqe_valid,
    output wire                         recv_wqe_ready,
    input  wire [ADDR_WIDTH-1:0]        recv_wqe_va,
    input  wire [31:0]                  recv_wqe_lkey,
    input  wire [31:0]                  recv_wqe_len,

    // ===== 超时检测配置接口 =====
    input  wire [31:0]                  cfg_timeout_thresh,   // 超时阈值 (时钟周期数)

    // ===== QPN 超时检测: vld_qpn_fifo 写 (connect模块写入活跃 QPN) =====
    input  wire [7:0]                   timeout_vld_qpn_din,
    input  wire                         timeout_vld_qpn_wr_en,
    output wire                         timeout_vld_qpn_full,

    // ===== QPN 超时检测: PSN 跟踪信息更新 (pkt_send/pkt_create 写入) =====
    input  wire [7:0]                   timeout_ram_addr,
    input  wire [23:0]                  timeout_ram_s_una,
    input  wire [23:0]                  timeout_ram_s_nxt,
    input  wire [31:0]                  timeout_ram_timestamp,
    input  wire                         timeout_ram_we,

    // ===== 超时监控状态 =====
    output wire [7:0]                   timeout_monitor_count,

            // ===== CQ 中断接口 (MSI-X) =====
    // cq_interrupt_en: 软件可写, 置 1 使能中断
    // cq_interrupt_ack: 主机写 1 清除中断 pending 状态 (单周期脉冲)
    // msix_irq_pulse:   当 host_cq_valid 有效且中断使能时产生单周期脉冲
    input  wire                         cq_interrupt_en,
    input  wire                         cq_interrupt_ack,
    output wire                         msix_irq_pulse,

        // ===== 状态 =====
        output wire [31:0]                  nic_status,
    // ===== 调试统计输出 (完整 32 位计数器, 供外部调试/分析使用) =====
        output wire [95:0]                  debug_status
);

// ============================================================================
// CDC 同步信号声明 (eth_rx / pcie_wr / host_wqe / host_cq 跨时钟域)
// 注意: 当前设计所有接口均使用同一 clk 时钟域, src_clk == dest_clk == clk.
// 在统一时钟域下, CDC 同步器不仅冗余, 还会引入额外延迟.
// 此处直接使用 wire assign 穿透, 不再实例化 xpm_cdc_sync / xpm_cdc_array_sync.
// 若将来切换到独立 pcie_clk / eth_clk, 需要还原 CDC 同步器并将 src_clk 绑定到真实源时钟.
// ============================================================================

// eth_rx (直通, 同 clk 域)
wire                         eth_rx_tvalid_s;
wire                         eth_rx_tlast_s;
wire                         eth_rx_tuser_err_s;
wire [DATA_WIDTH-1:0]        eth_rx_tdata_s;
wire [DATA_WIDTH/8-1:0]      eth_rx_tkeep_s;

assign eth_rx_tvalid_s    = eth_rx_tvalid;
assign eth_rx_tlast_s     = eth_rx_tlast;
assign eth_rx_tuser_err_s = eth_rx_tuser_err;
assign eth_rx_tdata_s     = eth_rx_tdata;
assign eth_rx_tkeep_s     = eth_rx_tkeep;

// pcie_wr ready (直通, 同 clk 域)
wire                         pcie_wr_ready_s;
assign pcie_wr_ready_s = pcie_wr_ready;

// host_wqe (直通, 同 clk 域)
wire                         host_wqe_valid_s;
wire [QPN_WIDTH-1:0]         host_wqe_qpn_s;
wire [PSN_WIDTH-1:0]         host_wqe_psn_s;
wire [127:0]                 host_wqe_value_s;
wire [15:0]                  host_wqe_id_s;

assign host_wqe_valid_s = host_wqe_valid;
assign host_wqe_qpn_s   = host_wqe_qpn;
assign host_wqe_psn_s   = host_wqe_psn;
assign host_wqe_value_s = host_wqe_value;
assign host_wqe_id_s    = host_wqe_id;

// host_cq ready (直通, 同 clk 域)
wire                         host_cq_ready_s;
assign host_cq_ready_s = host_cq_ready;

// ============================================================================
// 共享 QP Context BRAM (简单双口: Port A = CM 写, Port B = 读)
// 结构: {dmac[47:0], smac[47:0], dip[31:0], sip[31:0], dport[15:0], sport[15:0]} = 192 bits
// ============================================================================

wire [7:0]              qpctx_wr_addr;
wire [NET_INFO_WIDTH-1:0] qpctx_wr_data;
wire                    qpctx_wr_en;

wire [7:0]              qpctx_rd_addr;
wire [NET_INFO_WIDTH-1:0] qpctx_rd_data;
wire                    qpctx_rd_valid;  // 读延迟 1 拍, 始终有效

xpm_memory_sdpram #(
    .ADDR_WIDTH_A       (8),
    .ADDR_WIDTH_B       (8),
    .BYTE_WRITE_WIDTH_A (NET_INFO_WIDTH),
    .MEMORY_SIZE        (QPCTX_DEPTH * NET_INFO_WIDTH),
    .MEMORY_PRIMITIVE   ("block"),
    .CLOCKING_MODE      ("common_clock"),
    .READ_LATENCY_B     (1),
    .WRITE_DATA_WIDTH_A (NET_INFO_WIDTH),
    .READ_DATA_WIDTH_B  (NET_INFO_WIDTH),
    .WRITE_MODE_B       ("no_change")
) u_qpctx_bram (
    .clka           (clk),
    .clkb           (clk),
    .ena            (1'b1),
    .enb            (1'b1),
    .wea            (qpctx_wr_en),
    .web            (1'b0),
    .addra          (qpctx_wr_addr),
    .addrb          (qpctx_rd_addr),
    .dina           (qpctx_wr_data),
    .dinb           (192'd0),
    .doutb          (qpctx_rd_data),
    .injectdbiterra (1'b0),
    .injectsbiterra (1'b0),
    .regceb         (1'b1),
    .rstb           (~rst_n),
    .sleep          (1'b0)
);

// ----------------------------------------------------------------------------
// QP Context 镜像 BRAM (Port A = CM 写[与主 BRAM 同步], Port B = packet_builder 读)
// 目的: 给 requester TX 路径(host WQE) 提供独立读口, 不与 responder 读口(主 BRAM)争用.
// 读延迟 1 拍, 由 packet_builder 的 STATE_WAIT_NET_INFO 状态吸收.
// ----------------------------------------------------------------------------
wire [QPN_WIDTH-1:0]      pb_net_info_qpn;
wire [NET_INFO_WIDTH-1:0] pb_net_info_data;

xpm_memory_sdpram #(
    .ADDR_WIDTH_A       (8),
    .ADDR_WIDTH_B       (8),
    .BYTE_WRITE_WIDTH_A (NET_INFO_WIDTH),
    .MEMORY_SIZE        (QPCTX_DEPTH * NET_INFO_WIDTH),
    .MEMORY_PRIMITIVE   ("block"),
    .CLOCKING_MODE      ("common_clock"),
    .READ_LATENCY_B     (1),
    .WRITE_DATA_WIDTH_A (NET_INFO_WIDTH),
    .READ_DATA_WIDTH_B  (NET_INFO_WIDTH),
    .WRITE_MODE_B       ("no_change")
) u_qpctx_bram_mirror (
    .clka           (clk),
    .clkb           (clk),
    .ena            (1'b1),
    .enb            (1'b1),
    .wea            (qpctx_wr_en),
    .web            (1'b0),
    .addra          (qpctx_wr_addr),
    .addrb          (pb_net_info_qpn[7:0]),
    .dina           (qpctx_wr_data),
    .dinb           (192'd0),
    .doutb          (pb_net_info_data),
    .injectdbiterra (1'b0),
    .injectsbiterra (1'b0),
    .regceb         (1'b1),
    .rstb           (~rst_n),
    .sleep          (1'b0)
);

// ============================================================================
// Payload BRAM (简单双口: Port A = 外部写入, Port B = packet_builder 读取)
// 深度 65536, 宽度 512-bit
// ============================================================================

// packet_builder 内存读取端口
wire         pb_mm_rd_en;
wire [63:0]  pb_mm_rd_addr;
wire [511:0] pb_mm_rd_data;

// BRAM 读延迟 1 拍, 用移位寄存器产生 mm_rd_valid
reg          pb_mm_rd_valid_r;
always @(posedge clk or negedge rst_n) begin
    if (!rst_n)
        pb_mm_rd_valid_r <= 1'b0;
    else
        pb_mm_rd_valid_r <= pb_mm_rd_en;
end

xpm_memory_sdpram #(
    .ADDR_WIDTH_A       (16),
    .ADDR_WIDTH_B       (16),
    .BYTE_WRITE_WIDTH_A (512),
    .MEMORY_SIZE        (65536 * 512 / 8),
    .MEMORY_PRIMITIVE   ("block"),
    .CLOCKING_MODE      ("common_clock"),
    .READ_LATENCY_B     (1),
    .WRITE_DATA_WIDTH_A (512),
    .READ_DATA_WIDTH_B  (512),
    .WRITE_MODE_B       ("no_change")
) u_pb_payload_bram (
    .clka           (clk),
    .clkb           (clk),
    .ena            (1'b1),
    .enb            (pb_mm_rd_en),        // 仅在 builder 请求时使能读
    .wea            (payload_wr_en),
    .web            (1'b0),
    .addra          (payload_wr_addr),
    .addrb          (pb_mm_rd_addr[15:0]), // 取 mm_rd_addr 低 16 位
    .dina           (payload_wr_data),
    .dinb           (512'd0),
    .doutb          (pb_mm_rd_data),
    .injectdbiterra (1'b0),
    .injectsbiterra (1'b0),
    .regceb         (1'b1),
    .rstb           (~rst_n),
    .sleep          (1'b0)
);

// ============================================================================
// rdma_cm (移除内部 BRAM, 使用共享 QP Context + 状态输出全接)
// ============================================================================

wire [1:0]  cm_qp_state;
wire [23:0] cm_local_qpn;
wire        cm_connected;
wire        cm_error;
wire [3:0]  cm_error_code;

wire        rtop_cm_valid;
wire [CM_INFO_WIDTH-1:0] rtop_cm_info;
wire [23:0] rtop_cm_remote_qpn;
wire [15:0] rtop_cm_remote_pkey;
wire [7:0]  rtop_cm_remote_sl;
wire [47:0] rtop_cm_local_mac;
wire [47:0] rtop_cm_remote_mac;
wire [31:0] rtop_cm_local_ip;
wire [31:0] rtop_cm_remote_ip;
wire [15:0] rtop_cm_local_port;
wire [15:0] rtop_cm_remote_port;

rdma_cm #(
    .QPN_WIDTH      (8),
    .NET_INFO_WIDTH (NET_INFO_WIDTH),
    .FIFO_DEPTH     (256),
    .CM_INFO_WIDTH  (CM_INFO_WIDTH)
) u_rdma_cm (
    .clk            (clk),
    .rst_n          (rst_n),
    .cfg_cm_timeout (cfg_timeout_thresh),   // 可配置 CM 超时阈值, 复用顶层 cfg_timeout_thresh
    .cm_valid       (rtop_cm_valid),
    .cm_info        (rtop_cm_info),
    .cm_remote_qpn  (rtop_cm_remote_qpn),
    .cm_remote_pkey (rtop_cm_remote_pkey),
    .cm_remote_sl   (rtop_cm_remote_sl),
    .cm_local_mac   (rtop_cm_local_mac),
    .cm_remote_mac  (rtop_cm_remote_mac),
    .cm_local_ip    (rtop_cm_local_ip),
    .cm_remote_ip   (rtop_cm_remote_ip),
    .cm_local_port  (rtop_cm_local_port),
    .cm_remote_port (rtop_cm_remote_port),
    .cm_ready       (),
    .qp_state       (cm_qp_state),
    .local_qpn      (cm_local_qpn),
    .cm_connected   (cm_connected),
    .cm_error       (cm_error),
    .error_code     (cm_error_code),
    .qpctx_wr_addr  (qpctx_wr_addr),
    .qpctx_wr_data  (qpctx_wr_data),
    .qpctx_wr_en    (qpctx_wr_en)
);

// ============================================================================
// MR 预加载初始化序列
// 复位释放后自动运行: 写 MTT[全部页] → 写 MTTseg[0] → 写 MPT[rkey_idx] → DONE
// mr_init_done 拉高前若收到包会 NAK (rkey 未注册), 为正常现象.
// 替换为 host CSR 时: 删除此块, 将 init_mr_* 改接外部寄存器接口输出即可.
// ============================================================================

localparam PAGE_SIZE    = (1 << PAGE_SHIFT);
localparam [7:0] INIT_RKEY_IDX = MR_INIT_RKEY[31:24];

localparam INIT_ST_MTT  = 2'd0;
localparam INIT_ST_SEG  = 2'd1;
localparam INIT_ST_MPT  = 2'd2;
localparam INIT_ST_DONE = 2'd3;

reg [1:0]    init_state;
reg [11:0]   init_cnt;
reg [63:0]   init_dma_pa;
reg          init_done_r;
reg          init_mr_valid_r;
reg [1:0]    init_mr_table_r;
reg [11:0]   init_mr_addr_r;
reg [255:0]  init_mr_data_r;

wire         init_mr_valid = init_mr_valid_r;
wire [1:0]   init_mr_table = init_mr_table_r;
wire [11:0]  init_mr_addr  = init_mr_addr_r;
wire [255:0] init_mr_data  = init_mr_data_r;
wire         init_mr_ready;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        init_state      <= INIT_ST_MTT;
        init_cnt        <= 12'd0;
        init_dma_pa     <= MR_INIT_DMA_BASE;
        init_done_r     <= 1'b0;
        init_mr_valid_r <= 1'b0;
        init_mr_table_r <= 2'd0;
        init_mr_addr_r  <= 12'd0;
        init_mr_data_r  <= 256'd0;
    end else begin
        init_mr_valid_r <= 1'b0;
        case (init_state)
            INIT_ST_MTT: begin
                init_mr_valid_r <= 1'b1;
                init_mr_table_r <= 2'd2;
                init_mr_addr_r  <= init_cnt;
                init_mr_data_r  <= {192'd0, init_dma_pa};
                if (init_cnt == (MR_INIT_PAGE_CNT - 1)) begin
                    init_state  <= INIT_ST_SEG;
                    init_cnt    <= 12'd0;
                end else begin
                    init_cnt    <= init_cnt + 1'b1;
                    init_dma_pa <= init_dma_pa + PAGE_SIZE;
                end
            end
            INIT_ST_SEG: begin
                // MTTseg[0]: seg_rd_data[127:96]=start, [95:64]=mtt_off, [63:32]=pg_cnt, [31:0]=rsv
                init_mr_valid_r <= 1'b1;
                init_mr_table_r <= 2'd1;
                init_mr_addr_r  <= 12'd0;
                init_mr_data_r  <= {128'd0,
                                    32'd0,
                                    32'd0,
                                    {20'd0, MR_INIT_PAGE_CNT},
                                    32'd0};
                init_state      <= INIT_ST_MPT;
            end
            INIT_ST_MPT: begin
                // MPT[255]=valid,[254:247]=key,[246:231]=pd,[230:227]=access,
                //     [226:163]=base_va,[162:99]=len,[98:91]=seg_cnt=1,[90:0]=0
                init_mr_valid_r <= 1'b1;
                init_mr_table_r <= 2'd0;
                init_mr_addr_r  <= {4'd0, INIT_RKEY_IDX};
                init_mr_data_r  <= {1'b1,
                                    MR_INIT_RKEY[7:0],
                                    MR_INIT_PD,
                                    4'b0001,
                                    MR_INIT_VA_BASE,
                                    MR_INIT_LEN,
                                    8'd1,
                                    91'd0};
                init_state      <= INIT_ST_DONE;
            end
            INIT_ST_DONE: begin
                init_done_r <= 1'b1;
            end
        endcase
    end
end

assign mr_init_done = init_done_r;

// ============================================================================
// rdma_top (移除内部 u_qpctx_bram, 使用共享 QP Context 读端口)
// ============================================================================

wire                    rtop_ack_tx_valid;
wire                    rtop_ack_tx_ready;
wire [QPN_WIDTH-1:0]    rtop_ack_tx_qpn;
wire [PSN_WIDTH-1:0]    rtop_ack_tx_psn;
wire [127:0]            rtop_ack_tx_wqe;

wire                    rtop_ack_info_vld;
wire [63:0]             rtop_ack_info_data;
wire                    rtop_ack_data_vld;
wire                    rtop_ack_data_eop;
wire [287:0]            rtop_ack_data_data;

wire [7:0]              rtop_qpctx_rd_addr;

rdma_top #(
    .DATA_WIDTH       (DATA_WIDTH),
    .QPN_WIDTH        (QPN_WIDTH),
    .PSN_WIDTH        (PSN_WIDTH),
    .ADDR_WIDTH       (ADDR_WIDTH),
    .MPT_DEPTH        (MPT_DEPTH),
    .MTT_DEPTH        (MTT_DEPTH),
    .MAX_MTT_SEGMENTS (MAX_MTT_SEGMENTS),
    .PAGE_SHIFT       (PAGE_SHIFT),
    .CM_INFO_WIDTH    (CM_INFO_WIDTH),
    .NET_INFO_WIDTH   (NET_INFO_WIDTH)
) u_rdma_top (
    .clk              (clk),
    .rst_n            (rst_n),
    .eth_rx_tdata     (eth_rx_tdata_s),
    .eth_rx_tvalid    (eth_rx_tvalid_s),
    .eth_rx_tlast     (eth_rx_tlast_s),
    .eth_rx_tkeep     (eth_rx_tkeep_s),
    .eth_rx_tuser_err (eth_rx_tuser_err_s),
    .eth_rx_tready    (eth_rx_tready),
    .ack_tx_req_valid (rtop_ack_tx_valid),
    .ack_tx_req_ready (rtop_ack_tx_ready),
    .ack_tx_qpn       (rtop_ack_tx_qpn),
    .ack_tx_psn       (rtop_ack_tx_psn),
    .ack_tx_wqe_info  (rtop_ack_tx_wqe),
    .pcie_wr_valid    (pcie_wr_valid),
    .pcie_wr_ready    (pcie_wr_ready_s),
    .pcie_wr_addr     (pcie_wr_addr),
    .pcie_wr_data     (pcie_wr_data),
    .pcie_wr_strb     (pcie_wr_strb),
    .pcie_wr_last     (pcie_wr_last),
    .cm_req_valid     (rtop_cm_valid),
    .cm_req_info      (rtop_cm_info),
    .cm_remote_qpn    (rtop_cm_remote_qpn),
    .cm_remote_pkey   (rtop_cm_remote_pkey),
    .cm_remote_sl     (rtop_cm_remote_sl),
    .cm_local_mac     (rtop_cm_local_mac),
    .cm_remote_mac    (rtop_cm_remote_mac),
    .cm_local_ip      (rtop_cm_local_ip),
    .cm_remote_ip     (rtop_cm_remote_ip),
    .cm_local_port    (rtop_cm_local_port),
    .cm_remote_port   (rtop_cm_remote_port),
    .cm_ready         (1'b1),
    .ack_info_vld     (rtop_ack_info_vld),
    .ack_info_data    (rtop_ack_info_data),
    .ack_data_vld     (rtop_ack_data_vld),
    .ack_data_eop     (rtop_ack_data_eop),
    .ack_data_data    (rtop_ack_data_data),
    .ack_info_afull   (1'b0),
    .ack_data_afull   (1'b0),
    .qpctx_rd_addr    (rtop_qpctx_rd_addr),
    .qpctx_rd_data    (qpctx_rd_data),
    .mr_reg_valid     (init_mr_valid),
    .mr_reg_table     (init_mr_table),
    .mr_reg_addr      (init_mr_addr),
    .mr_reg_data      (init_mr_data),
    .mr_reg_ready     (init_mr_ready),
    .recv_wqe_valid   (recv_wqe_valid),
    .recv_wqe_ready   (recv_wqe_ready),
    .recv_wqe_va      (recv_wqe_va),
    .recv_wqe_lkey    (recv_wqe_lkey),
    .recv_wqe_len     (recv_wqe_len),
        .rdma_top_status  (),
    .atomic_op_done   ()      // 通过分层引用 u_rdma_top.atomic_op_done 读取
);

// QP Context 读地址: packet_builder 查询时使用
assign qpctx_rd_addr = rtop_qpctx_rd_addr;

// ============================================================================
// proc_ack
// ============================================================================

wire [QPN_WIDTH-1:0] pack_qpn;
wire [23:0] pack_psn;
wire [1:0]  pack_status;
wire        pack_valid;
wire        pack_ready;

proc_ack #(
    .QPN_WIDTH  (QPN_WIDTH),
    .PSN_WIDTH  (24),
    .DATA_WIDTH (256),
    .FIFO_DEPTH (32)
) u_proc_ack (
    .clk                  (clk),
    .rst_n                (rst_n),     // proc_ack 已统一为低有效复位
    .ack_info_vld         (rtop_ack_info_vld),
    .ack_info_data        (rtop_ack_info_data),
    .ack_info_afull       (),
    .ack_data_vld         (rtop_ack_data_vld),
    .ack_data_eop         (rtop_ack_data_eop),
    .ack_data_data        (rtop_ack_data_data),
    .ack_data_afull       (),
    .ack_info_req_qpn     (pack_qpn),
    .ack_info_req_psn     (pack_psn),
    .ack_info_req_status  (pack_status),
    .ack_info_req_vld     (pack_valid),
    .ack_info_req_rdy     (pack_ready),
    .rdma_resp_info_vld   (),
    .rdma_resp_info_data  (),
    .rdma_resp_info_afull (1'b0),
    .rdma_resp_data_vld   (),
    .rdma_resp_data_data  (),
    .rdma_resp_data_afull (1'b0),
    .proc_ack_status      ()
);

// ============================================================================
// pkt_timeout_check 互连信号
// ============================================================================

wire        retransmit_valid;
wire        retransmit_ready;
wire [QPN_WIDTH-1:0] retransmit_qpn;
wire [PSN_WIDTH-1:0] retransmit_psn;

// pkt_timeout_check 内部互连
wire [7:0]            timeout_get_qpn_vld_addr;
wire [7:0]            timeout_retrans_qpn;
wire [PSN_WIDTH-1:0]  timeout_retrans_s_una;

// ============================================================================
// pkt_send (TX 调度器, 现在受 cm_connected 门控)
// host_cq_valid 输出由 interrupt_pending 门控, 避免中断未确认期间重复触发.
// ============================================================================

wire [QPN_WIDTH-1:0] ps_qpn;
wire [PSN_WIDTH-1:0] ps_psn;
wire [127:0]         ps_value;
wire                 ps_valid;
wire                 ps_ready;

// req_ack 路径: 只接 proc_ack (requester 收到的对端 ACK/NAK/READ_RESP)
// responder 侧生成的 ACK/NAK 不再经过 pkt_send, 改为直接送往 packet_builder 构造 BTH+AETH
// QPN_WIDTH 已升级至 16, proc_ack 输出全宽度 QPN, 无需高位补零
wire [QPN_WIDTH-1:0] req_ack_qpn_ext = pack_qpn;

// cm_connected 门控: 只有 QP 进入 RTS 才允许 host WQE 进入
wire host_wqe_gated_valid = host_wqe_valid && cm_connected;

// --- CQ 内部信号 (pkt_send 原始输出) ---
wire [QPN_WIDTH-1:0] cq_qpn_int;
wire [15:0]          cq_wqe_id_int;
wire [1:0]           cq_status_int;
wire                 cq_vld_int;     // 未门控的内部 CQ valid

pkt_send #(
    .QPN_WIDTH         (QPN_WIDTH),
    .PSN_WIDTH         (PSN_WIDTH),
    .VALUE_WIDTH       (128),
    .WQE_ID_WIDTH      (16),
    .KV_MAXNUM         (32),
    .FIFO_DEPTH        (32),
    .RETRY_COUNT_WIDTH (4)
) u_pkt_send (
    .clk              (clk),
    .rst_n            (rst_n),       // pkt_send 已改为低有效复位
    .req_pkt_qpn      (host_wqe_qpn_s),
    .req_pkt_psn      (host_wqe_psn_s),
    .req_pkt_value    (host_wqe_value_s),
    .req_pkt_wqe_id   (host_wqe_id_s),
    .req_pkt_vld      (host_wqe_valid_s && cm_connected),
    .req_pkt_rdy      (host_wqe_ready),
    .req_ack_qpn      (req_ack_qpn_ext),
    .req_ack_psn      (pack_psn),
    .req_ack_status   (pack_status),
    .req_ack_vld      (pack_valid),
    .req_ack_rdy      (pack_ready),
    .req_retrans_qpn  (retransmit_qpn),
        .req_retrans_psn  (retransmit_psn),
        .req_retrans_vld  (retransmit_valid),
        .req_retrans_rdy  (retransmit_ready),
    .pkt_create_qpn   (ps_qpn),
    .pkt_create_psn   (ps_psn),
    .pkt_create_value (ps_value),
    .pkt_create_vld   (ps_valid),
    .pkt_create_rdy   (ps_ready),
    .cq_qpn           (cq_qpn_int),
    .cq_wqe_id        (cq_wqe_id_int),
    .cq_status        (cq_status_int),
    .cq_vld           (cq_vld_int),
    .cq_rdy           (host_cq_ready_s)
);

// --- host_cq_valid 门控: 有中断 pending 时屏蔽新 CQE ---
assign host_cq_qpn    = cq_qpn_int;
assign host_cq_wqe_id = cq_wqe_id_int;
assign host_cq_status = cq_status_int;
assign host_cq_valid  = cq_vld_int && !interrupt_pending;

// ============================================================================
// packet_builder (使用共享 QP Context 的读数据作为 net_info_data)
// ============================================================================

wire [511:0] pb_value = {384'd0, ps_value};

packet_builder #(
    .C_DATA_WIDTH   (512),
    .C_ADDR_WIDTH   (ADDR_WIDTH),
    .C_QPN_WIDTH    (QPN_WIDTH),
    .C_PSN_WIDTH    (PSN_WIDTH),
    .NET_INFO_WIDTH (NET_INFO_WIDTH)
) u_packet_builder (
    .clk            (clk),
    .rst_n          (rst_n),
    .pkt_qpn        (ps_qpn),
    .pkt_psn        (ps_psn),
    .pkt_value      (pb_value),
    .pkt_valid      (ps_valid),
    .pkt_ready      (ps_ready),
    .ack_qpn        (rtop_ack_tx_qpn),
    .ack_psn        (rtop_ack_tx_psn),
    .ack_syndrome   (rtop_ack_tx_wqe[111:104]),
    .ack_msn        (rtop_ack_tx_wqe[103:80]),  // MSN from resp_ack_gen
    .ack_valid      (rtop_ack_tx_valid),
    .ack_ready      (rtop_ack_tx_ready),
        .net_info_qpn   (pb_net_info_qpn),
    .net_info_data  (pb_net_info_data),  // ← 从镜像 QP Context BRAM 读(builder 专用读口)
    .mm_rd_en       (pb_mm_rd_en),
    .mm_rd_addr     (pb_mm_rd_addr),
    .mm_rd_data     (pb_mm_rd_data),
    .mm_rd_valid    (pb_mm_rd_valid_r),
    .axis_tx_tdata  (eth_tx_tdata),
    .axis_tx_tvalid (eth_tx_tvalid),
    .axis_tx_tlast  (eth_tx_tlast),
    .axis_tx_tkeep  (eth_tx_tkeep),
    .axis_tx_tready (eth_tx_tready),
    .reg_control    (32'd0),
    .builder_status ()
);

// ============================================================================
// 统计计数与调试寄存器
// ============================================================================

reg [31:0] rx_pkt_cnt;       // 接收包计数 (以太网 RX)
reg [31:0] tx_pkt_cnt;       // 发送包计数 (以太网 TX)
reg [31:0] atomic_ops_cnt;   // Atomic 操作完成计数 (来自 rdma_top)

// rx_pkt_cnt: 每完成一个以太网 RX 包累加
wire rx_pkt_done = eth_rx_tvalid && eth_rx_tready && eth_rx_tlast;
wire tx_pkt_done = eth_tx_tvalid && eth_tx_tready && eth_tx_tlast;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n)
        rx_pkt_cnt <= 32'd0;
    else if (rx_pkt_done)
        rx_pkt_cnt <= rx_pkt_cnt + 1'b1;
end

always @(posedge clk or negedge rst_n) begin
    if (!rst_n)
        tx_pkt_cnt <= 32'd0;
    else if (tx_pkt_done)
        tx_pkt_cnt <= tx_pkt_cnt + 1'b1;
end

// atomic_ops_cnt: 使用 rdma_top 的独立 atomic_op_done 端口
// (替代原 rdma_top_status[7] 位提取, 避免硬编码位索引依赖)
wire atomic_op_done = u_rdma_top.atomic_op_done;
// is_atomic_req: 从 rdma_top_status[30] 提取当前是否 Atomic 请求
wire is_atomic_req  = u_rdma_top.rdma_top_status[30];
always @(posedge clk or negedge rst_n) begin
    if (!rst_n)
        atomic_ops_cnt <= 32'd0;
    else if (atomic_op_done)
        atomic_ops_cnt <= atomic_ops_cnt + 1'b1;
end

// nic_status: 调试统计信息 (32-bit)
// [31:26] 保留 (全 0)
// [25]    is_atomic_req — Atomic 请求标志 (来自 rdma_top_status[30])
// [24]    rtop_ack_info_vld
// [23]    rtop_ack_tx_valid
// [22]    ps_valid
// [21]    host_cq_valid
// [20]    cm_connected
// [19:18] cm_qp_state
// [17:10] atomic_ops_cnt[7:0]
// [9:2]   rx_pkt_cnt[7:0]
// [1:0]   保留
assign nic_status = {6'd0,
                     is_atomic_req,           // [25]
                     rtop_ack_info_vld,       // [24]
                     rtop_ack_tx_valid,       // [23]
                     ps_valid,                // [22]
                     host_cq_valid,           // [21]
                     cm_connected,            // [20]
                     cm_qp_state,             // [19:18]
                     atomic_ops_cnt[7:0],     // [17:10]
                     rx_pkt_cnt[7:0],         // [9:2]
                     2'd0};                   // [1:0]

// debug_status: 输出完整 32 位计数器供调试 (rx | tx | atomic)
assign debug_status = {rx_pkt_cnt, tx_pkt_cnt, atomic_ops_cnt};

// ============================================================================
// QPN 有效标志表 (基于 CM 写入 QP Context BRAM 自动跟踪)
// 当 CM 通过 qpctx_wr_en 写入 QP Context 时，标记对应 QPN 索引为有效，
// 用于替换原先 get_qpn_vld_data 的硬编码 1'b1。
// 深度 = QPCTX_DEPTH (256)，与 QP Context BRAM 一致。
//
// BugFix: 当 cm_connected 下降沿 (QP 连接断开) 时,
// 清除对应 QPN 的有效标志, 防止残留有效位导致错误的重传检测.
// ============================================================================

reg  qp_valid_table [0:QPCTX_DEPTH-1];
wire qp_valid_from_table;

integer qv_i;

// cm_connected 下降沿检测
reg cm_connected_d1;
always @(posedge clk or negedge rst_n) begin
    if (!rst_n)
        cm_connected_d1 <= 1'b0;
    else
        cm_connected_d1 <= cm_connected;
end
wire cm_connected_falling = cm_connected_d1 && !cm_connected;

// 锁存最近写入 qpctx 的 QPN (用于断连时清除)
reg [7:0] last_qpctx_wr_addr;
always @(posedge clk or negedge rst_n) begin
    if (!rst_n)
        last_qpctx_wr_addr <= 8'd0;
    else if (qpctx_wr_en)
        last_qpctx_wr_addr <= qpctx_wr_addr;
end

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        for (qv_i = 0; qv_i < QPCTX_DEPTH; qv_i = qv_i + 1) begin
            qp_valid_table[qv_i] <= 1'b0;
        end
    end else if (qpctx_wr_en) begin
        qp_valid_table[qpctx_wr_addr] <= 1'b1;
    end else if (cm_connected_falling) begin
        // QP 断连 -> 清除该 QPN 的有效标志
        qp_valid_table[last_qpctx_wr_addr] <= 1'b0;
    end
end

// 组合读: timeout_check 驱动 get_qpn_vld_addr 后, 组合返回该 QPN 是否已初始化
assign qp_valid_from_table = qp_valid_table[timeout_get_qpn_vld_addr];

// ============================================================================
// CQ 中断逻辑 (MSI-X)
// interrupt_pending 在 CQE 到达时置位, 主机写 cq_interrupt_ack 后清除.
// 门控 host_cq_valid (见上), 确保中断未确认期间不重复触发.
// msix_irq_pulse 为单周期脉冲, 连接至顶层中断控制器.
// ============================================================================

reg         interrupt_pending;      // 1 = 中断已发出, 等待主机 ACK
reg         msix_irq_pulse_r;       // 中断脉冲寄存器

// cq_interrupt_ack 上升沿检测
reg cq_interrupt_ack_d1;
always @(posedge clk or negedge rst_n) begin
    if (!rst_n)
        cq_interrupt_ack_d1 <= 1'b0;
    else
        cq_interrupt_ack_d1 <= cq_interrupt_ack;
end
wire cq_interrupt_ack_rise = cq_interrupt_ack && !cq_interrupt_ack_d1;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        interrupt_pending  <= 1'b0;
        msix_irq_pulse_r   <= 1'b0;
    end else begin
        // 默认: 中断脉冲只拉高一个周期
        msix_irq_pulse_r <= 1'b0;

        // ---- CQE 到达: 中断使能且无 pending -> 立即触发 ----
        if (cq_interrupt_en && cq_vld_int && host_cq_ready && !interrupt_pending) begin
            interrupt_pending  <= 1'b1;
            msix_irq_pulse_r   <= 1'b1;
        end

        // ---- 主机 ACK: 清除 pending ----
        if (cq_interrupt_ack_rise) begin
            interrupt_pending <= 1'b0;
        end
    end
end

// 中断输出 (单周期脉冲)
assign msix_irq_pulse = msix_irq_pulse_r;

// ============================================================================
// pkt_timeout_check 实例化 (超时检测 → 重传触发)
// retransmit_psn = s_una (最老的未确认 PSN), pkt_send 通过 CAM 恢复 WQE_ID 和 VALUE
// ============================================================================

assign retransmit_psn = timeout_retrans_s_una;

pkt_timeout_check #(
    .QPN_INDEX_WIDTH (8),
    .QPN_WIDTH       (QPN_WIDTH),
    .PSN_WIDTH       (PSN_WIDTH),
    .FIFO_DEPTH      (256)
) u_pkt_timeout_check (
    .clk                  (clk),
    .rst_n                (rst_n),
    .cfg_timeout_thresh   (cfg_timeout_thresh),
    .get_qpn_vld_addr     (timeout_get_qpn_vld_addr),
    .get_qpn_vld_data     (qp_valid_from_table),      // QPN 有效标志: CM 写入 QP Context 后置 1
    .vld_qpn_din          (timeout_vld_qpn_din),
    .vld_qpn_wr_en        (timeout_vld_qpn_wr_en),
    .vld_qpn_full         (timeout_vld_qpn_full),
    .ram_update_addr      (timeout_ram_addr),
    .ram_update_s_una     (timeout_ram_s_una),
    .ram_update_s_nxt     (timeout_ram_s_nxt),
    .ram_update_timestamp (timeout_ram_timestamp),
    .ram_update_we        (timeout_ram_we),
    .retransmit_qpn       (timeout_retrans_qpn),
    .retransmit_full_qpn  (retransmit_qpn),
    .retransmit_s_una     (timeout_retrans_s_una),
    .retransmit_s_nxt     (),
    .retransmit_valid     (retransmit_valid),
    .retransmit_ready     (retransmit_ready),
    .monitor_timeout_count(timeout_monitor_count)
);

endmodule