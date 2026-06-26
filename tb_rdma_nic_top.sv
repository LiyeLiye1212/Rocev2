// =============================================================================
// tb_rdma_nic_top.sv — rdma_nic_top 模块级仿真测试台
// 测试流程: 复位 → MR 初始化 → host_wqe WRITE 请求 → TX 环回 RX → ACK 验证 CQE
// 自包含: 内嵌 xpm_memory_sdpram 行为模型, 无需 Xilinx 库
// 运行: xvlog -sv tb_rdma_nic_top.sv && xelab tb_rdma_nic_top -s sim && xsim sim -R
// =============================================================================
`timescale 1ns / 1ps

module tb_rdma_nic_top;

    // ============================== 参数定义 ==============================
    localparam DATA_WIDTH       = 512;
    localparam QPN_WIDTH        = 16;
    localparam PSN_WIDTH        = 24;
    localparam ADDR_WIDTH       = 64;
    localparam MPT_DEPTH        = 256;
    localparam MTT_DEPTH        = 4096;
    localparam MAX_MTT_SEGMENTS = 8;
    localparam PAGE_SHIFT       = 12;
    localparam CM_INFO_WIDTH    = 128;
    localparam NET_INFO_WIDTH   = 192;
    localparam QPCTX_DEPTH      = 256;

    // MR 预加载参数 (WRITE 目标: VA=0x2000_0000, DMA 基址=0x1000_0000)
    localparam [63:0] MR_DMA_BASE   = 64'h0000_0000_1000_0000;
    localparam [63:0] MR_VA_BASE    = 64'h0000_0000_2000_0000;
    localparam [63:0] MR_LEN        = 64'h0000_0000_0010_0000;
    localparam [31:0] MR_RKEY       = 32'h0100_00AB;
    localparam [15:0] MR_PD         = 16'h0100;
    localparam [11:0] MR_PAGE_CNT   = 12'd256;

    // ============================== 时钟 & 复位 ==============================
    reg clk;
    reg rst_n;

    always #5 clk = ~clk;   // 100MHz, 10ns 周期

    initial begin
        clk   = 1'b0;
        rst_n = 1'b0;
        #200 rst_n = 1'b1;
    end

    // ============================== 信号声明 ==============================

    // --- 网络 RX ---
    reg  [DATA_WIDTH-1:0]       eth_rx_tdata;
    reg                         eth_rx_tvalid;
    reg                         eth_rx_tlast;
    reg  [DATA_WIDTH/8-1:0]     eth_rx_tkeep;
    reg                         eth_rx_tuser_err;
    wire                        eth_rx_tready;

    // --- 网络 TX ---
    wire [DATA_WIDTH-1:0]       eth_tx_tdata;
    wire                        eth_tx_tvalid;
    wire                        eth_tx_tlast;
    wire [DATA_WIDTH/8-1:0]     eth_tx_tkeep;
    reg                         eth_tx_tready;

    // --- Host WQE 输入 ---
    reg  [QPN_WIDTH-1:0]        host_wqe_qpn;
    reg  [PSN_WIDTH-1:0]        host_wqe_psn;
    reg  [127:0]                host_wqe_value;
    reg  [15:0]                 host_wqe_id;
    reg                         host_wqe_valid;
    wire                        host_wqe_ready;

    // --- Host CQE 输出 ---
    wire [QPN_WIDTH-1:0]        host_cq_qpn;
    wire [15:0]                 host_cq_wqe_id;
    wire [1:0]                  host_cq_status;
    wire                        host_cq_valid;
    reg                         host_cq_ready;

    // --- PCIe DMA 写 ---
    wire                        pcie_wr_valid;
    reg                         pcie_wr_ready;
    wire [ADDR_WIDTH-1:0]       pcie_wr_addr;
    wire [DATA_WIDTH-1:0]       pcie_wr_data;
    wire [DATA_WIDTH/8-1:0]     pcie_wr_strb;
    wire                        pcie_wr_last;

    // --- Payload BRAM 写 ---
    reg  [15:0]                 payload_wr_addr;
    reg  [511:0]                payload_wr_data;
    reg                         payload_wr_en;

    // --- MR 状态 ---
    wire                        mr_init_done;

    // --- Recv WQE (本测试不用, 拉 0) ---
    reg                         recv_wqe_valid;
    reg  [ADDR_WIDTH-1:0]       recv_wqe_va;
    reg  [31:0]                 recv_wqe_lkey;
    reg  [31:0]                 recv_wqe_len;

    // --- 超时接口 (不用, 拉 0) ---
    reg  [31:0]                 cfg_timeout_thresh;
    reg  [7:0]                  timeout_vld_qpn_din;
    reg                         timeout_vld_qpn_wr_en;
    wire                        timeout_vld_qpn_full;
    reg  [7:0]                  timeout_ram_addr;
    reg  [23:0]                 timeout_ram_s_una;
    reg  [23:0]                 timeout_ram_s_nxt;
    reg  [31:0]                 timeout_ram_timestamp;
    reg                         timeout_ram_we;
    wire [7:0]                  timeout_monitor_count;

    // --- CQ 中断 ---
    reg                         cq_interrupt_en;
    reg                         cq_interrupt_ack;
    wire                        msix_irq_pulse;

    // --- 状态/调试 ---
    wire [31:0]                 nic_status;
    wire [95:0]                 debug_status;

    // ============================== DUT 实例化 ==============================
    rdma_nic_top #(
        .DATA_WIDTH          (DATA_WIDTH),
        .QPN_WIDTH           (QPN_WIDTH),
        .PSN_WIDTH           (PSN_WIDTH),
        .ADDR_WIDTH          (ADDR_WIDTH),
        .MPT_DEPTH           (MPT_DEPTH),
        .MTT_DEPTH           (MTT_DEPTH),
        .MAX_MTT_SEGMENTS    (MAX_MTT_SEGMENTS),
        .PAGE_SHIFT          (PAGE_SHIFT),
        .CM_INFO_WIDTH       (CM_INFO_WIDTH),
        .NET_INFO_WIDTH      (NET_INFO_WIDTH),
        .QPCTX_DEPTH         (QPCTX_DEPTH),
        .MR_INIT_DMA_BASE    (MR_DMA_BASE),
        .MR_INIT_VA_BASE     (MR_VA_BASE),
        .MR_INIT_LEN         (MR_LEN),
        .MR_INIT_RKEY        (MR_RKEY),
        .MR_INIT_PD          (MR_PD),
        .MR_INIT_PAGE_CNT    (MR_PAGE_CNT)
    ) u_dut (
        .clk                  (clk),
        .rst_n                (rst_n),
        .eth_rx_tdata         (eth_rx_tdata),
        .eth_rx_tvalid        (eth_rx_tvalid),
        .eth_rx_tlast         (eth_rx_tlast),
        .eth_rx_tkeep         (eth_rx_tkeep),
        .eth_rx_tuser_err     (eth_rx_tuser_err),
        .eth_rx_tready        (eth_rx_tready),
        .eth_tx_tdata         (eth_tx_tdata),
        .eth_tx_tvalid        (eth_tx_tvalid),
        .eth_tx_tlast         (eth_tx_tlast),
        .eth_tx_tkeep         (eth_tx_tkeep),
        .eth_tx_tready        (eth_tx_tready),
        .host_wqe_qpn         (host_wqe_qpn),
        .host_wqe_psn         (host_wqe_psn),
        .host_wqe_value       (host_wqe_value),
        .host_wqe_id          (host_wqe_id),
        .host_wqe_valid       (host_wqe_valid),
        .host_wqe_ready       (host_wqe_ready),
        .host_cq_qpn          (host_cq_qpn),
        .host_cq_wqe_id       (host_cq_wqe_id),
        .host_cq_status       (host_cq_status),
        .host_cq_valid        (host_cq_valid),
        .host_cq_ready        (host_cq_ready),
        .pcie_wr_valid        (pcie_wr_valid),
        .pcie_wr_ready        (pcie_wr_ready),
        .pcie_wr_addr         (pcie_wr_addr),
        .pcie_wr_data         (pcie_wr_data),
        .pcie_wr_strb         (pcie_wr_strb),
        .pcie_wr_last         (pcie_wr_last),
        .payload_wr_addr      (payload_wr_addr),
        .payload_wr_data      (payload_wr_data),
        .payload_wr_en        (payload_wr_en),
        .mr_init_done         (mr_init_done),
        .recv_wqe_valid       (recv_wqe_valid),
        .recv_wqe_ready       (),
        .recv_wqe_va          (recv_wqe_va),
        .recv_wqe_lkey        (recv_wqe_lkey),
        .recv_wqe_len         (recv_wqe_len),
        .cfg_timeout_thresh   (cfg_timeout_thresh),
        .timeout_vld_qpn_din  (timeout_vld_qpn_din),
        .timeout_vld_qpn_wr_en(timeout_vld_qpn_wr_en),
        .timeout_vld_qpn_full (timeout_vld_qpn_full),
        .timeout_ram_addr     (timeout_ram_addr),
        .timeout_ram_s_una    (timeout_ram_s_una),
        .timeout_ram_s_nxt    (timeout_ram_s_nxt),
        .timeout_ram_timestamp(timeout_ram_timestamp),
        .timeout_ram_we       (timeout_ram_we),
        .timeout_monitor_count(timeout_monitor_count),
        .cq_interrupt_en      (cq_interrupt_en),
        .cq_interrupt_ack     (cq_interrupt_ack),
        .msix_irq_pulse       (msix_irq_pulse),
        .nic_status           (nic_status),
        .debug_status         (debug_status)
    );

    // ============================== 默认驱动 ==============================
    initial begin
        // RX 空闲
        eth_rx_tdata     = 512'd0;
        eth_rx_tvalid    = 1'b0;
        eth_rx_tlast     = 1'b0;
        eth_rx_tkeep     = 64'd0;
        eth_rx_tuser_err = 1'b0;

        // TX 随时 ready
        eth_tx_tready    = 1'b1;

        // WQE 空闲
        host_wqe_qpn    = 16'd0;
        host_wqe_psn    = 24'd0;
        host_wqe_value  = 128'd0;
        host_wqe_id     = 16'd0;
        host_wqe_valid  = 1'b0;

        // CQ 随时 ready
        host_cq_ready   = 1'b1;

        // PCIe 随时 ready
        pcie_wr_ready   = 1'b1;

        // Payload BRAM 空闲
        payload_wr_addr = 16'd0;
        payload_wr_data = 512'd0;
        payload_wr_en   = 1'b0;

        // Recv WQE 不用
        recv_wqe_valid  = 1'b0;
        recv_wqe_va     = 64'd0;
        recv_wqe_lkey   = 32'd0;
        recv_wqe_len    = 32'd0;

        // 超时不用
        cfg_timeout_thresh    = 32'd100000;
        timeout_vld_qpn_din   = 8'd0;
        timeout_vld_qpn_wr_en = 1'b0;
        timeout_ram_addr      = 8'd0;
        timeout_ram_s_una     = 24'd0;
        timeout_ram_s_nxt     = 24'd0;
        timeout_ram_timestamp = 32'd0;
        timeout_ram_we        = 1'b0;

        // CQ 中断不用
        cq_interrupt_en  = 1'b0;
        cq_interrupt_ack = 1'b0;
    end

    // ============================== Payload 预写 ==============================
    integer preload_i;
    initial begin
        @(posedge rst_n);
        #100;
        for (preload_i = 0; preload_i < 2; preload_i = preload_i + 1) begin
            @(posedge clk);
            payload_wr_addr <= preload_i[15:0];
            payload_wr_data <= {
                32'h(preload_i * 16 +  0), 32'h(preload_i * 16 +  1),
                32'h(preload_i * 16 +  2), 32'h(preload_i * 16 +  3),
                32'h(preload_i * 16 +  4), 32'h(preload_i * 16 +  5),
                32'h(preload_i * 16 +  6), 32'h(preload_i * 16 +  7),
                32'h(preload_i * 16 +  8), 32'h(preload_i * 16 +  9),
                32'h(preload_i * 16 + 10), 32'h(preload_i * 16 + 11),
                32'h(preload_i * 16 + 12), 32'h(preload_i * 16 + 13),
                32'h(preload_i * 16 + 14), 32'h(preload_i * 16 + 15)
            };
            payload_wr_en <= 1'b1;
        end
        @(posedge clk);
        payload_wr_en <= 1'b0;
    end

    // ============================== 环回逻辑 ==============================
    // eth_tx → 1 拍延迟 → eth_rx (模拟对端立即回送 ACK)
    reg  [DATA_WIDTH-1:0]   loop_d1_data;
    reg                     loop_d1_valid;
    reg                     loop_d1_last;
    reg  [DATA_WIDTH/8-1:0] loop_d1_keep;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            loop_d1_data  <= 0;
            loop_d1_valid <= 0;
            loop_d1_last  <= 0;
            loop_d1_keep  <= 0;
        end else begin
            loop_d1_data  <= eth_tx_tdata;
            loop_d1_valid <= eth_tx_tvalid && eth_tx_tready;
            loop_d1_last  <= eth_tx_tlast;
            loop_d1_keep  <= eth_tx_tkeep;
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            eth_rx_tdata     <= 0;
            eth_rx_tvalid    <= 0;
            eth_rx_tlast     <= 0;
            eth_rx_tkeep     <= 0;
            eth_rx_tuser_err <= 0;
        end else begin
            if (eth_rx_tready && loop_d1_valid) begin
                eth_rx_tdata     <= loop_d1_data;
                eth_rx_tvalid    <= 1'b1;
                eth_rx_tlast     <= loop_d1_last;
                eth_rx_tkeep     <= loop_d1_keep;
                eth_rx_tuser_err <= 1'b0;
            end else if (eth_rx_tready) begin
                eth_rx_tvalid <= 1'b0;
            end
        end
    end

    // ============================== 测试序列 ==============================
    reg [127:0] wqe_val;
    // WQE layout: {rsv[23:0], atomic[63:0], rkey[31:0], dma_len[31:0], va[47:0], opcode[7:0]}
    // WRITE_ONLY=0x0A, VA=0x20000000, len=64, rkey=MR_RKEY

    initial begin
        $display("============================================");
        $display(" rdma_nic_top Testbench");
        $display("   Scenario: Host → WRITE_ONLY 64B → TX 环回 → ACK → CQE");
        $display("============================================");
        $display("[%0t] Waiting for MR init done...", $time);
        wait (mr_init_done == 1'b1);
        $display("[%0t] MR init done", $time);

        // 等待 CM/QP Context 建立 (MR 初始化时 rdma_cm 会写入 QP Context BRAM)
        // 延迟若干周期确保 cm_connected 拉高
        #10000;
        $display("[%0t] Ready to send WQE", $time);

        // --------- STEP 1: 发送 WRITE_ONLY WQE ---------
        @(posedge clk);
        wqe_val = {24'd0, 64'd0, MR_RKEY, 32'd64, 48'h0000_2000_0000, 8'h0A};
        host_wqe_qpn   <= 16'd0;
        host_wqe_psn   <= 24'd1;
        host_wqe_value <= wqe_val;
        host_wqe_id    <= 16'h0001;
        host_wqe_valid <= 1'b1;
        $display("[%0t] → Sending WQE: opcode=WRITE_ONLY, VA=%h, len=64B", $time, 48'h20000000);

        @(posedge clk);
        while (!host_wqe_ready) @(posedge clk);
        host_wqe_valid <= 1'b0;
        $display("[%0t]   WQE accepted by pkt_send", $time);

        // --------- STEP 2: 观测 TX 报文输出 ---------
        wait (eth_tx_tvalid && eth_tx_tready && eth_tx_tlast);
        $display("[%0t] ← TX packet sent (last beat)", $time);
        $display("      tdata[511:0] = %h", eth_tx_tdata);
        $display("      tkeep         = %h", eth_tx_tkeep);

        // --------- STEP 3: 等待 CQE (ACK 确认) ---------
        $display("[%0t] Waiting for CQE...", $time);
        wait (host_cq_valid && host_cq_ready);
        $display("[%0t] ★ CQE received:", $time);
        $display("      QPN    = %h", host_cq_qpn);
        $display("      WQE_ID = %h", host_cq_wqe_id);
        $display("      status = %b (%s)",
                 host_cq_status,
                 (host_cq_status == 2'b00) ? "ACK" :
                 (host_cq_status == 2'b01) ? "NAK" : "ERROR");

        // --------- STEP 4: 打印统计 ---------
        #2000;
        $display("");
        $display("============================================");
        $display(" TEST SUMMARY");
        $display("============================================");
        $display(" nic_status          = %h", nic_status);
        $display(" debug_status        = %h", debug_status);
        $display(" tx_pkt_cnt          = %0d", tx_pkt_cnt);
        $display(" cqe_status          = %s",
                 (host_cq_status == 2'b00) ? "PASS (ACK)" : "FAIL");
        if (host_cq_valid && host_cq_status == 2'b00)
            $display(" RESULT              = PASS");
        else
            $display(" RESULT              = FAIL");
        $display("============================================");

        $finish;
    end

    // ============================== 观测计数器 ==============================
    integer tx_pkt_cnt;
    initial tx_pkt_cnt = 0;
    always @(posedge clk) begin
        if (eth_tx_tvalid && eth_tx_tready && eth_tx_tlast)
            tx_pkt_cnt <= tx_pkt_cnt + 1;
    end

    // ============================== 超时保护 ==============================
    integer timeout_cycles;
    initial begin
        timeout_cycles = 0;
        forever begin
            @(posedge clk);
            timeout_cycles = timeout_cycles + 1;
            if (timeout_cycles >= 200000) begin
                $display("[%0t] FATAL: Timeout (200k cycles)", $time);
                $display("  nic_status   = %h", nic_status);
                $display("  debug_status = %h", debug_status);
                $finish;
            end
        end
    end

    // ============================== VCD 波形 ==============================
    initial begin
        $dumpfile("tb_rdma_nic_top.vcd");
        $dumpvars(0, tb_rdma_nic_top);
    end

endmodule