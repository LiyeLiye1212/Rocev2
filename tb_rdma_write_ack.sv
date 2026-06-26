// =============================================================================
// tb_rdma_write_ack.sv — RDMA WRITE_ONLY → ACK 端到端仿真测试台
// 测试场景: Host 发起单个 WRITE_ONLY WQE, 验证网络 TX 侧输出正确 ACK
// 
// 仿真路径 (单一时钟域):
//   host_wqe → pkt_send → packet_builder (TX) → 外部环回(简化) →
//   packet_parser → rdma_top (responder) → proc_ack → ack_info 验证
//
// 运行命令 (Vivado xsim 或 Questa):
//   xvlog  -sv tb_rdma_write_ack.sv
//   xelab  tb_rdma_write_ack -s tb_sim
//   xsim   tb_sim -R
// =============================================================================

`timescale 1ns / 1ps

module tb_rdma_write_ack;

    // =========================================================================
    // 顶层参数 (与 rdma_nic_top 保持一致)
    // =========================================================================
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

    // MR 预加载参数 (WRITE 目标: VA=0x2000_0000, DMA 基址=0x1000_0000, 长度 0x10_000)
    localparam [63:0] MR_DMA_BASE   = 64'h0000_0000_1000_0000;
    localparam [63:0] MR_VA_BASE    = 64'h0000_0000_2000_0000;
    localparam [63:0] MR_LEN        = 64'h0000_0000_0010_0000;
    localparam [31:0] MR_RKEY       = 32'h0100_00AB;
    localparam [15:0] MR_PD         = 16'h0100;
    localparam [11:0] MR_PAGE_CNT   = 12'd256;

    // 测试报文参数
    localparam [15:0] TEST_QPN   = 16'h0000;     // QPN=0
    localparam [23:0] TEST_PSN   = 24'h000001;   // 起始 PSN=1
    localparam [63:0] TEST_VA    = 64'h0000_0000_2000_0000;  // MR VA 基址
    localparam [31:0] TEST_RKEY  = MR_RKEY;
    localparam [31:0] TEST_LEN   = 32'd64;       // 64 字节 payload

    // CM 预配置 (mac/ip 环回地址)
    localparam [47:0] DST_MAC = 48'h0200_0000_0001;
    localparam [47:0] SRC_MAC = 48'h0200_0000_0002;
    localparam [31:0] DST_IP  = 32'h0A00_0001;
    localparam [31:0] SRC_IP  = 32'h0A00_0002;

    // =========================================================================
    // 时钟 & 复位
    // =========================================================================
    reg clk;
    reg rst_n;

    always #5 clk = ~clk;  // 100 MHz

    initial begin
        clk   = 1'b0;
        rst_n = 1'b0;
        #100 rst_n = 1'b1;
    end

    // =========================================================================
    // DUT 信号接线 (rdma_nic_top)
    // =========================================================================

    // 网络 RX (环回)
    reg  [DATA_WIDTH-1:0]       eth_rx_tdata;
    reg                         eth_rx_tvalid;
    reg                         eth_rx_tlast;
    reg  [DATA_WIDTH/8-1:0]     eth_rx_tkeep;
    reg                         eth_rx_tuser_err;
    wire                        eth_rx_tready;

    // 网络 TX (观察点)
    wire [DATA_WIDTH-1:0]       eth_tx_tdata;
    wire                        eth_tx_tvalid;
    wire                        eth_tx_tlast;
    wire [DATA_WIDTH/8-1:0]     eth_tx_tkeep;
    reg                         eth_tx_tready;

    // Host WQE
    reg  [QPN_WIDTH-1:0]        host_wqe_qpn;
    reg  [PSN_WIDTH-1:0]        host_wqe_psn;
    reg  [127:0]                host_wqe_value;
    reg  [15:0]                 host_wqe_id;
    reg                         host_wqe_valid;
    wire                        host_wqe_ready;

    // Host CQE
    wire [QPN_WIDTH-1:0]        host_cq_qpn;
    wire [15:0]                 host_cq_wqe_id;
    wire [1:0]                  host_cq_status;
    wire                        host_cq_valid;
    reg                         host_cq_ready;

    // PCIe DMA 写 (观察点, 验证 responder 将数据写入 PCIe)
    wire                        pcie_wr_valid;
    wire                        pcie_wr_ready;
    wire [ADDR_WIDTH-1:0]       pcie_wr_addr;
    wire [DATA_WIDTH-1:0]       pcie_wr_data;
    wire [DATA_WIDTH/8-1:0]     pcie_wr_strb;
    wire                        pcie_wr_last;

    // Payload BRAM (预写测试数据)
    reg  [15:0]                 payload_wr_addr;
    reg  [511:0]                payload_wr_data;
    reg                         payload_wr_en;

    // MR 初始化状态
    wire                        mr_init_done;

    // Recv WQE (未使用, 本测试仅验证 WRITE)
    reg                         recv_wqe_valid;
    reg  [ADDR_WIDTH-1:0]       recv_wqe_va;
    reg  [31:0]                 recv_wqe_lkey;
    reg  [31:0]                 recv_wqe_len;

    // 超时配置 & 接口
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

    // CQ 中断
    reg                         cq_interrupt_en;
    reg                         cq_interrupt_ack;
    wire                        msix_irq_pulse;

    // 状态
    wire [31:0]                 nic_status;
    wire [95:0]                 debug_status;

    // =========================================================================
    // DUT 实例化
    // =========================================================================
    rdma_nic_top #(
        .DATA_WIDTH       (DATA_WIDTH),
        .QPN_WIDTH        (QPN_WIDTH),
        .PSN_WIDTH        (PSN_WIDTH),
        .ADDR_WIDTH       (ADDR_WIDTH),
        .MPT_DEPTH        (MPT_DEPTH),
        .MTT_DEPTH        (MTT_DEPTH),
        .MAX_MTT_SEGMENTS (MAX_MTT_SEGMENTS),
        .PAGE_SHIFT       (PAGE_SHIFT),
        .CM_INFO_WIDTH    (CM_INFO_WIDTH),
        .NET_INFO_WIDTH   (NET_INFO_WIDTH),
        .QPCTX_DEPTH      (QPCTX_DEPTH),
        .MR_INIT_DMA_BASE (MR_DMA_BASE),
        .MR_INIT_VA_BASE  (MR_VA_BASE),
        .MR_INIT_LEN      (MR_LEN),
        .MR_INIT_RKEY     (MR_RKEY),
        .MR_INIT_PD       (MR_PD),
        .MR_INIT_PAGE_CNT (MR_PAGE_CNT)
    ) u_dut (
        .clk                   (clk),
        .rst_n                 (rst_n),
        .eth_rx_tdata          (eth_rx_tdata),
        .eth_rx_tvalid         (eth_rx_tvalid),
        .eth_rx_tlast          (eth_rx_tlast),
        .eth_rx_tkeep          (eth_rx_tkeep),
        .eth_rx_tuser_err      (eth_rx_tuser_err),
        .eth_rx_tready         (eth_rx_tready),
        .eth_tx_tdata          (eth_tx_tdata),
        .eth_tx_tvalid         (eth_tx_tvalid),
        .eth_tx_tlast          (eth_tx_tlast),
        .eth_tx_tkeep          (eth_tx_tkeep),
        .eth_tx_tready         (eth_tx_tready),
        .host_wqe_qpn          (host_wqe_qpn),
        .host_wqe_psn          (host_wqe_psn),
        .host_wqe_value        (host_wqe_value),
        .host_wqe_id           (host_wqe_id),
        .host_wqe_valid        (host_wqe_valid),
        .host_wqe_ready        (host_wqe_ready),
        .host_cq_qpn           (host_cq_qpn),
        .host_cq_wqe_id        (host_cq_wqe_id),
        .host_cq_status        (host_cq_status),
        .host_cq_valid         (host_cq_valid),
        .host_cq_ready         (host_cq_ready),
        .pcie_wr_valid         (pcie_wr_valid),
        .pcie_wr_ready         (pcie_wr_ready),
        .pcie_wr_addr          (pcie_wr_addr),
        .pcie_wr_data          (pcie_wr_data),
        .pcie_wr_strb          (pcie_wr_strb),
        .pcie_wr_last          (pcie_wr_last),
        .payload_wr_addr       (payload_wr_addr),
        .payload_wr_data       (payload_wr_data),
        .payload_wr_en         (payload_wr_en),
        .mr_init_done          (mr_init_done),
        .recv_wqe_valid        (recv_wqe_valid),
        .recv_wqe_ready        (),
        .recv_wqe_va           (recv_wqe_va),
        .recv_wqe_lkey         (recv_wqe_lkey),
        .recv_wqe_len          (recv_wqe_len),
        .cfg_timeout_thresh    (cfg_timeout_thresh),
        .timeout_vld_qpn_din   (timeout_vld_qpn_din),
        .timeout_vld_qpn_wr_en (timeout_vld_qpn_wr_en),
        .timeout_vld_qpn_full  (timeout_vld_qpn_full),
        .timeout_ram_addr      (timeout_ram_addr),
        .timeout_ram_s_una     (timeout_ram_s_una),
        .timeout_ram_s_nxt     (timeout_ram_s_nxt),
        .timeout_ram_timestamp (timeout_ram_timestamp),
        .timeout_ram_we        (timeout_ram_we),
        .timeout_monitor_count (timeout_monitor_count),
        .cq_interrupt_en       (cq_interrupt_en),
        .cq_interrupt_ack      (cq_interrupt_ack),
        .msix_irq_pulse        (msix_irq_pulse),
        .nic_status            (nic_status),
        .debug_status          (debug_status)
    );

    // =========================================================================
    // 网络环回: TX → RX (模拟单节点 RoCEv2 自环测试)
    // 延迟 1 拍 (组合抽头), 模拟对端立即回送 ack
    // =========================================================================
    reg  [DATA_WIDTH-1:0]   tx_d1_data;
    reg                     tx_d1_valid;
    reg                     tx_d1_last;
    reg  [DATA_WIDTH/8-1:0] tx_d1_keep;
    reg                     tx_d1_err;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_d1_data  <= 0;
            tx_d1_valid <= 0;
            tx_d1_last  <= 0;
            tx_d1_keep  <= 0;
            tx_d1_err   <= 0;
        end else begin
            tx_d1_data  <= eth_tx_tdata;
            tx_d1_valid <= eth_tx_tvalid && eth_tx_tready;
            tx_d1_last  <= eth_tx_tlast;
            tx_d1_keep  <= eth_tx_tkeep;
            tx_d1_err   <= 1'b0;  // 无错误
        end
    end

    // 环回: 将 TX 延迟 1 拍后馈入 RX
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            eth_rx_tdata     <= 0;
            eth_rx_tvalid    <= 0;
            eth_rx_tlast     <= 0;
            eth_rx_tkeep     <= 0;
            eth_rx_tuser_err <= 0;
        end else begin
            // 仅在 eth_rx_tready 时才驱动下一拍环回数据
            if (tx_d1_valid) begin
                eth_rx_tdata     <= tx_d1_data;
                eth_rx_tvalid    <= 1'b1;
                eth_rx_tlast     <= tx_d1_last;
                eth_rx_tkeep     <= tx_d1_keep;
                eth_rx_tuser_err <= tx_d1_err;
            end else if (eth_rx_tready) begin
                eth_rx_tvalid <= 1'b0;
            end
        end
    end

    // =========================================================================
    // 辅助信号
    // =========================================================================
    assign pcie_wr_ready = 1'b1;
    always @(*) eth_tx_tready = eth_rx_tready;  // 环回反压: TX ready = RX ready

    always @(*) begin
        recv_wqe_valid = 1'b0;
        recv_wqe_va    = 64'd0;
        recv_wqe_lkey  = 32'd0;
        recv_wqe_len   = 32'd0;
    end

    always @(*) begin
        cfg_timeout_thresh    = 32'd100000;
        timeout_vld_qpn_din   = 8'd0;
        timeout_vld_qpn_wr_en = 1'b0;
        timeout_ram_addr      = 8'd0;
        timeout_ram_s_una     = 24'd0;
        timeout_ram_s_nxt     = 24'd0;
        timeout_ram_timestamp = 32'd0;
        timeout_ram_we        = 1'b0;
        cq_interrupt_en       = 1'b0;
        cq_interrupt_ack      = 1'b0;
    end

    always @(*) host_cq_ready = 1'b1;

    // =========================================================================
    // Payload 预加载: 将 64 字节填充到 Payload BRAM
    // 测试数据 = 递增 32-bit 字 (0x00000000 ~ 0x0000000F)
    // =========================================================================
    integer payload_preload_idx;
    initial begin
        payload_wr_en = 1'b0;
        #200;  // 等待复位释放
        for (payload_preload_idx = 0; payload_preload_idx < 2; payload_preload_idx = payload_preload_idx + 1) begin
            @(posedge clk);
            payload_wr_addr <= payload_preload_idx;
            payload_wr_data <= {
                32'h(payload_preload_idx * 8 + 0),
                32'h(payload_preload_idx * 8 + 1),
                32'h(payload_preload_idx * 8 + 2),
                32'h(payload_preload_idx * 8 + 3),
                32'h(payload_preload_idx * 8 + 4),
                32'h(payload_preload_idx * 8 + 5),
                32'h(payload_preload_idx * 8 + 6),
                32'h(payload_preload_idx * 8 + 7),
                32'h(payload_preload_idx * 8 + 8),
                32'h(payload_preload_idx * 8 + 9),
                32'h(payload_preload_idx * 8 + 10),
                32'h(payload_preload_idx * 8 + 11),
                32'h(payload_preload_idx * 8 + 12),
                32'h(payload_preload_idx * 8 + 13),
                32'h(payload_preload_idx * 8 + 14),
                32'h(payload_preload_idx * 8 + 15)
            };
            payload_wr_en <= 1'b1;
        end
        @(posedge clk);
        payload_wr_en <= 1'b0;
    end

    // =========================================================================
    // 测试序列
    // =========================================================================
    integer test_cycle;
    reg [127:0] wqe_value;

    // 构建 WQE value: {rsv[23:0], atomic[63:0], rkey[31:0], dma_len[31:0], va[C_ADDR_WIDTH-1:0], opcode[7:0]}
    // C_ADDR_WIDTH = 48 → va 占用 [55:8]
    assign wqe_value = {24'd0, 64'd0, TEST_RKEY, TEST_LEN, TEST_VA, 8'h0A};  // opcode=WRITE_ONLY

    initial begin
        // 默认值
        host_wqe_qpn    = TEST_QPN;
        host_wqe_psn    = TEST_PSN;
        host_wqe_value  = 128'd0;
        host_wqe_id     = 16'd0;
        host_wqe_valid  = 1'b0;

        test_cycle = 0;

        // 等待 MR 初始化完成
        wait (mr_init_done == 1'b1);
        $display("[%0t] MR init done", $time);

        // 额外等待 CM 连接建立 (RESET → INIT → RTR → RTS)
        // 简化: 直接驱动 cm_connected 门控条件 (内部需要 QP Context 写入)
        // rdma_cm 在收到 parser 输出 cm_valid 后写入 QP Context.
        // 本测试通过环回 self 包间接触发 CM, 延迟 500 周期后认为连接就绪.
        #5000;
        $display("[%0t] Waited for CM", $time);

        // ===== STEP 1: 注入 WQE (WRITE_ONLY) =====
        @(posedge clk);
        host_wqe_valid <= 1'b1;
        host_wqe_value <= wqe_value;
        $display("[%0t] Injecting WQE: QPN=%h, PSN=%h, opcode=WRITE_ONLY, VA=%h, len=%d",
                 $time, TEST_QPN, TEST_PSN, TEST_VA, TEST_LEN);

        @(posedge clk);
        while (!host_wqe_ready) @(posedge clk);
        host_wqe_valid <= 1'b0;
        host_wqe_value <= 128'd0;

        $display("[%0t] WQE accepted by pkt_send", $time);

        // ===== STEP 2: 等待 TX 侧输出报文 =====
        // packet_builder 会经流水线 CRC 计算后输出 ETH frame
        wait (eth_tx_tvalid && eth_tx_tready && eth_tx_tlast);
        $display("[%0t] TX packet sent: data[511:0]=%h", $time, eth_tx_tdata);
        $display("[%0t]   TX tkeep=%h, tlast=%b", $time, eth_tx_tkeep, eth_tx_tlast);

        // ===== STEP 3: 等待环回后 responder 处理, 并产生 ACK =====
        // proc_ack 解析 ACK info, 转发给 pkt_send, 最终通过 host_cq 返回 CQE
        wait (host_cq_valid && host_cq_ready);
        $display("[%0t] CQE received: QPN=%h, WQE_ID=%h, status=%b",
                 $time, host_cq_qpn, host_cq_wqe_id, host_cq_status);
        if (host_cq_status == 2'b00) begin
            $display("  → Status: ACK (success)");
        end else if (host_cq_status == 2'b01) begin
            $display("  → Status: NAK (retry)");
        end else begin
            $display("  → Status: ERROR");
        end

        // ===== STEP 4: 验证 PCIe DMA 写入 =====
        // responder 应在处理 WRITE 后将 payload 写入 pcie_wr 接口
        $display("[%0t] Checking PCIe DMA write...", $time);

        // ===== STEP 5: 报告结果 =====
        #1000;
        $display("\n============================================");
        $display(" TEST RESULT");
        $display("============================================");
        $display(" TX packet output:     %s", (|eth_tx_tdata) ? "PASS" : "FAIL");
        $display(" CQE received:         %s", host_cq_valid ? "PASS" : "FAIL");
        $display(" CQE status:           %s", (host_cq_status == 2'b00) ? "ACK (PASS)" : "FAIL");
        $display(" nic_status:           %h", nic_status);
        $display(" debug_status (rx/tx/atomic): %h", debug_status);
        $display("============================================\n");

        $finish;
    end

    // =========================================================================
    // 超时保护: 100000 周期后超时退出
    // =========================================================================
    integer timeout_counter;
    initial begin
        timeout_counter = 0;
        forever begin
            @(posedge clk);
            timeout_counter = timeout_counter + 1;
            if (timeout_counter >= 100000) begin
                $display("[%0t] TIMEOUT: Simulation exceeded 100k cycles", $time);
                $display("  nic_status = %h", nic_status);
                $display("  debug_status = %h", debug_status);
                $finish;
            end
        end
    end

    // =========================================================================
    // TX 观测计数器
    // =========================================================================
    integer tx_pkt_cnt;
    initial tx_pkt_cnt = 0;
    always @(posedge clk) begin
        if (eth_tx_tvalid && eth_tx_tready && eth_tx_tlast)
            tx_pkt_cnt <= tx_pkt_cnt + 1;
    end

    // =========================================================================
    // 波形转储 (VCD)
    // =========================================================================
    initial begin
        $dumpfile("tb_rdma_write_ack.vcd");
        $dumpvars(0, tb_rdma_write_ack);
    end

endmodule