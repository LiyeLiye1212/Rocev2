// =============================================================================
// packet_parser.v
// 功能：解析RoCEv2报文，区分ACK报文、RQ报文和CM报文
// 特性：
//   - 支持RoCEv2报文解析（MAC+IP+UDP+BTH）
//   - 通过BTH操作码区分ACK报文、RQ报文和CM报文
//   - 提取ACK信息发送到proc_ack模块
//   - 提取RQ信息发送到 rdma_top/responder_wrapper (SEND 处理已内联)
//   - 提取CM信息发送到rdma_cm模块
// =============================================================================

module packet_parser #(
    parameter C_DATA_WIDTH    = 512,   // 数据总线宽度
    parameter C_QPN_WIDTH     = 16,    // QP数量位宽
    parameter C_PSN_WIDTH     = 24,    // PSN序列号位宽
    parameter ACK_INFO_WIDTH  = 64,    // ACK信息位宽
    parameter ACK_DATA_WIDTH  = 288,   // ACK数据位宽
    parameter RQ_INFO_WIDTH   = 192,   // RQ信息位宽 (opcode8+qpn16+psn24+va64+rkey32+len32+rsv16)
    parameter RQ_DATA_WIDTH   = 512,   // RQ数据位宽
    parameter CM_INFO_WIDTH   = 128    // CM信息位宽
)(
    // 时钟和复位
    input wire                         clk,
    input wire                         rst_n,
    
    // ----------------------------------
    // 输入接口：来自CMAC的AXI Stream
    // ----------------------------------
    input wire [C_DATA_WIDTH-1:0]      axis_rx_tdata,
    input wire                         axis_rx_tvalid,
    input wire                         axis_rx_tlast,
    input wire [C_DATA_WIDTH/8-1:0]    axis_rx_tkeep,
    input wire                         axis_rx_tuser_err,
    output wire                        axis_rx_tready,
    
    // ----------------------------------
    // 输出接口：ACK信息到proc_ack
    // ----------------------------------
    output wire                        ack_info_vld,
    output wire [ACK_INFO_WIDTH-1:0]   ack_info_data,
    input wire                         ack_info_afull,
    
    output wire                        ack_data_vld,
    output wire                        ack_data_eop,
    output wire [ACK_DATA_WIDTH-1:0]   ack_data_data,
    input wire                         ack_data_afull,
    
        // ----------------------------------
    // 输出接口：RQ信息到 rdma_top/responder_wrapper
    // ----------------------------------
    output wire                        rq_info_vld,
    output wire [RQ_INFO_WIDTH-1:0]    rq_info_data,
    input wire                         rq_info_afull,
    
    output wire                        rq_data_vld,
    output wire                        rq_data_eop,
    output wire [RQ_DATA_WIDTH-1:0]    rq_data_data,
    input wire                         rq_data_afull,
        output wire                        rq_pkt_has_reth,  // beat1 含 RETH 残留 3 字节 (FIRST/ONLY 包型)
    output wire [63:0]                 rq_atomic_swap,    // AtomicETH.Swap (Atomic 包专用)
    output wire [63:0]                 rq_atomic_compare, // AtomicETH.Compare (Atomic 包专用)
    
    // ----------------------------------
    // 输出接口：CM信息到rdma_cm模块
    // ----------------------------------
    output wire                        cm_valid,
    output wire [CM_INFO_WIDTH-1:0]    cm_info,
    output wire [23:0]                 cm_remote_qpn,
    output wire [15:0]                 cm_remote_pkey,
    output wire [7:0]                  cm_remote_sl,
    output wire [47:0]                 cm_local_mac,
    output wire [47:0]                 cm_remote_mac,
    output wire [31:0]                 cm_local_ip,
    output wire [31:0]                 cm_remote_ip,
    output wire [15:0]                 cm_local_port,
    output wire [15:0]                 cm_remote_port,
    input wire                         cm_ready,
    
    // ----------------------------------
    // 状态和控制
    // ----------------------------------
    output wire [31:0]                 parser_status
);

// =============================================================================
// 内部参数定义
// =============================================================================

// BTH操作码定义 (IBA Annex A17, RC service type 3'b000)
localparam OPCODE_RDMA_WRITE_FIRST    = 8'h06;  // 多包首包, 含 RETH
localparam OPCODE_RDMA_WRITE_MIDDLE   = 8'h07;  // 多包中间包, 无额外头
localparam OPCODE_RDMA_WRITE_LAST     = 8'h08;  // 多包尾包, 无额外头
localparam OPCODE_RDMA_WRITE_LAST_IMM = 8'h09;  // 尾包+立即数
localparam OPCODE_RDMA_WRITE_ONLY     = 8'h0A;  // 单包 WRITE, 含 RETH
localparam OPCODE_RDMA_WRITE_ONLY_IMM = 8'h0B;  // 单包 WRITE+立即数
localparam OPCODE_RDMA_READ_REQUEST   = 8'h0C;  // RC READ Request
localparam OPCODE_SEND_ONLY           = 8'h04;  // RC Send Only
localparam OPCODE_SEND_ONLY_IMM       = 8'h05;  // RC Send Only with Immediate
localparam OPCODE_ATOMIC              = 8'h13;  // RC CmpSwap

// ACK相关操作码 (IBTA RC service type)
// FIX: OPCODE_ACK 由 8'h10 改为 8'h11 (RC Acknowledge, BTH+AETH, 与 packet_builder 统一)
//      OPCODE_ATOMIC_ACK 由 8'h11 改为 8'h12 (原值与 OPCODE_ACK 冲突, 8'h12 为 Atomic Acknowledge)
//      OPCODE_RDMA_READ_RESP_ONLY 保持 8'h10 (RC RDMA Read Response Only, BTH+payload)
localparam OPCODE_ACK                 = 8'h11;  // RC Acknowledge (BTH+AETH)
localparam OPCODE_ATOMIC_ACK          = 8'h12;  // RC Atomic Acknowledge
localparam OPCODE_RDMA_READ_RESP_FIRST  = 8'h0D;
localparam OPCODE_RDMA_READ_RESP_MIDDLE = 8'h0E;
localparam OPCODE_RDMA_READ_RESP_LAST   = 8'h0F;
localparam OPCODE_RDMA_READ_RESP_ONLY   = 8'h10;  // RC RDMA Read Response Only

// CM操作码定义
localparam OPCODE_CM_CONNECT_REQUEST  = 8'h01;
localparam OPCODE_CM_CONNECT_RESPONSE = 8'h02;
localparam OPCODE_CM_READY            = 8'h03;
localparam OPCODE_CM_DISCONNECT       = 8'h04;
localparam OPCODE_CM_ACK              = 8'h05;
localparam OPCODE_CM_NAK              = 8'h06;

// CM UDP端口号
localparam CM_UDP_PORT = 16'd4791; // RoCEv2 标准 UDP 端口 (IANA: roce, 4791)

// 报文头偏移量
localparam ETH_HEADER_LENGTH         = 14;  // 以太网头长度(字节)
localparam IP_HEADER_LENGTH          = 20;  // IP头长度(字节)
localparam UDP_HEADER_LENGTH         = 8;   // UDP头长度(字节)
localparam BTH_HEADER_LENGTH         = 12;  // BTH头长度(字节)
localparam CM_HEADER_LENGTH          = 8;   // CM头长度(字节)

localparam TOTAL_HEADER_LENGTH      = ETH_HEADER_LENGTH + IP_HEADER_LENGTH + UDP_HEADER_LENGTH + BTH_HEADER_LENGTH;
localparam TOTAL_CM_HEADER_LENGTH   = TOTAL_HEADER_LENGTH + CM_HEADER_LENGTH;

// 状态机状态定义
// FIX: 重新分配为 6-bit 独热码，消除 STATE_PROCESS_RQ 与 STATE_PROCESS_CM 的 bit[4] 冲突
//      原定义: PROCESS_RQ=5'b10000, PROCESS_CM=5'b10001 最高位均为1，综合工具可能将其视为同一状态
localparam STATE_IDLE               = 6'b000001;
localparam STATE_PARSE_HEADERS      = 6'b000010;
localparam STATE_PARSE_BTH          = 6'b000100;
localparam STATE_PROCESS_ACK        = 6'b001000;
localparam STATE_PROCESS_RQ         = 6'b010000;
localparam STATE_PROCESS_CM         = 6'b100000;

// =============================================================================
// 内部信号声明
// =============================================================================

// FIX: 状态寄存器宽度同步更新为 6-bit，匹配新的独热码编码
// 状态机信号
reg [5:0] current_state;
reg [5:0] next_state;

// 输入锁存
reg [C_DATA_WIDTH-1:0]    latched_data;
reg                       latched_valid;
reg                       latched_last;
reg [C_DATA_WIDTH/8-1:0]  latched_keep;
reg                       latched_error;

// 报文头解析信号
wire [47:0] eth_dst_mac;
wire [47:0] eth_src_mac;
wire [15:0] eth_type;

wire [31:0] ip_src_ip;
wire [31:0] ip_dst_ip;
wire [7:0]  ip_protocol;

wire [15:0] udp_src_port;
wire [15:0] udp_dst_port;
wire [15:0] udp_length;

wire [7:0]  bth_opcode;
wire [7:0]  bth_se_mig_pad;
wire [15:0] bth_pkey;
wire [7:0]  bth_reserved;
wire [C_QPN_WIDTH-1:0] bth_dqpn;
wire [7:0]  bth_ackreq;
wire [C_PSN_WIDTH-1:0] bth_psn;

// CM特定字段
wire [7:0]  cm_opcode;
wire [23:0] cm_remote_qpn_int;
wire [15:0] cm_remote_pkey_int;
wire [7:0]  cm_remote_sl_int;

// ACK特定字段
wire [7:0]  aeth_syndrome;
wire [7:0]  aeth_msn;

// RQ特定字段
wire [C_QPN_WIDTH-1:0] rq_sqpn;
wire [63:0] reth_va;
wire [31:0] reth_rkey;
wire [31:0] reth_dma_len;
wire [63:0] atomic_swap;
wire [63:0] atomic_compare;
wire [31:0] imm_data;

// 报文类型判断
wire is_ack_packet;
wire is_rq_packet;
wire is_cm_packet;
wire is_read_resp;
wire is_atomic_ack;

// 解析控制信号
reg [15:0] bytes_processed;
reg [15:0] payload_length;
reg [7:0]  packet_opcode;

// 锁存的报文头字段(beat0 捕获, 报文结束时用于组 rq_info/ack_info)
reg [C_QPN_WIDTH-1:0] hdr_dqpn;
reg [C_PSN_WIDTH-1:0] hdr_psn;
reg [63:0]            hdr_reth_va;
reg [31:0]            hdr_reth_rkey;
reg [31:0]            hdr_reth_dma_len;
reg [7:0]             hdr_dma_msb;      // DMALen MSB (beat0 末字节), 供 beat1 组完整 32-bit
reg                   rq_has_reth_r;    // 当前包有 RETH (FIRST/ONLY)
reg                   rq_beat1_done;    // beat1 已补充 DMALen 剩余字节
reg [31:0]            hdr_imm_data;
reg [7:0]             hdr_aeth_syndrome;
reg [63:0]            hdr_atomic_swap;      // 锁存的 AtomicETH.Swap
reg [63:0]            hdr_atomic_compare;   // 锁存的 AtomicETH.Compare

// 输出控制信号
reg ack_info_vld_reg;
reg [ACK_INFO_WIDTH-1:0] ack_info_data_reg;
reg ack_data_vld_reg;
reg ack_data_eop_reg;
reg [ACK_DATA_WIDTH-1:0] ack_data_data_reg;

reg rq_info_vld_reg;
reg [RQ_INFO_WIDTH-1:0] rq_info_data_reg;
reg rq_data_vld_reg;
reg rq_data_eop_reg;
reg [RQ_DATA_WIDTH-1:0] rq_data_data_reg;

reg cm_valid_reg;
reg [CM_INFO_WIDTH-1:0] cm_info_reg;
reg [23:0] cm_remote_qpn_reg;
reg [15:0] cm_remote_pkey_reg;
reg [7:0] cm_remote_sl_reg;
reg [47:0] cm_local_mac_reg;
reg [47:0] cm_remote_mac_reg;
reg [31:0] cm_local_ip_reg;
reg [31:0] cm_remote_ip_reg;
reg [15:0] cm_local_port_reg;
reg [15:0] cm_remote_port_reg;

// 数据流控制信号
reg processing_ack_packet;
reg processing_rq_packet;
reg packet_complete;

// =============================================================================
// ICRC Verification (RoCEv2: polynomial 0xEDB88320, reflected, init=1, output invert)
//   覆盖范围: IP头(20B) + UDP头(8B) + BTH(12B) + 额外头 + payload
//   变体字段掩码: IP checksum[24:25]=0xFF, UDP checksum[40:41]=0xFF, BTH Resv8a[46]=0xFF
// =============================================================================

localparam ICRC_ST_IDLE = 2'd0;
localparam ICRC_ST_CALC = 2'd1;
localparam ICRC_ST_DONE = 2'd2;

reg  [1:0]   icrc_state;
reg  [31:0]  icrc_acc;
reg  [15:0]  icrc_total;          // ICRC 覆盖总字节数
reg  [15:0]  icrc_cnt;            // 已处理字节数
reg  [5:0]   icrc_boff;           // 当前 beat 内字节偏移 (0~63)
reg  [511:0] icrc_buf;            // 当前正在 CRC 处理的 beat 数据
reg  [31:0]  icrc_received;       // 从报文末尾提取的 ICRC 值
reg          icrc_error_r;        // ICRC 不匹配标志
reg          icrc_done_r;         // ICRC 计算完成脉冲
reg          icrc_buf_last;       // icrc_buf 是否为末拍
reg  [15:0]  icrc_pkt_bytes;      // 报文总字节数
reg          icrc_engine_busy;    // ICRC 引擎忙碌(正在处理一拍数据)
reg          icrc_capture_new;    // 请求捕获新一拍数据
reg          icrc_need_next_beat; // 需要下一拍数据但尚未就绪

// =============================================================================
// 输入接口处理
// =============================================================================

// 输入就绪信号
assign axis_rx_tready = (current_state == STATE_IDLE) || 
                       (current_state == STATE_PROCESS_ACK && !ack_data_afull) || 
                       (current_state == STATE_PROCESS_RQ && !rq_data_afull) ||
                       (current_state == STATE_PROCESS_CM && cm_ready);

// 输入数据锁存
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        latched_data <= 0;
        latched_valid <= 0;
        latched_last <= 0;
        latched_keep <= 0;
        latched_error <= 0;
    end else if (axis_rx_tvalid && axis_rx_tready) begin
        latched_data <= axis_rx_tdata;
        latched_valid <= axis_rx_tvalid;
        latched_last <= axis_rx_tlast;
        latched_keep <= axis_rx_tkeep;
        latched_error <= axis_rx_tuser_err;
    end else begin
        latched_valid <= 0;
    end
end

// =============================================================================
// 报文头解析
// =============================================================================

// 以太网头解析
assign eth_dst_mac = latched_data[47:0];
assign eth_src_mac = latched_data[95:48];
assign eth_type = latched_data[111:96];

// IP头解析 (假设IP头在以太网头之后)
assign ip_src_ip = latched_data[207:176];
assign ip_dst_ip = latched_data[239:208];
assign ip_protocol = latched_data[255:248];

// UDP头解析 (假设UDP头在IP头之后)
assign udp_src_port = latched_data[271:256];
assign udp_dst_port = latched_data[287:272];
assign udp_length = latched_data[303:288];

// BTH头解析 (假设BTH头在UDP头之后)
assign bth_opcode = latched_data[311:304];
assign bth_se_mig_pad = latched_data[319:312];
assign bth_pkey = latched_data[335:320];
assign bth_reserved = latched_data[343:336];
assign bth_dqpn = latched_data[359:344];
assign bth_ackreq = latched_data[367:360];
assign bth_psn = latched_data[391:368];

// CM头解析 (在BTH头之后)
assign cm_opcode = latched_data[399:392];
assign cm_remote_qpn_int = latched_data[423:400];
assign cm_remote_pkey_int = latched_data[439:424];
assign cm_remote_sl_int = latched_data[447:440];

// AETH字段解析 (用于ACK报文)
assign aeth_syndrome = latched_data[399:392];
assign aeth_msn = latched_data[407:400];

// RETH字段解析 (用于WRITE/READ请求)
// 注意: ETH+IP+UDP+BTH+RETH 超过单个 512b 拍, 此处在 beat0 内优先取全 64b VA;
// VA 取完整 64 位, RKey 取 32 位, DMA 长度受 beat0 余量限制取 16 位 (零扩展到 32)
assign reth_va      = latched_data[471:408];           // 64-bit 虚拟地址
assign reth_rkey    = latched_data[503:472];           // 32-bit R_Key
assign reth_dma_len = {16'd0, latched_data[407:392]};  // 16-bit 长度, 零扩展到 32

// AtomicETH字段解析
assign atomic_swap = latched_data[439:376];
assign atomic_compare = latched_data[503:440];

// Immediate数据解析
assign imm_data = latched_data[503:472];

// =============================================================================
// 报文类型判断
// =============================================================================

// CM报文判断
assign is_cm_packet = (udp_dst_port == CM_UDP_PORT) || (udp_src_port == CM_UDP_PORT);

// ACK报文判断
assign is_ack_packet = (bth_opcode == OPCODE_ACK) ||
                      (bth_opcode == OPCODE_ATOMIC_ACK) ||
                      (bth_opcode == OPCODE_RDMA_READ_RESP_FIRST) ||
                      (bth_opcode == OPCODE_RDMA_READ_RESP_MIDDLE) ||
                      (bth_opcode == OPCODE_RDMA_READ_RESP_LAST) ||
                      (bth_opcode == OPCODE_RDMA_READ_RESP_ONLY);

// 含 RETH 的 WRITE 包型 (FIRST/ONLY): VA/RKey/DMALen 在 beat0~beat1 跨拍
wire is_write_with_reth_pkt = (bth_opcode == OPCODE_RDMA_WRITE_FIRST)    ||
                              (bth_opcode == OPCODE_RDMA_WRITE_ONLY)     ||
                              (bth_opcode == OPCODE_RDMA_WRITE_ONLY_IMM);

// RQ报文判断 (含多包 WRITE 全部变体)
assign is_rq_packet = (bth_opcode == OPCODE_RDMA_WRITE_FIRST)    ||
                     (bth_opcode == OPCODE_RDMA_WRITE_MIDDLE)   ||
                     (bth_opcode == OPCODE_RDMA_WRITE_LAST)     ||
                     (bth_opcode == OPCODE_RDMA_WRITE_LAST_IMM) ||
                     (bth_opcode == OPCODE_RDMA_WRITE_ONLY)     ||
                     (bth_opcode == OPCODE_RDMA_WRITE_ONLY_IMM) ||
                     (bth_opcode == OPCODE_RDMA_READ_REQUEST)   ||
                     (bth_opcode == OPCODE_SEND_ONLY)           ||
                     (bth_opcode == OPCODE_SEND_ONLY_IMM)       ||
                     (bth_opcode == OPCODE_ATOMIC);

// READ_RESP类型判断
assign is_read_resp = (bth_opcode == OPCODE_RDMA_READ_RESP_FIRST) ||
                     (bth_opcode == OPCODE_RDMA_READ_RESP_MIDDLE) ||
                     (bth_opcode == OPCODE_RDMA_READ_RESP_LAST) ||
                     (bth_opcode == OPCODE_RDMA_READ_RESP_ONLY);

// ATOMIC_ACK类型判断
assign is_atomic_ack = (bth_opcode == OPCODE_ATOMIC_ACK);

// =============================================================================
// 状态机控制
// =============================================================================

// 状态寄存器
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        current_state <= STATE_IDLE;
        bytes_processed <= 0;
        payload_length <= 0;
        packet_opcode <= 0;
        processing_ack_packet <= 0;
        processing_rq_packet <= 0;
        packet_complete <= 0;
    end else begin
        current_state <= next_state;
        
        if (current_state == STATE_IDLE && latched_valid) begin
            bytes_processed <= TOTAL_HEADER_LENGTH;
            payload_length <= udp_length - UDP_HEADER_LENGTH - BTH_HEADER_LENGTH;
            packet_opcode <= bth_opcode;
            processing_ack_packet <= is_ack_packet;
            processing_rq_packet <= is_rq_packet;
            // 在 beat0 锁存报文头字段, 供报文结束时组包(届时 latched_data 已是末拍)
            hdr_dqpn          <= bth_dqpn;
            hdr_psn           <= bth_psn;
            hdr_reth_va       <= reth_va;
            hdr_reth_rkey     <= reth_rkey;
            hdr_reth_dma_len  <= reth_dma_len;       // 暂存; beat1 覆盖为完整 32-bit
            hdr_dma_msb       <= latched_data[511:504]; // DMALen[31:24]: beat0 末字节
            rq_has_reth_r     <= is_write_with_reth_pkt;
            rq_beat1_done     <= 1'b0;
            hdr_imm_data      <= imm_data;
            hdr_aeth_syndrome <= aeth_syndrome;
            hdr_atomic_swap    <= atomic_swap;
            hdr_atomic_compare <= atomic_compare;
            packet_complete   <= latched_last; // 单拍报文 beat0 即报文结束
        end else if (latched_valid && !latched_last) begin
            bytes_processed <= bytes_processed + (C_DATA_WIDTH/8);
            packet_complete <= 0;
        end else if (latched_valid && latched_last) begin
            bytes_processed <= 0;
            packet_complete <= 1;
        end else begin
            packet_complete <= 0;
        end
    end
end

// 下一状态逻辑
always @(*) begin
    next_state = current_state;
    
    case (current_state)
        STATE_IDLE: begin
            // 拍对齐模型: beat0 含全部报文头(含 RETH), 按类型直接分流;
            // payload 从 beat1 起在 PROCESS_* 流出(已剥头), 不再经过 PARSE_HEADERS/PARSE_BTH
            if (latched_valid && !latched_last) begin
                if (is_cm_packet) begin
                    next_state = STATE_PROCESS_CM;
                end else if (is_ack_packet) begin
                    next_state = STATE_PROCESS_ACK;
                end else if (is_rq_packet) begin
                    next_state = STATE_PROCESS_RQ;
                end else begin
                    next_state = STATE_IDLE; // 未知报文类型，丢弃
                end
            end
            // latched_last: 单拍报文(READ_REQUEST/ACK 等), 头即全部, 停留 IDLE
        end
        
        STATE_PARSE_HEADERS: begin
            if (latched_valid) begin
                next_state = STATE_PARSE_BTH;
            end
        end
        
        STATE_PARSE_BTH: begin
            if (latched_valid) begin
                if (is_cm_packet) begin
                    next_state = STATE_PROCESS_CM;
                end else if (is_ack_packet) begin
                    next_state = STATE_PROCESS_ACK;
                end else if (is_rq_packet) begin
                    next_state = STATE_PROCESS_RQ;
                end else begin
                    next_state = STATE_IDLE; // 未知报文类型，丢弃
                end
            end
        end
        
        STATE_PROCESS_ACK: begin
            if (latched_last && latched_valid) begin
                next_state = STATE_IDLE;
            end else if (!latched_valid) begin
                next_state = STATE_IDLE;
            end
        end
        
        STATE_PROCESS_RQ: begin
            if (latched_last && latched_valid) begin
                next_state = STATE_IDLE;
            end else if (!latched_valid) begin
                next_state = STATE_IDLE;
            end
        end
        
        STATE_PROCESS_CM: begin
            if (latched_last && latched_valid && cm_ready) begin
                next_state = STATE_IDLE;
            end else if (!latched_valid) begin
                next_state = STATE_IDLE;
            end
        end
        
        default: begin
            next_state = STATE_IDLE;
        end
    endcase
end

// =============================================================================
// ACK信息处理
// =============================================================================

// ACK信息格式: {4b QPN, 24b PSN, 8b opcode, 1b NAK, 1b payload_vld, 16b payload_len}
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        ack_info_vld_reg <= 0;
        ack_info_data_reg <= 0;
        ack_data_vld_reg <= 0;
        ack_data_eop_reg <= 0;
        ack_data_data_reg <= 0;
    end else begin
        // ACK数据输出
        if (current_state == STATE_PROCESS_ACK && latched_valid && !ack_data_afull) begin
            ack_data_vld_reg <= 1;
            ack_data_eop_reg <= latched_last;
            
            // 提取ACK数据 (READ_RESP数据)
            if (is_read_resp) begin
                ack_data_data_reg <= latched_data[255:0]; // 实际数据
            end else begin
                ack_data_data_reg <= 0;
            end
        end else begin
            ack_data_vld_reg <= 0;
            ack_data_eop_reg <= 0;
        end
        
                // ACK信息输出（在数据包结束时输出）
                if (packet_complete && processing_ack_packet && !ack_info_afull) begin
                    ack_info_vld_reg <= 1;
                    // ACK信息格式: {14b payload_len, 1b payload_vld, 1b NAK, 8b opcode, 24b PSN, 16b QPN} = 64b
                    // 注意: 此格式需要与 proc_ack 的位域提取完全匹配.
                    // proc_ack 读取: QPN[15:0], PSN[39:16], opcode[47:40], NAK[48], pay_vld[49], pay_len[63:50]
                    // 因此拼接顺序(从左到右=高位到低位)为:
                    //   {payload_len[13:0], payload_vld, NAK, opcode, PSN[23:0], QPN[C_QPN_WIDTH-1:0]}
                    // 总宽度: 14+1+1+8+24+16 = 64 = ACK_INFO_WIDTH
                    ack_info_data_reg <= {
                        payload_length[13:0],        // [63:50] Payload长度 (14位)
                        (payload_length > 0),       // [49]    Payload有效标志
                        hdr_aeth_syndrome[7],       // [48]    NAK标志 (AETH syndrome最高位)
                        packet_opcode,              // [47:40] Opcode (8位)
                        hdr_psn[C_PSN_WIDTH-1:0],  // [39:16] PSN (24位)
                        hdr_dqpn[C_QPN_WIDTH-1:0]  // [15:0]  QPN (C_QPN_WIDTH位)
                    };
                end else begin
                    ack_info_vld_reg <= 0;
                end
    end
end

// ACK输出赋值
assign ack_info_vld = ack_info_vld_reg && output_gate;
assign ack_info_data = ack_info_data_reg;
assign ack_data_vld = ack_data_vld_reg && output_gate;
assign ack_data_eop = ack_data_eop_reg;
assign ack_data_data = ack_data_data_reg;

// =============================================================================
// RQ信息处理
// =============================================================================

// RQ信息格式: {操作码特定字段}
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        rq_info_vld_reg <= 0;
        rq_info_data_reg <= 0;
        rq_data_vld_reg <= 0;
        rq_data_eop_reg <= 0;
        rq_data_data_reg <= 0;
    end else begin
        // RQ数据输出
        if (current_state == STATE_PROCESS_RQ && latched_valid && !rq_data_afull) begin
            rq_data_vld_reg <= 1;
            rq_data_eop_reg <= latched_last;
            rq_data_data_reg <= latched_data;
            // beat1: 补充 DMALen 完整 32-bit (beat0[511:504]=MSB, beat1 依次三字节)
            // 注意 AXI 小端序: 先传字节在低位 → 字段字节序: MSB=beat0末, 次低=beat1[7:0]...
            if (rq_has_reth_r && !rq_beat1_done) begin
                hdr_reth_dma_len <= {hdr_dma_msb,
                                     latched_data[7:0],
                                     latched_data[15:8],
                                     latched_data[23:16]};
                rq_beat1_done    <= 1'b1;
            end
        end else begin
            rq_data_vld_reg <= 0;
            rq_data_eop_reg <= 0;
        end
        
        // RQ信息输出（在数据包结束时输出）
        if (packet_complete && processing_rq_packet && !rq_info_afull) begin
            rq_info_vld_reg <= 1;
            
            // 构建RQ信息头
            case (packet_opcode)
                OPCODE_RDMA_WRITE_FIRST,
                OPCODE_RDMA_WRITE_ONLY, OPCODE_RDMA_WRITE_ONLY_IMM: begin
                    // 含 RETH: VA / RKey / 总 DMA 长度
                    rq_info_data_reg <= {
                        packet_opcode,      // [191:184] 操作码
                        hdr_dqpn,           // [183:168] 目标QPN (16b)
                        hdr_psn,            // [167:144] PSN (24b)
                        hdr_reth_va,        // [143:80]  虚拟地址 (64b)
                        hdr_reth_rkey,      // [79:48]   远程键 (32b)
                        hdr_reth_dma_len,   // [47:16]   总 DMA 长度 (32b)
                        16'd0               // [15:0]    保留
                    };
                end

                OPCODE_RDMA_WRITE_MIDDLE,
                OPCODE_RDMA_WRITE_LAST,
                OPCODE_RDMA_WRITE_LAST_IMM: begin
                    // 无 RETH; dma_len = 本包 payload 长度 (UDP_len - UDP_hdr - BTH_hdr)
                    rq_info_data_reg <= {
                        packet_opcode,           // [191:184] 操作码
                        hdr_dqpn,                // [183:168] 目标QPN
                        hdr_psn,                 // [167:144] PSN
                        64'd0,                   // [143:80]  VA=0
                        32'd0,                   // [79:48]   RKey=0
                        {16'd0, payload_length}, // [47:16]   本包 payload 长度
                        16'd0                    // [15:0]    保留
                    };
                end
                
                OPCODE_RDMA_READ_REQUEST: begin
                    rq_info_data_reg <= {
                        packet_opcode,      // [191:184] 操作码
                        hdr_dqpn,           // [183:168] 目标QPN (16b)
                        hdr_psn,            // [167:144] PSN (24b)
                        hdr_reth_va,        // [143:80]  虚拟地址 (64b)
                        hdr_reth_rkey,      // [79:48]   远程键 (32b)
                        hdr_reth_dma_len,   // [47:16]   DMA长度 (32b)
                        16'd0               // [15:0]    保留
                    };
                end
                
                OPCODE_SEND_ONLY, OPCODE_SEND_ONLY_IMM: begin
                    rq_info_data_reg <= {
                        packet_opcode,      // [191:184] 操作码
                        hdr_dqpn,           // [183:168] 目标QPN (16b)
                        hdr_psn,            // [167:144] PSN (24b)
                        64'd0,              // [143:80]  SEND 无 VA
                        hdr_reth_dma_len,   // [79:48]   DMA长度 (32b)
                        ((packet_opcode == OPCODE_SEND_ONLY_IMM) ? hdr_imm_data : 32'h0), // [47:16] 立即数
                        16'd0               // [15:0]    保留
                    };
                end
                
                OPCODE_ATOMIC: begin
                    rq_info_data_reg <= {
                        packet_opcode,      // [191:184] 操作码
                        hdr_dqpn,           // [183:168] 目标QPN (16b)
                        hdr_psn,            // [167:144] PSN (24b)
                        hdr_reth_va,        // [143:80]  虚拟地址 (64b)
                        hdr_reth_rkey,      // [79:48]   远程键 (32b)
                        48'd0               // [47:0]    (swap/compare 暂不在此格式承载)
                    };
                end
                
                default: begin
                    rq_info_data_reg <= 0;
                end
            endcase
        end else begin
            rq_info_vld_reg <= 0;
        end
    end
end

// RQ输出赋值
assign rq_pkt_has_reth    = rq_has_reth_r; // STATE_PROCESS_RQ 期间全程有效
assign rq_atomic_swap    = hdr_atomic_swap;
assign rq_atomic_compare = hdr_atomic_compare;
assign rq_info_vld = rq_info_vld_reg && output_gate;
assign rq_info_data = rq_info_data_reg;
assign rq_data_vld = rq_data_vld_reg && output_gate;
assign rq_data_eop = rq_data_eop_reg;
assign rq_data_data = rq_data_data_reg;

// =============================================================================
// CM信息处理
// =============================================================================

// CM信息格式: {操作码[7:0], 远程QPN[23:0], 远程P_Key[15:0], 远程SL[7:0], 保留[71:0]}
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        cm_valid_reg <= 0;
        cm_info_reg <= 0;
        cm_remote_qpn_reg <= 0;
        cm_remote_pkey_reg <= 0;
        cm_remote_sl_reg <= 0;
        cm_local_mac_reg <= 0;
        cm_remote_mac_reg <= 0;
        cm_local_ip_reg <= 0;
        cm_remote_ip_reg <= 0;
        cm_local_port_reg <= 0;
        cm_remote_port_reg <= 0;
    end else if (current_state == STATE_PROCESS_CM) begin
        if (latched_valid) begin
            // 构建CM信息
            cm_info_reg <= {
                cm_opcode,              // CM操作码
                cm_remote_qpn_int,      // 远程QPN
                cm_remote_pkey_int,     // 远程P_Key
                cm_remote_sl_int,       // 远程SL
                72'd0                   // 保留字段
            };
            
            // 提取网络地址信息
            cm_remote_qpn_reg <= cm_remote_qpn_int;
            cm_remote_pkey_reg <= cm_remote_pkey_int;
            cm_remote_sl_reg <= cm_remote_sl_int;
            
            // 远程端点信息
            cm_remote_mac_reg <= eth_src_mac;    // 源MAC地址
            cm_remote_ip_reg <= ip_src_ip;       // 源IP地址
            cm_remote_port_reg <= udp_src_port;  // 源端口号
            
            // 本地端点信息
            cm_local_mac_reg <= eth_dst_mac;     // 目的MAC地址
            cm_local_ip_reg <= ip_dst_ip;        // 目的IP地址
            cm_local_port_reg <= udp_dst_port;   // 目的端口号
            
            cm_valid_reg <= 1;
        end
    end else begin
        cm_valid_reg <= 0;
    end
end

// CM输出赋值
assign cm_valid = cm_valid_reg;
assign cm_info = cm_info_reg;
assign cm_remote_qpn = cm_remote_qpn_reg;
assign cm_remote_pkey = cm_remote_pkey_reg;
assign cm_remote_sl = cm_remote_sl_reg;
assign cm_local_mac = cm_local_mac_reg;
assign cm_remote_mac = cm_remote_mac_reg;
assign cm_local_ip = cm_local_ip_reg;
assign cm_remote_ip = cm_remote_ip_reg;
assign cm_local_port = cm_local_port_reg;
assign cm_remote_port = cm_remote_port_reg;

// =============================================================================
// ICRC 逐字节 LFSR 组合函数 (多项式 0xEDB88320, 反射, 初值全1)
//   db_val: 当前字节原值
//   db_off: 该字节在 ICRC 覆盖范围内的字节偏移 (0 = IP 首字节)
//   变体掩码: byte_off==10→IP checksum MSB, 11→IP checksum LSB,
//             18→UDP checksum MSB, 19→UDP checksum LSB,
//             22→BTH Resv8a (FECN/BECN/Resv6), 均替换为 0xFF
// =============================================================================
function [31:0] icrc_byte_step;
    input [31:0] crc_in;
    input [7:0]  db_val;
    input [15:0] db_off;
    reg [31:0]   c;
    reg [7:0]    db;
    integer      b;
    begin
        // 变体字段掩码: 替换为全1
        if (db_off == 16'd10 || db_off == 16'd11 ||
            db_off == 16'd18 || db_off == 16'd19 ||
            db_off == 16'd22)
            db = 8'hFF;
        else
            db = db_val;
        c = crc_in ^ {24'd0, db};
        for (b = 0; b < 8; b = b + 1) begin
            if (c[0])
                c = (c >> 1) ^ 32'hEDB88320;
            else
                c = (c >> 1);
        end
        icrc_byte_step = c;
    end
endfunction

// =============================================================================
// ICRC 引擎时序逻辑 (按拍处理, 每拍处理 icrc_buf 中的全部有效字节)
//   变体字段仅在 beat0 中出现; 通过 icrc_cnt 跟踪全局偏移
// =============================================================================
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        icrc_state       <= ICRC_ST_IDLE;
        icrc_acc         <= 32'hFFFFFFFF;
        icrc_total       <= 16'd0;
        icrc_cnt         <= 16'd0;
        icrc_boff        <= 6'd0;
        icrc_buf         <= 512'd0;
        icrc_received    <= 32'd0;
        icrc_error_r     <= 1'b0;
        icrc_done_r      <= 1'b0;
        icrc_buf_last    <= 1'b0;
        icrc_pkt_bytes   <= 16'd0;
        icrc_engine_busy <= 1'b0;
        icrc_capture_new <= 1'b0;
        icrc_need_next_beat <= 1'b0;
    end else begin
        icrc_done_r      <= 1'b0;  // 脉冲
        icrc_capture_new <= 1'b0;
        icrc_need_next_beat <= 1'b0;

        case (icrc_state)
            ICRC_ST_IDLE: begin
                // beat0 到达且非 CM 包时启动 ICRC 引擎
                if (current_state == STATE_IDLE && latched_valid &&
                    !is_cm_packet) begin
                    // ICRC 覆盖总字节数 = IP 总长度 (IP 头起算)
                    icrc_total <= latched_data[159:144];  // IP Total Length
                    icrc_cnt   <= 16'd0;
                    icrc_acc   <= 32'hFFFFFFFF;
                    icrc_state <= ICRC_ST_CALC;
                    icrc_capture_new <= 1'b1;
                    icrc_engine_busy <= 1'b1;
                end
            end

            ICRC_ST_CALC: begin
                // 捕获新一拍数据
                if (latched_valid && !icrc_engine_busy) begin
                    icrc_buf         <= latched_data;
                    icrc_buf_last    <= latched_last;
                    icrc_engine_busy <= 1'b1;
                    icrc_boff        <= 6'd0;
                end

                // 逐字节处理 icrc_buf 中的有效数据
                if (icrc_engine_busy) begin
                    // 确定本拍有效字节数: 末拍按 IP Total Length 截断, 否则满 64 字节
                    if (icrc_buf_last) begin
                        // 本拍有效字节 = icrc_total - icrc_cnt (包含末尾 ICRC 4B)
                        if (icrc_cnt < icrc_total) begin
                            icrc_acc  <= icrc_byte_step(icrc_acc,
                                            icrc_buf[icrc_boff*8 +: 8],
                                            icrc_cnt);
                            icrc_cnt  <= icrc_cnt + 1'b1;
                            icrc_boff <= icrc_boff + 1'b1;
                        end else begin
                            // 本拍全部处理完毕
                            icrc_engine_busy <= 1'b0;
                            if (icrc_total >= 16'd4) begin
                                icrc_received <= icrc_buf[(icrc_total - 1)*8 -: 32];
                            end
                            icrc_state     <= ICRC_ST_DONE;
                        end
                    end else begin
                        // 非末拍: 处理满 64 字节
                        if (icrc_boff < 6'd63) begin
                            icrc_acc  <= icrc_byte_step(icrc_acc,
                                            icrc_buf[icrc_boff*8 +: 8],
                                            icrc_cnt);
                            icrc_cnt  <= icrc_cnt + 1'b1;
                            icrc_boff <= icrc_boff + 1'b1;
                        end else begin
                            // 最后一字节
                            icrc_acc  <= icrc_byte_step(icrc_acc,
                                            icrc_buf[63*8 +: 8],
                                            icrc_cnt);
                            icrc_cnt  <= icrc_cnt + 1'b1;
                            icrc_engine_busy <= 1'b0;
                            // 如果下一拍数据未到达, 标记等待
                            if (!latched_valid)
                                icrc_need_next_beat <= 1'b1;
                        end
                    end
                end
            end

            ICRC_ST_DONE: begin
                // 取反后与报文 ICRC 比较
                if (~icrc_acc == icrc_received)
                    icrc_error_r <= 1'b0;
                else
                    icrc_error_r <= 1'b1;
                icrc_done_r      <= 1'b1;
                icrc_engine_busy <= 1'b0;
                icrc_state       <= ICRC_ST_IDLE;
            end

            default: begin
                icrc_state <= ICRC_ST_IDLE;
            end
        endcase
    end
end

// ICRC 验证通过标志: ICRC 未使能(CM包) 或 (已完成计算且无错误)
// icrc_pass_latched: 锁存版本, 通过后保持到下一包开始
wire icrc_pass = is_cm_packet || (icrc_done_r && !icrc_error_r);
reg  icrc_pass_latched;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        icrc_pass_latched <= 1'b0;
    end else if (current_state == STATE_IDLE && latched_valid) begin
        // 新包开始, 清除锁存
        icrc_pass_latched <= 1'b0;
    end else if (icrc_pass) begin
        icrc_pass_latched <= 1'b1;
    end
end

// 最终输出门控: CM包直接放行, 否则需 ICRC 验证通过
wire output_gate = is_cm_packet || icrc_pass_latched;

// =============================================================================
// 错误处理
// =============================================================================

// 报文错误检测
wire packet_error = latched_error || 
                   (eth_type != 16'h0800) ||  // 不是IPv4
                   (ip_protocol != 8'h11) ||  // 不是UDP
                   (!is_ack_packet && !is_rq_packet && !is_cm_packet); // 未知RDMA操作码

// =============================================================================
// 状态输出
// =============================================================================

reg [31:0] status_reg;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        status_reg <= 0;
    end else begin
        status_reg <= {
            // FIX: 状态宽度由 5-bit 更新为 6-bit
            6'(current_state),
            1'(is_cm_packet),
            1'(is_ack_packet),
            1'(is_rq_packet),
            1'(packet_error),
            1'(latched_error),
            8'(bytes_processed[7:0]),
            14'(0)
        };
    end
end

assign parser_status = status_reg;

endmodule