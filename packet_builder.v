// =============================================================================
// packet_builder.v
// 功能：构建RoCEv2报文，封装MAC+IP+UDP+RDMA报文
// 特性：
//   - 支持所有RDMA操作类型（SEND, WRITE, READ, ATOMIC）
//   - 通过QPN查询网络信息（目的MAC、IP等）
//   - 从内存读取数据构建报文Payload
//   - 流水线 LFSR 计算 ICRC (多周期, 1字节/周期, 打断组合环路)
// =============================================================================

module packet_builder #(
    parameter C_DATA_WIDTH    = 512,   // 数据总线宽度
    parameter C_ADDR_WIDTH    = 48,    // 地址总线宽度
    parameter C_QPN_WIDTH     = 16,    // QP数量位宽
    parameter C_PSN_WIDTH     = 24,    // PSN序列号位宽
    parameter NET_INFO_WIDTH  = 192    // 网络信息位宽 (6 * 32)
)(
    // 时钟和复位
    input wire                         clk,
    input wire                         rst_n,
    
    // ----------------------------------
    // 输入接口：来自pkt_send的报文请求
    // ----------------------------------
    input wire [C_QPN_WIDTH-1:0]       pkt_qpn,
    input wire [C_PSN_WIDTH-1:0]       pkt_psn,
    input wire [C_DATA_WIDTH-1:0]     pkt_value,  // WQE信息
    input wire                         pkt_valid,
    output wire                        pkt_ready,

    // ----------------------------------
    // 输入接口：来自 responder 的 ACK/NAK 请求 (直接构造 BTH+AETH)
    // ----------------------------------
    input wire [C_QPN_WIDTH-1:0]       ack_qpn,
    input wire [C_PSN_WIDTH-1:0]       ack_psn,
    input wire [7:0]                   ack_syndrome,  // 0=ACK, 非0=NAK syndrome
    input wire [23:0]                  ack_msn,       // ACK Message Sequence Number
    input wire                         ack_valid,
    output wire                        ack_ready,
    
    // ----------------------------------
    // 网络信息查询接口
    // ----------------------------------
    output wire [C_QPN_WIDTH-1:0]      net_info_qpn,
    input wire [NET_INFO_WIDTH-1:0]   net_info_data, // {dmac[47:0], smac[47:0], dip[31:0], sip[31:0], dport[15:0], sport[15:0]}
    
    // ----------------------------------
    // 内存读取接口
    // ----------------------------------
    output wire                        mm_rd_en,
    output wire [C_ADDR_WIDTH-1:0]     mm_rd_addr,
    input wire [C_DATA_WIDTH-1:0]      mm_rd_data,
    input wire                         mm_rd_valid,
    
    // ----------------------------------
    // 输出接口：到网络TX
    // ----------------------------------
    output wire [C_DATA_WIDTH-1:0]     axis_tx_tdata,
    output wire                        axis_tx_tvalid,
    output wire                        axis_tx_tlast,
    output wire [C_DATA_WIDTH/8-1:0]  axis_tx_tkeep,
    input wire                         axis_tx_tready,
    
    // ----------------------------------
    // 状态和控制
    // ----------------------------------
    input wire [31:0]                  reg_control,
    output wire [31:0]                 builder_status
);

// =============================================================================
// 内部参数定义
// =============================================================================

// 操作码定义 (IBTA RC service type 标准, 与 pkt_send 保持一致)
// SEND 系列
localparam OPCODE_SEND_FIRST          = 8'h00;
localparam OPCODE_SEND_MIDDLE         = 8'h01;
localparam OPCODE_SEND_LAST           = 8'h02;
localparam OPCODE_SEND_ONLY           = 8'h04;
localparam OPCODE_SEND_ONLY_IMM       = 8'h05;
// WRITE 系列
localparam OPCODE_WRITE_FIRST         = 8'h06;
localparam OPCODE_WRITE_MIDDLE        = 8'h07;
localparam OPCODE_WRITE_LAST          = 8'h08;
localparam OPCODE_WRITE_LAST_IMM      = 8'h09;
localparam OPCODE_WRITE_ONLY          = 8'h0A;
localparam OPCODE_WRITE_ONLY_IMM      = 8'h0B;
// READ
localparam OPCODE_READ_REQUEST        = 8'h0C;
// ATOMIC
localparam OPCODE_ATOMIC              = 8'h13;
// ACK
localparam OPCODE_ACK                 = 8'h11;  // RC Acknowledge (BTH+AETH)

// 辅助判断: 需要 RETH 头的包型 (WRITE_FIRST/ONLY + READ_REQUEST)
wire needs_reth = (opcode == OPCODE_WRITE_FIRST)  ||
                  (opcode == OPCODE_WRITE_ONLY)   ||
                  (opcode == OPCODE_WRITE_ONLY_IMM) ||
                  (opcode == OPCODE_READ_REQUEST);

// 辅助判断: 需要 payload 的包型 (WRITE 全系列 + SEND 全系列, 且 length > 0)
wire needs_payload = (opcode == OPCODE_WRITE_FIRST)  ||
                     (opcode == OPCODE_WRITE_MIDDLE) ||
                     (opcode == OPCODE_WRITE_LAST)   ||
                     (opcode == OPCODE_WRITE_LAST_IMM) ||
                     (opcode == OPCODE_WRITE_ONLY)   ||
                     (opcode == OPCODE_WRITE_ONLY_IMM) ||
                     (opcode == OPCODE_SEND_FIRST)  ||
                     (opcode == OPCODE_SEND_MIDDLE) ||
                     (opcode == OPCODE_SEND_LAST)   ||
                     (opcode == OPCODE_SEND_ONLY)   ||
                     (opcode == OPCODE_SEND_ONLY_IMM);

localparam ACK_IP_TOTAL_LEN          = 16'd48; // IP(20)+UDP(8)+BTH(12)+AETH(4)+ICRC(4)
localparam ACK_UDP_LEN               = 16'd28; // UDP(8)+BTH(12)+AETH(4)+ICRC(4)
// TX WQE 路径各操作码头部开销 (字节, 含 ICRC 4B)
localparam WRITE_IP_OH = 16'd60; // 20+8+12+16+4
localparam WRITE_UDP_OH= 16'd40; // 8+12+16+4
localparam SEND_IP_OH  = 16'd44; // 20+8+12+4
localparam SEND_UDP_OH = 16'd24; // 8+12+4

// 状态机状态定义
localparam STATE_IDLE                 = 4'b0001;
localparam STATE_QUERY_NET_INFO      = 4'b0010;
localparam STATE_WAIT_NET_INFO       = 4'b0011;  // 等待 net_info BRAM 读延迟(1拍)
localparam STATE_WAIT_CRC            = 4'b0101;  // 等待流水线 CRC 计算完成
localparam STATE_READ_MEM            = 4'b0100;
localparam STATE_BUILD_HEADERS       = 4'b1000;
localparam STATE_SEND_HEADER         = 4'b1001;  // 专用于发送 Header 拍
localparam STATE_SEND_PAYLOAD        = 4'b1010;  // 专用于发送 Payload 拍

// BTH头字段偏移
localparam BTH_OPCODE_OFFSET         = 0;
localparam BTH_SE_OFFSET             = 1;
localparam BTH_MIGREQ_OFFSET         = 1;
localparam BTH_PADCNT_OFFSET         = 2;
localparam BTH_TVER_OFFSET           = 2;
localparam BTH_PKEY_OFFSET           = 4;
localparam BTH_RESV_OFFSET           = 6;
localparam BTH_DQPN_OFFSET           = 8;
localparam BTH_AckReq_OFFSET         = 10;
localparam BTH_PSN_OFFSET            = 12;

// =============================================================================
// 内部信号声明
// =============================================================================

// 状态机信号
reg [3:0] current_state;
reg [3:0] next_state;

// 输入锁存
reg [C_QPN_WIDTH-1:0]    latched_qpn;
reg [C_PSN_WIDTH-1:0]    latched_psn;
reg [C_DATA_WIDTH-1:0]   latched_value;
reg [7:0]                latched_syndrome;
reg [23:0]               latched_msn;     // ACK MSN
reg                      is_ack_pkt;       // 1=当前处理的是 responder ACK/NAK

// 网络信息锁存
reg [47:0] dst_mac;
reg [47:0] src_mac;
reg [31:0] dst_ip;
reg [31:0] src_ip;
reg [15:0] dst_port;
reg [15:0] src_port;

// WQE解析信号
wire [7:0]  opcode;
wire [C_ADDR_WIDTH-1:0] local_addr;
wire [31:0] length;
wire [31:0] rkey;
wire [31:0] atomic_data;

assign opcode = latched_value[7:0];
assign local_addr = latched_value[C_ADDR_WIDTH+7:8];
assign length = latched_value[C_ADDR_WIDTH+39:C_ADDR_WIDTH+8];
assign rkey = latched_value[C_ADDR_WIDTH+71:C_ADDR_WIDTH+40];
assign atomic_data = latched_value[103:72];

// 内存读取控制
reg mem_read_active;
reg [C_ADDR_WIDTH-1:0] current_rd_addr;
reg [31:0] bytes_remaining;
reg [9:0] mem_read_count;
reg [9:0] payload_beats_sent;   // 已发送的 payload 节拍数

// 报文构建信号
reg [C_DATA_WIDTH-1:0] packet_data;
reg packet_valid;
reg packet_last;
reg [C_DATA_WIDTH/8-1:0] packet_keep;

// =============================================================================
// 状态机控制
// =============================================================================

// 状态寄存器
always @(posedge clk or negedge rst_n) begin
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
            if ((pkt_valid && pkt_ready) || (ack_valid && ack_ready)) begin
                next_state = STATE_QUERY_NET_INFO;
            end
        end
        
        STATE_QUERY_NET_INFO: begin
            next_state = STATE_WAIT_NET_INFO;
        end
        
        STATE_WAIT_NET_INFO: begin
            // 旁路(<48B): 组合CRC同拍完成, 直通HEADERS或READ_MEM
            // 非旁路: 直接进入READ_MEM, 与流水线CRC并行计算
            if (is_ack_pkt || !needs_payload || length == 0) begin
                next_state = STATE_BUILD_HEADERS;
            end else begin
                next_state = STATE_READ_MEM;
            end
        end
        
        STATE_READ_MEM: begin
            // 内存读取与CRC计算并行; 两者均完成后才进入报文构建
            //   crc_bypass_latched 在 STATE_WAIT_NET_INFO 拍已锁存(旁路包);
            //   crc_done_r(流水线) 或 crc_bypass_latched(旁路) 任一成立则CRC就绪
            if (bytes_remaining == 0 && crc_complete_r) begin
                next_state = STATE_BUILD_HEADERS;
            end
        end
        
        STATE_BUILD_HEADERS: begin
            next_state = STATE_SEND_HEADER;
        end
        
        STATE_SEND_HEADER: begin
            if (axis_tx_tvalid && axis_tx_tready) begin
                if (is_ack_pkt || !needs_payload || length == 0) begin
                    next_state = STATE_IDLE;
                end else begin
                    next_state = STATE_SEND_PAYLOAD;
                end
            end
        end
        
        STATE_SEND_PAYLOAD: begin
            if (axis_tx_tvalid && axis_tx_tready && axis_tx_tlast) begin
                next_state = STATE_IDLE;
            end
        end
        
        default: begin
            next_state = STATE_IDLE;
        end
    endcase
end

// =============================================================================
// 输入锁存和网络信息查询
// =============================================================================

// 输入锁存 (normal pkt 优先, 否则锁存 responder ACK 请求)
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        latched_qpn <= 0;
        latched_psn <= 0;
        latched_value <= 0;
        latched_syndrome <= 0;
        latched_msn <= 0;
        is_ack_pkt <= 0;
    end else if (current_state == STATE_IDLE) begin
        if (pkt_valid && pkt_ready) begin
            latched_qpn <= pkt_qpn;
            latched_psn <= pkt_psn;
            latched_value <= pkt_value;
            is_ack_pkt <= 1'b0;
        end else if (ack_valid && ack_ready) begin
            latched_qpn <= ack_qpn;
            latched_psn <= ack_psn;
            latched_syndrome <= ack_syndrome;
            latched_msn <= ack_msn;
            is_ack_pkt <= 1'b1;
        end
    end
end

// 网络信息查询
assign net_info_qpn = latched_qpn;

// 网络信息解析和锁存
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        dst_mac <= 0;
        src_mac <= 0;
        dst_ip <= 0;
        src_ip <= 0;
        dst_port <= 0;
        src_port <= 0;
    end else if (current_state == STATE_WAIT_NET_INFO) begin
        dst_mac <= net_info_data[191:144];
        src_mac <= net_info_data[143:96];
        dst_ip <= net_info_data[95:64];
        src_ip <= net_info_data[63:32];
        dst_port <= 16'd4791;              // RoCEv2 固定目的端口
        src_port <= net_info_data[15:0];
    end
end

// =============================================================================
// 内存读取控制
// =============================================================================

// 内存读取使能
assign mm_rd_en = (current_state == STATE_READ_MEM) && (bytes_remaining > 0);
assign mm_rd_addr = current_rd_addr;

// 内存读取控制逻辑
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        current_rd_addr <= 0;
        bytes_remaining <= 0;
        mem_read_count <= 0;
        mem_read_active <= 0;
    end else begin
        case (current_state)
            STATE_WAIT_NET_INFO: begin
                // 旁路或非旁路: 均在进入 STATE_READ_MEM 前初始化内存读取 (与 CRC 并行)
                if (needs_payload && length > 0) begin
                    current_rd_addr <= local_addr;
                    bytes_remaining <= length;
                    mem_read_count <= 0;
                    mem_read_active <= 1;
                end else begin
                    mem_read_active <= 0;
                end
            end
            
            STATE_READ_MEM: begin
                if (mm_rd_en && mm_rd_valid) begin
                    current_rd_addr <= current_rd_addr + (C_DATA_WIDTH/8);
                    bytes_remaining <= bytes_remaining - (C_DATA_WIDTH/8);
                    mem_read_count <= mem_read_count + 1;
                    
                    if (bytes_remaining <= (C_DATA_WIDTH/8)) begin
                        mem_read_active <= 0;
                    end
                end
            end
            
            default: begin
                mem_read_active <= 0;
            end
        endcase
    end
end

// =============================================================================
// 报文头构建函数
// =============================================================================

// 以太网头构建
function [111:0] build_eth_header;
    input [47:0] dst_mac;
    input [47:0] src_mac;
    input [15:0] eth_type;
    begin
        build_eth_header = {dst_mac, src_mac, eth_type};
    end
endfunction

// IPv4头构建 (Header Checksum: 对10个16-bit字做反码求和后取反, 单次折叠进位)
function [159:0] build_ip_header;
    input [31:0] src_ip;
    input [31:0] dst_ip;
    input [15:0] total_length;
    input [7:0]  protocol;
    reg  [31:0]  csum;
    reg  [15:0]  checksum;
    begin
        csum = {16'd0, 16'h4500}           // ver=4, ihl=5, tos=0
             + {16'd0, total_length}        // total length
             + {16'd0, 16'h4000}           // flags=010, frag_off=0
             + {16'd0, {8'h40, protocol}}  // TTL=64, protocol
             + {16'd0, src_ip[31:16]}      // src IP [31:16]
             + {16'd0, src_ip[15:0]}       // src IP [15:0]
             + {16'd0, dst_ip[31:16]}      // dst IP [31:16]
             + {16'd0, dst_ip[15:0]};      // dst IP [15:0]
        // 折叠进位: 8项最大和=0x7FFF8, csum[31:16]<=7, 一次折叠不再溢出
        csum[15:0] = csum[15:0] + csum[31:16];
        checksum = ~csum[15:0];
        build_ip_header = {
            4'h4,         // Version
            4'h5,         // IHL
            8'h00,        // DSCP/ECN
            total_length, // Total Length
            16'h0000,     // Identification
            16'h4000,     // Flags/Fragment Offset
            8'h40,        // TTL
            protocol,     // Protocol
            checksum,     // Header Checksum
            src_ip,       // Source IP
            dst_ip        // Destination IP
        };
    end
endfunction

// UDP头构建
function [63:0] build_udp_header;
    input [15:0] src_port;
    input [15:0] dst_port;
    input [15:0] length;
    begin
        build_udp_header = {
            src_port,    // Source Port
            dst_port,    // Destination Port
            length,      // Length
            16'h0000     // Checksum (先置0)
        };
    end
endfunction

// BTH头构建
function [95:0] build_bth_header;
    input [7:0] opcode;
    input [C_PSN_WIDTH-1:0] psn;
    input [C_QPN_WIDTH-1:0] dqpn;
    input [15:0] pkey;
    begin
        build_bth_header = {
            opcode,      // Opcode
            8'h00,       // SE, MigReq, PadCnt, Tver
            pkey,        // PKey
            8'h00,       // Resv8a (FECN/BECN/Resv6) - ICRC 镜像置全1
            8'h00,       // DestQP[23:16] (C_QPN_WIDTH=16, 高8位补0)
            dqpn,        // DestQP[15:0]
            8'h00,       // AckReq, Resv7
            psn          // PSN
        };
    end
endfunction

// RETH头构建 (用于READ和WRITE)
function [127:0] build_reth_header;
    input [C_ADDR_WIDTH-1:0] va;
    input [31:0] rkey;
    input [31:0] dma_len;
    begin
        build_reth_header = {
            va,          // Virtual Address
            rkey,        // Remote Key
            dma_len      // DMA Length
        };
    end
endfunction

// AtomicETH头构建 (用于ATOMIC操作)
function [255:0] build_atomiceth_header;
    input [C_ADDR_WIDTH-1:0] va;
    input [31:0] rkey;
    input [63:0] swap;
    input [63:0] compare;
    begin
        build_atomiceth_header = {
            va,          // Virtual Address
            rkey,        // Remote Key
            swap,        // Swap Data
            compare      // Compare Data
        };
    end
endfunction

// AETH头构建 (用于 ACK/NAK, 4字节: syndrome[7:0] + MSN[23:0])
function [31:0] build_aeth_header;
    input [7:0]  syndrome;
    input [23:0] msn;
    begin
        build_aeth_header = {syndrome, msn};
    end
endfunction

// =============================================================================
// ICRC 流水线 LFSR 引擎 (多周期, 1字节/周期, 替代原组合逻辑函数)
//   多项式 0xEDB88320, 反射, LSB 优先, 初值全1, 输出取反
//   流水级数 = n_bytes (最大 80 级 for ATOMIC, 即需 80 个周期完成计算)
//   插入 always @(posedge clk) 中的寄存器:
//     crc_state[1:0], crc_byte_idx[6:0], crc_acc[31:0],
//     crc_result_r[31:0], crc_done_r, crc_nbytes_r[6:0],
//     crc_image_r[639:0] — 共 718 个 FF
//   主 FSM 在 STATE_QUERY_NET_INFO→STATE_WAIT_NET_INFO 期间启动;
//   STATE_WAIT_CRC 等待 crc_done_r 拉高后再进入后续状态.
//
//   小包快速旁路: 当 ICRC 镜像 ≤ CRC_BYPASS_THRESH 字节时,
//   用组合逻辑 CRC 函数在同一拍内完成计算, 直接跳过 STATE_WAIT_CRC.
//   典型收益: ACK(52B) 节省 52 cycle, SEND_ONLY(48B) 节省 48 cycle.
// =============================================================================

// 旁路阈值: ≤52 字节时使用组合逻辑(ACK=52B/SEND=48B); WRITE(62B)/ATOMIC(80B) 走流水线
localparam CRC_BYPASS_THRESH = 7'd52;

// ---- ICRC 组合逻辑函数 (用于小包旁路, 不超过 CRC_BYPASS_THRESH 字节) ----
function [31:0] icrc_comb;
    input [415:0] image;       // 最多 52 字节 = 416 bits
    input [6:0]   nbytes;
    reg [31:0]    crc;
    reg [7:0]     db;
    integer       byte_i, bit_j;
    begin
        crc = 32'hFFFFFFFF;
        for (byte_i = 0; byte_i < nbytes; byte_i = byte_i + 1) begin
            db = image[(nbytes - 1 - byte_i) * 8 +: 8];
            crc = crc ^ {24'd0, db};
            for (bit_j = 0; bit_j < 8; bit_j = bit_j + 1) begin
                if (crc[0])
                    crc = (crc >> 1) ^ 32'hEDB88320;
                else
                    crc = (crc >> 1);
            end
        end
        icrc_comb = ~crc;
    end
endfunction

// 旁路判定: ≤48 字节时使用组合逻辑(ACK/SEND 路径); WRITE(62B)/ATOMIC(80B) 走流水线
wire crc_bypass_en = (crc_start_nbytes <= CRC_BYPASS_THRESH);

// 组合 CRC 结果 (旁路路径, 在 STATE_WAIT_NET_INFO 拍计算, 延迟 0)
wire [31:0] crc_bypass_val = icrc_comb(crc_start_image[415:0], crc_start_nbytes);

// 最终使用的 ICRC: 旁路时用组合结果, 否则用流水线结果
wire [31:0] icrc_final = (crc_bypass_en && (current_state == STATE_WAIT_NET_INFO)) ?
                          crc_bypass_val : crc_result_r;

// 旁路完成脉冲 — 仅在 STATE_WAIT_NET_INFO 拍、且有 payload 时使用
wire crc_bypass_done = (current_state == STATE_WAIT_NET_INFO) && crc_bypass_en && needs_payload && (length > 0);

// 旁路完成锁存: 维持到 STATE_READ_MEM 结束; 非旁路包保持 0
reg crc_bypass_latched;
always @(posedge clk or negedge rst_n) begin
    if (!rst_n)
        crc_bypass_latched <= 1'b0;
    else if (crc_bypass_done)
        crc_bypass_latched <= 1'b1;
    else if (current_state == STATE_IDLE)
        crc_bypass_latched <= 1'b0;
end

// 统一 CRC 完成: crc_done_r (流水线) | crc_bypass_latched (旁路锁存)
wire crc_complete_r = crc_done_r || crc_bypass_latched;

localparam CRC_ST_IDLE = 2'd0;
localparam CRC_ST_RUN  = 2'd1;
localparam CRC_ST_DONE = 2'd2;

reg [1:0]   crc_state;
reg [6:0]   crc_byte_idx;
reg [31:0]  crc_acc;
reg [31:0]  crc_result_r;
reg         crc_done_r;
reg [6:0]   crc_nbytes_r;
reg [639:0] crc_image_r;

// ---- ICRC 镜像构建 ----
// ACK 各层头 (真实值) 与 ICRC 计算镜像 (variant 掩码)
wire [159:0] ack_ip_hdr   = build_ip_header(src_ip, dst_ip, ACK_IP_TOTAL_LEN, 8'h11);
wire [63:0]  ack_udp_hdr  = build_udp_header(src_port, dst_port, ACK_UDP_LEN);
wire [95:0]  ack_bth_hdr  = build_bth_header(OPCODE_ACK, latched_psn, latched_qpn, 16'hFFFF);
wire [31:0]  ack_aeth_hdr = build_aeth_header(latched_syndrome, latched_msn);

wire [159:0] ack_ip_mask  = {ack_ip_hdr[159:152], 8'hFF,
                             ack_ip_hdr[143:96],
                             8'hFF,
                             ack_ip_hdr[87:80],
                             16'hFFFF,
                             ack_ip_hdr[63:0]};
wire [63:0]  ack_udp_mask = {ack_udp_hdr[63:16], 16'hFFFF};
wire [95:0]  ack_bth_mask = {ack_bth_hdr[95:64], 8'hFF, ack_bth_hdr[55:0]};
wire [415:0] ack_icrc_image = {64'hFFFFFFFFFFFFFFFF, ack_ip_mask, ack_udp_mask, ack_bth_mask, ack_aeth_hdr};

// 非 ACK 包 ICRC 镜像
wire [159:0] nonack_ip_hdr   = build_ip_header(src_ip, dst_ip,
    needs_reth || opcode == OPCODE_ATOMIC ?
        (WRITE_IP_OH + length[15:0]) :
        (SEND_IP_OH  + length[15:0]), 8'h11);
wire [63:0]  nonack_udp_hdr  = build_udp_header(src_port, dst_port,
    needs_reth || opcode == OPCODE_ATOMIC ?
        (WRITE_UDP_OH + length[15:0]) :
        (SEND_UDP_OH  + length[15:0]));
wire [95:0]  nonack_bth_hdr  = build_bth_header(opcode, latched_psn, latched_qpn, 16'hFFFF);

wire [159:0] nonack_ip_mask  = {nonack_ip_hdr[159:152], 8'hFF,
                                nonack_ip_hdr[143:96],
                                8'hFF,
                                nonack_ip_hdr[87:80],
                                16'hFFFF,
                                nonack_ip_hdr[63:0]};
wire [63:0]  nonack_udp_mask = {nonack_udp_hdr[63:16], 16'hFFFF};
wire [95:0]  nonack_bth_mask = {nonack_bth_hdr[95:64], 8'hFF, nonack_bth_hdr[55:0]};

// 按包类型组包完整镜像 (80B 对齐)
wire [383:0] send_icrc_image  = {64'hFFFFFFFFFFFFFFFF, nonack_ip_mask, nonack_udp_mask, nonack_bth_mask};
wire [111:0] write_reth_hdr   = build_reth_header(local_addr, rkey, length);
wire [495:0] write_icrc_image = {64'hFFFFFFFFFFFFFFFF, nonack_ip_mask, nonack_udp_mask, nonack_bth_mask, write_reth_hdr};
wire [255:0] atomic_eth_hdr   = build_atomiceth_header(local_addr, rkey, atomic_data, 64'h0);
wire [639:0] atomic_icrc_image= {64'hFFFFFFFFFFFFFFFF, nonack_ip_mask, nonack_udp_mask, nonack_bth_mask, atomic_eth_hdr};

// ---- 流水线启动控制 ----
// 镜像选择信号 (在 STATE_QUERY_NET_INFO 进入前已由组合逻辑稳定)
wire [6:0]   crc_start_nbytes = is_ack_pkt ? 7'd52 :
                                (opcode == OPCODE_ATOMIC) ? 7'd80 :
                                needs_reth ? 7'd62 : 7'd48;

wire [639:0] crc_start_image  = is_ack_pkt          ? {224'd0, ack_icrc_image}  :
                                (opcode == OPCODE_ATOMIC) ? atomic_icrc_image   :
                                needs_reth           ? {144'd0, write_icrc_image} :
                                                       {256'd0, send_icrc_image};

// ---- 流水线 CRC 引擎 ----
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        crc_state    <= CRC_ST_IDLE;
        crc_byte_idx <= 7'd0;
        crc_acc      <= 32'hFFFFFFFF;
        crc_result_r <= 32'd0;
        crc_done_r   <= 1'b0;
        crc_nbytes_r <= 7'd0;
        crc_image_r  <= 640'd0;
    end else begin
        crc_done_r <= 1'b0;  // 脉冲
        case (crc_state)
            CRC_ST_IDLE: begin
                if (current_state == STATE_QUERY_NET_INFO) begin
                    crc_state    <= CRC_ST_RUN;
                    crc_byte_idx <= 7'd0;
                    crc_acc      <= 32'hFFFFFFFF;
                    crc_nbytes_r <= crc_start_nbytes;
                    crc_image_r  <= crc_start_image;
                end
            end

            CRC_ST_RUN: begin
                if (crc_byte_idx < crc_nbytes_r) begin : lfsr_byte
                    reg [7:0]  db;
                    reg [31:0] c;
                    integer    b;
                    db = crc_image_r[(7'd79 - crc_byte_idx) * 8 +: 8];
                    c  = crc_acc ^ {24'd0, db};
                    for (b = 0; b < 8; b = b + 1) begin
                        if (c[0])
                            c = (c >> 1) ^ 32'hEDB88320;
                        else
                            c = (c >> 1);
                    end
                    crc_acc      <= c;
                    crc_byte_idx <= crc_byte_idx + 1'b1;
                end else begin
                    crc_result_r <= ~crc_acc;
                    crc_done_r   <= 1'b1;
                    crc_state    <= CRC_ST_DONE;
                end
            end

            CRC_ST_DONE: begin
                crc_state <= CRC_ST_IDLE;
            end

            default: crc_state <= CRC_ST_IDLE;
        endcase
    end
end

// =============================================================================
// 报文构建状态机
// =============================================================================

// 报文构建逻辑 (使用 crc_result_r 替代原组合逻辑 ICRC)
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        packet_data <= 0;
        packet_valid <= 0;
        packet_last <= 0;
        packet_keep <= 0;
    end else begin
        case (current_state)
            STATE_BUILD_HEADERS: begin
                // 初始化 payload 节拍计数器
                payload_beats_sent <= 0;
                if (is_ack_pkt) begin
                    // responder ACK/NAK: ETH + IP + UDP + BTH(ACK) + AETH + ICRC
                    packet_data <= {
                        build_eth_header(dst_mac, src_mac, 16'h0800),
                        build_ip_header(src_ip, dst_ip, ACK_IP_TOTAL_LEN, 8'h11),
                        build_udp_header(src_port, dst_port, ACK_UDP_LEN),
                        build_bth_header(OPCODE_ACK, latched_psn, latched_qpn, 16'hFFFF),
                        build_aeth_header(latched_syndrome, latched_msn),
                        icrc_final                                    // ← ICRC (旁路或流水线)
                    };
                    packet_valid <= 1;
                    packet_last  <= 1;
                    packet_keep  <= {(C_DATA_WIDTH/8){1'b1}};
                end else begin
                    begin : tx_len_calc
                        reg [15:0] ip_tot;
                        reg [15:0] udp_len;
                        if (needs_reth || opcode == OPCODE_ATOMIC) begin
                            ip_tot = WRITE_IP_OH + length[15:0];
                            udp_len= WRITE_UDP_OH+ length[15:0];
                        end else begin
                            ip_tot = SEND_IP_OH  + length[15:0];
                            udp_len= SEND_UDP_OH + length[15:0];
                        end
                        
                        if (needs_reth) begin
                            packet_data <= {
                                build_eth_header(dst_mac, src_mac, 16'h0800),
                                build_ip_header(src_ip, dst_ip, ip_tot,  8'h11),
                                build_udp_header(src_port, dst_port, udp_len),
                                build_bth_header(opcode, latched_psn, latched_qpn, 16'hFFFF),
                                build_reth_header(local_addr, rkey, length),
                                icrc_final                                  // ← ICRC (旁路或流水线)
                            };
                        end else if (opcode == OPCODE_ATOMIC) begin
                            packet_data <= {
                                build_eth_header(dst_mac, src_mac, 16'h0800),
                                build_ip_header(src_ip, dst_ip, ip_tot,  8'h11),
                                build_udp_header(src_port, dst_port, udp_len),
                                build_bth_header(opcode, latched_psn, latched_qpn, 16'hFFFF),
                                build_atomiceth_header(local_addr, rkey, atomic_data, 64'h0),
                                icrc_final                                  // ← ICRC (旁路或流水线)
                            };
                        end else begin
                            packet_data <= {
                                build_eth_header(dst_mac, src_mac, 16'h0800),
                                build_ip_header(src_ip, dst_ip, ip_tot,  8'h11),
                                build_udp_header(src_port, dst_port, udp_len),
                                build_bth_header(opcode, latched_psn, latched_qpn, 16'hFFFF),
                                icrc_final                                  // ← ICRC (旁路或流水线)
                            };
                        end
                    end
                    
                    packet_valid <= 1;
                    packet_last <= (!needs_payload || length == 0);
                    packet_keep <= {(C_DATA_WIDTH/8){1'b1}};
                end
            end
            
            STATE_SEND_HEADER: begin
                packet_valid <= 1;
                packet_last  <= (is_ack_pkt || !needs_payload || length == 0);
                packet_keep  <= {(C_DATA_WIDTH/8){1'b1}};
            end
            
            STATE_SEND_PAYLOAD: begin
                if (axis_tx_tready) begin
                    if (payload_beats_sent < mem_read_count) begin
                        packet_data <= mm_rd_data;
                        payload_beats_sent <= payload_beats_sent + 1;
                        packet_last <= (payload_beats_sent + 1 >= mem_read_count);
                    end else begin
                        packet_valid <= 0;
                    end
                end
            end
            
            default: begin
                packet_valid <= 0;
            end
        endcase
    end
end

// =============================================================================
// 输出接口
// =============================================================================

// 输出到AXI Stream
assign axis_tx_tdata = packet_data;
assign axis_tx_tvalid = packet_valid;
assign axis_tx_tlast = packet_last;
assign axis_tx_tkeep = packet_keep;

// 输入就绪信号 (normal pkt 优先于 responder ACK)
assign pkt_ready = (current_state == STATE_IDLE);
assign ack_ready = (current_state == STATE_IDLE) && !pkt_valid;

// =============================================================================
// 状态输出
// =============================================================================

reg [31:0] status_reg;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        status_reg <= 0;
    end else begin
        status_reg <= {
            4'(current_state),
            4'(opcode),
            8'(mem_read_count),
            8'(bytes_remaining[23:16]),
            8'(0)
        };
    end
end

assign builder_status = status_reg;

endmodule