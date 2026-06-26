// =============================================================================
// sq_response.v
// 功能：RDMA响应处理模块，处理READ_RESP数据并直接写入xpm_ram
// 特性：
//   - 使用rdma_resp_info_fifo控制状态机，最大化流水线效率
//   - 要求ack模块先传输数据再传输info，确保数据顺序正确
//   - 简化状态机设计，一次处理一个完整报文
//   - 直接使用mm_wr接口将数据写入xpm_ram
//   - 死锁保护: CAM 查询超时检测(256拍), data_fifo 下溢保护
// =============================================================================

module sq_response #(
    parameter QPN_WIDTH        = 16,    // QP数量位宽
    parameter PSN_WIDTH        = 24,    // PSN序列号位宽
    parameter ADDR_WIDTH       = 48,    // 地址位宽
    parameter DATA_WIDTH       = 512,   // 数据位宽
    parameter LEN_WIDTH        = 32,    // 长度位宽
    parameter FIFO_DEPTH       = 32     // FIFO深度
)(
    // 时钟和复位
    input wire clk,
    input wire rst_n,
    
        // 输入接口：来自proc_ack的READ_RESP数据 (格式: {current_qpn[15:0], current_psn[23:0]}, 共 40 位)
    input wire                         	rdma_resp_info_vld		,
    input wire [QPN_WIDTH+PSN_WIDTH-1:0] rdma_resp_info_data	,
    output wire                        	rdma_resp_info_afull	,
    
    input wire                     	rdma_resp_data_vld		,
    input wire                     	rdma_resp_data_eop		,  // EOP标志
    input wire [DATA_WIDTH-1:0]    	rdma_resp_data_data		,
    output wire                   	rdma_resp_data_afull	,
    
    // CAM查询接口：用于获取local_addr和len信息
    output wire [QPN_WIDTH+PSN_WIDTH-1:0] 	sq_rdresp_cam_key_in		,      // 查询键: qpn + psn
    input wire [ADDR_WIDTH+LEN_WIDTH-1:0] 	sq_rdresp_cam_value_out		,   // 查询值: local_addr + len
    input wire                     			sq_rdresp_cam_ok_out		,            // 查询成功标志
    output wire                    			sq_rdresp_cam_rd_en			,             // 查询使能
    
    // 内存写接口：直接写入xpm_ram
    output wire                    		mm_wr_en			,
    output wire [ADDR_WIDTH-1:0]   		mm_wr_addr			,
    output wire [DATA_WIDTH-1:0]   		mm_wr_data			,
    
    // 状态输出
    output wire [15:0]             sq_response_status
);

// =============================================================================
// 内部参数定义
// =============================================================================

// 状态机状态定义
localparam [2:0] STATE_IDLE              = 3'b000;
localparam [2:0] STATE_QUERY_CAM          = 3'b001;
localparam [2:0] STATE_WRITE_MEM          = 3'b010;

// =============================================================================
// 内部信号声明
// =============================================================================

// INFO FIFO信号（原PSN FIFO），宽度扩展为 QPN_WIDTH + PSN_WIDTH
// proc_ack 输出的 rdma_resp_info_data = {current_qpn[15:0], current_psn[23:0]}
wire [QPN_WIDTH+PSN_WIDTH-1:0] info_fifo_din;
wire [QPN_WIDTH+PSN_WIDTH-1:0] info_fifo_dout;
wire info_fifo_wr_en;
wire info_fifo_rd_en;
wire info_fifo_full;
wire info_fifo_afull;
wire info_fifo_empty;

// 数据FIFO信号
localparam DATA_FIFO_WIDTH = DATA_WIDTH + 1;
wire [DATA_FIFO_WIDTH-1:0] data_fifo_din;
wire [DATA_FIFO_WIDTH-1:0] data_fifo_dout;
wire data_fifo_wr_en;
wire data_fifo_rd_en;
wire data_fifo_full;
wire data_fifo_afull;
wire data_fifo_empty;

// EOP和数据分离
wire data_fifo_eop;
wire [DATA_WIDTH-1:0] data_fifo_data;

// 状态机信号
reg [2:0] current_state;
reg [2:0] next_state;

// CAM查询信号
reg [QPN_WIDTH+PSN_WIDTH-1:0] cam_query_key_reg;
reg cam_query_en_reg;

// 内存写信号
reg mm_wr_en_reg;
reg [ADDR_WIDTH-1:0] mm_wr_addr_reg;
reg [DATA_WIDTH-1:0] mm_wr_data_reg;

// 临时寄存器
reg [ADDR_WIDTH-1:0] current_local_addr;
reg [LEN_WIDTH-1:0] current_len;
reg [QPN_WIDTH-1:0] current_qpn;
reg [PSN_WIDTH-1:0] current_psn;

// 状态计数器
reg [15:0] status_reg;

// 数据包处理控制
reg processing_packet;
reg eop_detected;

// 死锁保护: CAM 查询超时计数器
reg [7:0] cam_wait_cnt;
reg       cam_timeout;

// =============================================================================
// FIFO实例化
// =============================================================================

// INFO FIFO：存储来自proc_ack的INFO信息（{current_qpn, current_psn}，共 QPN_WIDTH+PSN_WIDTH 位）
xpm_fifo_sync #(
    .FIFO_DEPTH       (FIFO_DEPTH),
    .DATA_WIDTH       (QPN_WIDTH + PSN_WIDTH),
    .READ_MODE        ("fwft"),
    .PROG_FULL_THRESH (FIFO_DEPTH - 4)
) info_fifo_inst (
    .clk       (clk),
    .rst       (~rst_n),
    .din       (info_fifo_din),
    .wr_en     (info_fifo_wr_en),
    .rd_en     (info_fifo_rd_en),
    .dout      (info_fifo_dout),
    .full      (info_fifo_full),
    .prog_full (info_fifo_afull),
    .empty     (info_fifo_empty)
);

assign info_fifo_din = rdma_resp_info_data;
assign info_fifo_wr_en = rdma_resp_info_vld && !info_fifo_afull;
assign rdma_resp_info_afull = info_fifo_afull;

// Data FIFO：存储来自proc_ack的数据和EOP标志
xpm_fifo_sync #(
    .FIFO_DEPTH       (FIFO_DEPTH),
    .DATA_WIDTH       (DATA_FIFO_WIDTH),
    .READ_MODE        ("fwft"),
    .PROG_FULL_THRESH (FIFO_DEPTH - 4)
) data_fifo_inst (
    .clk       (clk),
    .rst       (~rst_n),
    .din       (data_fifo_din),
    .wr_en     (data_fifo_wr_en),
    .rd_en     (data_fifo_rd_en),
    .dout      (data_fifo_dout),
    .full      (data_fifo_full),
    .prog_full (data_fifo_afull),
    .empty     (data_fifo_empty)
);

// 数据FIFO输入：将EOP标志和数据合并
assign data_fifo_din = {rdma_resp_data_eop, rdma_resp_data_data};
assign data_fifo_wr_en = rdma_resp_data_vld && !data_fifo_afull;
assign rdma_resp_data_afull = data_fifo_afull;

// 数据FIFO输出：分离EOP标志和数据
assign data_fifo_eop = data_fifo_dout[DATA_WIDTH];
assign data_fifo_data = data_fifo_dout[DATA_WIDTH-1:0];

// =============================================================================
// 状态机控制逻辑
// =============================================================================

// 状态寄存器更新
always @(posedge clk) begin
    if (~rst_n) begin
        current_state <= STATE_IDLE;
        processing_packet <= 1'b0;
        eop_detected <= 1'b0;
        cam_wait_cnt <= 8'd0;
        cam_timeout  <= 1'b0;
    end else begin
        current_state <= next_state;
        
        // CAM 超时计数器
        if (current_state == STATE_QUERY_CAM) begin
            cam_wait_cnt <= cam_wait_cnt + 1'b1;
            cam_timeout  <= (cam_wait_cnt == 8'd255);
        end else begin
            cam_wait_cnt <= 8'd0;
            cam_timeout  <= 1'b0;
        end
        
        // 处理数据包状态
        if (current_state == STATE_IDLE && next_state == STATE_QUERY_CAM) begin
            processing_packet <= 1'b1;
            eop_detected <= 1'b0;
        end else if ((current_state == STATE_WRITE_MEM && (data_fifo_eop || data_fifo_empty))
                   || (current_state == STATE_QUERY_CAM && cam_timeout)) begin
            processing_packet <= 1'b0;
            eop_detected <= 1'b1;
        end
    end
end

// 下一状态逻辑 (afull 反压保护增强)
always @(*) begin
    next_state = current_state;
    
    case (current_state)
        STATE_IDLE: begin
            // 保护: 仅当两个 FIFO 都有数据时才跳转, 防止一侧 FIFO 就绪而另一侧空导致挂死
            if (!info_fifo_empty && !data_fifo_empty) begin
                next_state = STATE_QUERY_CAM;
            end
        end
        
        STATE_QUERY_CAM: begin
            if (sq_rdresp_cam_ok_out) begin
                next_state = STATE_WRITE_MEM;
            end
            // CAM 查询超时保护
            else if (cam_timeout) begin
                next_state = STATE_IDLE;
            end
            // afull 反压保护: 若下游持续反压 (FIFO 接近满) 且 CAM 未应答, 回退 IDLE
            else if (info_fifo_afull && data_fifo_afull) begin
                next_state = STATE_IDLE;
            end
        end
        
        STATE_WRITE_MEM: begin
            // EOP 或下溢: 正常退出
            if (data_fifo_eop) begin
                next_state = STATE_IDLE;
            end
            // 下溢保护: data_fifo 意外空
            else if (data_fifo_empty) begin
                next_state = STATE_IDLE;
            end
            // afull 反压保护: 输出通道持续满且无数据可读, 防止死锁
            else if (rdma_resp_info_afull && rdma_resp_data_afull && data_fifo_empty) begin
                next_state = STATE_IDLE;
            end
        end
        
        default: begin
            next_state = STATE_IDLE;
        end
    endcase
end

// =============================================================================
// 数据处理逻辑
// =============================================================================

// FIFO读使能控制
// 保护: data_fifo_rd_en 增加 eop_detected 安全条件, 防止 EOP 丢失导致无限读
assign info_fifo_rd_en = (current_state == STATE_IDLE) && (next_state == STATE_QUERY_CAM);
assign data_fifo_rd_en = (current_state == STATE_WRITE_MEM) && !data_fifo_empty && !eop_detected;

// CAM查询逻辑
// 解析 info_fifo_dout: 高 QPN_WIDTH 位 = current_qpn, 低 PSN_WIDTH 位 = current_psn
// 注意: cam_query_key_reg 必须直接使用 info_fifo_dout (而非 current_qpn/current_psn),
// 因为两者均为非阻塞赋值, 读取 current_qpn/current_psn 会拿到旧值(0), 导致 CAM 查询失败
always @(posedge clk) begin
    if (~rst_n) begin
        cam_query_key_reg <= 0;
        cam_query_en_reg <= 0;
        current_qpn <= 0;
        current_psn <= 0;
        current_local_addr <= 0;
        current_len <= 0;
    end else begin
        if (info_fifo_rd_en) begin
            {current_qpn, current_psn} <= info_fifo_dout;
            cam_query_key_reg <= info_fifo_dout;  // 直接使用 info_fifo_dout, 避免非阻塞赋值竞争
            cam_query_en_reg <= 1'b1;
        end else if (sq_rdresp_cam_ok_out) begin
            cam_query_en_reg <= 1'b0;
            // 解析CAM返回值
            {current_local_addr, current_len} <= sq_rdresp_cam_value_out;
        end
    end
end

// 内存写入逻辑
always @(posedge clk) begin
    if (~rst_n) begin
        mm_wr_en_reg <= 0;
        mm_wr_addr_reg <= 0;
        mm_wr_data_reg <= 0;
    end else begin
        if (data_fifo_rd_en) begin
            mm_wr_en_reg <= 1'b1;
            mm_wr_addr_reg <= current_local_addr;
            mm_wr_data_reg <= data_fifo_data;
            
            // 更新地址（如果需要连续写入）
            if (!data_fifo_eop) begin
                current_local_addr <= current_local_addr + (DATA_WIDTH / 8); // 根据数据宽度更新地址
            end
        end else begin
            mm_wr_en_reg <= 1'b0;
        end
    end
end

// CAM接口
assign sq_rdresp_cam_key_in = cam_query_key_reg;
assign sq_rdresp_cam_rd_en = cam_query_en_reg;

// 内存写接口
assign mm_wr_en = mm_wr_en_reg;
assign mm_wr_addr = mm_wr_addr_reg;
assign mm_wr_data = mm_wr_data_reg;

// =============================================================================
// 状态输出和调试
// =============================================================================

always @(posedge clk) begin
    if (~rst_n) begin
        status_reg <= 0;
    end else begin
        status_reg <= {
            3'(current_state),
            info_fifo_empty,
            data_fifo_empty,
            sq_rdresp_cam_ok_out,
            mm_wr_en_reg,
            data_fifo_eop,
            6'(0)
        };
    end
end

assign sq_response_status = status_reg;

endmodule