// =============================================================================
// pcie_dma_writer.v
// 功能：PCIe DMA 写入引擎
// 接收已翻译的物理地址 + 网络 payload 数据, 驱动 PCIe DMA 写入 Host 内存
//
// 支持：
//   - 首拍 64B 对齐偏移 (dma_first_off) — 用于 VA 非 64B 对齐的 WRITE 包
//   - 末拍字节使能 (根据剩余字节数)
//   - 跨页切分: 遇到页边界时请求下一页物理地址
// =============================================================================

module pcie_dma_writer #(
    parameter DATA_WIDTH     = 512,
    parameter ADDR_WIDTH     = 64,
    parameter BYTES_PER_BEAT = DATA_WIDTH / 8,   // 64
    parameter PAGE_SHIFT     = 12,
    parameter PAGE_SIZE      = 4096
) (
    input  wire                         clk,
    input  wire                         rst_n,

    // ====================================================================
    // 控制: 启动一次 DMA 传输
    // ====================================================================
    input  wire                         dma_start,          // 启动 (脉冲)
    output wire                         dma_busy,           // 忙碌中
    output wire                         dma_done,           // 传输完成 (脉冲)
    input  wire [ADDR_WIDTH-1:0]        dma_start_pa,       // 起始物理地址
    input  wire [31:0]                  dma_total_len,      // 总长度(字节)
    input  wire [5:0]                   dma_first_off,      // 首拍 64B 对齐偏移 (0~63)

    // ====================================================================
    // 跨页翻译接口 (连接 mtt_translate)
    // ====================================================================
    output wire                         next_page_req,      // 请求下一页翻译
    input  wire [63:0]                  next_phys_page,     // 下一页物理基址
    input  wire                         next_page_valid,    // 下一页就绪
    input  wire                         next_page_error,    // 下一页翻译错误

    // ====================================================================
    // 来自网络的 payload 数据
    // ====================================================================
    input  wire [DATA_WIDTH-1:0]        rx_data,
    input  wire                         rx_valid,
    output wire                         rx_ready,

    // ====================================================================
    // Atomic Swap 数据注入 (Atomic RMW write-back 用)
    // 当 atomic_swap_active=1 时, 使用 atomic_swap_data 代替 rx_data
    // ====================================================================
    input  wire [63:0]                  atomic_swap_data,   // Atomic Swap 值 (8 字节)
    input  wire                         atomic_swap_active, // 原子数据注入使能

    // ====================================================================
    // PCIe DMA 写接口
    // ====================================================================
    output wire                         pcie_wr_valid,
    input  wire                         pcie_wr_ready,
    output wire [ADDR_WIDTH-1:0]        pcie_wr_addr,
    output wire [DATA_WIDTH-1:0]        pcie_wr_data,
    output wire [BYTES_PER_BEAT-1:0]    pcie_wr_be,         // byte enable
    output wire                         pcie_wr_last,

    // ====================================================================
    // 错误状态
    // ====================================================================
    output wire                         dma_error
);

// ============================================================================
// 防御性断言: BE 移位防护
// ============================================================================
`ifdef FORMAL_VERIFY
// 1. atomic_swap_data 移位不越界: 最大 bit 移位量 = dma_first_off[2:0] * 8 ∈ [0, 56]
//    512bit 总线下 56 < (512-64)=448, 安全
property atomic_shift_in_bounds;
    @(posedge clk) disable iff (!rst_n)
    (atomic_swap_active) |->
        ({dma_first_off[2:0], 3'b0} < (DATA_WIDTH - 64));
endproperty
a_atomic_shift: assert property (atomic_shift_in_bounds);

// 2. first_off ∈ [0, BYTES_PER_BEAT-1], 防止首拍掩码 << 越界
property first_off_in_range;
    @(posedge clk) disable iff (!rst_n)
    (first_beat && (state == ST_RUNNING)) |->
        (first_off < BYTES_PER_BEAT);
endproperty
a_first_off: assert property (first_off_in_range);

// 3. bytes_left 递减不下溢
property bytes_left_no_underflow;
    @(posedge clk) disable iff (!rst_n)
    (state == ST_RUNNING) |->
        (bytes_left <= dma_total_len);
endproperty
a_no_uf: assert property (bytes_left_no_underflow);

// 4. 单拍掩码 strb_single_raw 右移量安全: (BYTES_PER_BEAT - bytes_left[5:0]) < BYTES_PER_BEAT
property strb_single_shift_safe;
    @(posedge clk) disable iff (!rst_n)
    ((first_beat && last_beat) && (bytes_left < BYTES_PER_BEAT)) |->
        (bytes_left[5:0] > 0);
endproperty
a_strb_single: assert property (strb_single_shift_safe);

// 5. strb_last_shift 右移量安全: BYTES_PER_BEAT - bytes_left[5:0] < BYTES_PER_BEAT
property strb_last_shift_safe;
    @(posedge clk) disable iff (!rst_n)
    ((last_beat && !first_beat) && (bytes_left < BYTES_PER_BEAT)) |->
        (bytes_left[5:0] > 0);
endproperty
a_strb_last: assert property (strb_last_shift_safe);

// 6. strb_single_mask << first_off 不溢出: first_off + bytes_left <= BYTES_PER_BEAT
property strb_single_no_overflow;
    @(posedge clk) disable iff (!rst_n)
    (first_beat && last_beat) |->
        (first_off + bytes_left <= BYTES_PER_BEAT);
endproperty
a_strb_ovfl: assert property (strb_single_no_overflow);
`endif

localparam ST_IDLE      = 3'd0;
localparam ST_RUNNING   = 3'd1;
localparam ST_PAGE_WAIT = 3'd2;  // 等待翻译下一页
localparam ST_DONE      = 3'd3;
localparam ST_ERROR     = 3'd4;

reg [2:0] state;
reg [2:0] next_state;

// ============================================================================
// 内部寄存器
// ============================================================================
reg [ADDR_WIDTH-1:0] current_pa;
reg [31:0]           bytes_left;       // 剩余待传输字节
reg [31:0]           page_bytes_done;  // 当前页已写字节
reg                  first_beat;       // 当前是否为传输首拍
reg [5:0]            first_off;        // 首拍偏移锁存
reg                  error_flag;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n)
        state <= ST_IDLE;
    else
        state <= next_state;
end

// FIX: 组合 always @(*) 块只能使用阻塞赋值，error_flag 的非阻塞赋值已移到时序块中
//      next_state 仅读取 error_flag 寄存器的当前值来决定状态跳转
always @(*) begin
    next_state = state;
    case (state)
        ST_IDLE:
            if (dma_start)
                next_state = ST_RUNNING;

        ST_RUNNING: begin
            if (error_flag)
                next_state = ST_ERROR;
            else if (pcie_wr_valid && pcie_wr_ready) begin
                if (last_beat)
                    next_state = ST_DONE;
                else if (page_bytes_done + BYTES_PER_BEAT >= PAGE_SIZE)
                    next_state = ST_PAGE_WAIT;  // 跨页, 等待下一页
            end
        end

        // FIX: ST_PAGE_WAIT 中 error_flag 的赋值已移到时序块，此处仅读取 error_flag
        ST_PAGE_WAIT: begin
            if (error_flag)
                next_state = ST_ERROR;
            else if (next_page_valid)
                next_state = ST_RUNNING;  // 新页就绪, 继续发送
            // next_page_error 触发 error_flag 置位（时序块处理），
            // 下一拍 error_flag 生效，本状态通过 error_flag 判断跳转到 ST_ERROR
        end

        ST_DONE:
            next_state = ST_IDLE;

        ST_ERROR:
            next_state = ST_IDLE;

        default:
            next_state = ST_IDLE;
    endcase
end

// 地址和长度管理
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        current_pa      <= 0;
        bytes_left      <= 0;
        page_bytes_done <= 0;
        first_beat      <= 1'b0;
        first_off       <= 0;
        error_flag      <= 1'b0;
    end else begin
        // FIX: error_flag 统一在时序块中管理：
        //      ST_IDLE 清零，ST_PAGE_WAIT + next_page_error 置位，其他状态保持
        if (state == ST_IDLE)
            error_flag <= 1'b0;
        else if (state == ST_PAGE_WAIT && next_page_error)
            error_flag <= 1'b1;

        case (state)
            ST_IDLE: begin
                if (dma_start) begin
                    current_pa      <= dma_start_pa;
                    bytes_left      <= dma_total_len;
                    page_bytes_done <= dma_start_pa[PAGE_SHIFT-1:0];  // 页内偏移
                    first_beat      <= 1'b1;
                    first_off       <= dma_first_off;
                end
            end

            ST_RUNNING: begin
                if (pcie_wr_valid && pcie_wr_ready) begin
                    first_beat      <= 1'b0;
                    current_pa      <= current_pa + BYTES_PER_BEAT;
                    page_bytes_done <= page_bytes_done + BYTES_PER_BEAT;
                    // 本拍有效字节数: 首拍对齐, 后续满拍
                    begin : beat_update
                        reg [31:0] this_beat;
                        this_beat = first_beat
                                    ? (BYTES_PER_BEAT - {{26{1'b0}}, first_off})
                                    : BYTES_PER_BEAT;
                        bytes_left <= (bytes_left > this_beat) ?
                                       (bytes_left - this_beat) : 0;
                    end
                end
            end

            ST_PAGE_WAIT: begin
                if (next_page_valid) begin
                    // 新物理页: 从页基址开始写 (页内偏移归零)
                    current_pa      <= next_phys_page;
                    page_bytes_done <= 0;
                    // first_beat 在跨页后不置位 — 页内的后续拍总是满拍
                end
            end

            default: ;
        endcase
    end
end

// ============================================================================
// 组合信号
// ============================================================================

// 本拍有效字节数 (用于末拍判断和 strobe)
wire [31:0] this_beat_bytes = first_beat
                              ? (BYTES_PER_BEAT - {{26{1'b0}}, first_off})
                              : BYTES_PER_BEAT;

// 末拍判断: 剩余字节 <= 本拍有效字节
wire last_beat = (bytes_left <= this_beat_bytes);

// ============================================================================
// 输出
// ============================================================================

// PCIe 写输出
// 当 atomic_swap_active 有效时, 注入 atomic_swap_data (零扩展到全宽度)
// 用于 Atomic RMW write-back 场景, 代替网络 rx_data
// atomic_swap_data 需要根据地址偏移 (dma_first_off) 移位到正确的字节通道
// 使得 byte-enable 掩码 (pcie_wr_be) 能正确选通这 8 字节
assign pcie_wr_valid = (state == ST_RUNNING) && (atomic_swap_active || rx_valid) && !error_flag && (bytes_left > 0);
assign pcie_wr_data  = atomic_swap_active ?
                       ({(DATA_WIDTH-64){1'b0}, atomic_swap_data} << {dma_first_off[2:0], 3'b0}) :
                       rx_data;
assign pcie_wr_addr  = current_pa;

// Strobe: 首拍掩去前 first_off 个字节, 末拍只使能低剩余字节
// 边界修正: shift 量需限幅到 [0, BYTES_PER_BEAT-1], 防止 Verilog 右移≥位宽的不定态
wire [5:0] strb_last_shift = (last_beat && (bytes_left > 0)) ?
    ((bytes_left < BYTES_PER_BEAT) ? (BYTES_PER_BEAT - bytes_left[5:0]) : 6'd0) :
    6'd0;

wire [BYTES_PER_BEAT-1:0] strb_first_mask =
    first_beat ? ({BYTES_PER_BEAT{1'b1}} << first_off)
               : {BYTES_PER_BEAT{1'b1}};

wire [BYTES_PER_BEAT-1:0] strb_last_mask =
    last_beat ? ({BYTES_PER_BEAT{1'b1}} >> strb_last_shift)
              : {BYTES_PER_BEAT{1'b1}};

// 单拍传输 (first && last): 首拍且为末拍, 有效字节区间 [first_off, first_off+bytes_left-1]
// 修复: 构造掩码 {bytes_left{1'b1}} 然后 << first_off, 避免双重移位溢出
wire [BYTES_PER_BEAT-1:0] strb_single_raw =
    (bytes_left >= BYTES_PER_BEAT) ? {BYTES_PER_BEAT{1'b1}}
                                   : ({BYTES_PER_BEAT{1'b1}} >> (BYTES_PER_BEAT - bytes_left[5:0]));
wire [BYTES_PER_BEAT-1:0] strb_single_mask = first_beat
    ? (strb_single_raw << first_off)
    : strb_single_raw;

assign pcie_wr_be   = (first_beat && last_beat) ?
                        strb_single_mask :
                        (strb_first_mask & strb_last_mask);
assign pcie_wr_last = last_beat;

// 网络数据就绪: 只在 RUNNING 状态且 PCIe 可接收时反压网络
// 原子注入模式不消耗网络数据, 故屏蔽 rx_ready
assign rx_ready = (state == ST_RUNNING) && pcie_wr_ready && !error_flag && !atomic_swap_active;

// 跨页请求: 在 RUNNING 且检测到页边界时发出
// 使用组合逻辑: 当前页已写字节 + 本拍写字节 > 页大小
wire need_next_page = (state == ST_RUNNING) && !last_beat &&
                      (page_bytes_done + BYTES_PER_BEAT >= PAGE_SIZE);
assign next_page_req = need_next_page;

// 状态指示
assign dma_busy  = (state == ST_RUNNING) || (state == ST_PAGE_WAIT);
assign dma_done  = (state == ST_DONE);
assign dma_error = (state == ST_ERROR) || error_flag;

endmodule