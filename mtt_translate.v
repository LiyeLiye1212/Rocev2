// =============================================================================
// mtt_translate.v
// 功能：多段 MTT VA→PA 地址翻译引擎
// 输入 VA offset 和 MPT 段信息 → 输出物理地址
// 支持最多 MAX_SEG 段, 按页翻译, 跨页自动推进
// =============================================================================

module mtt_translate #(
    parameter MAX_SEGMENTS  = 8,
    parameter MTT_DEPTH     = 4096,
    parameter MTT_IDX_WIDTH = 12,
    parameter PAGE_SHIFT    = 12,
    parameter PAGE_SIZE     = 4096
) (
    input  wire                         clk,
    input  wire                         rst_n,

    // 翻译请求
    input  wire                         xlat_start,
    output wire                         xlat_done,
    output wire                         xlat_error,
    input  wire [63:0]                  xlat_va_offset,     // VA - MR.base_va
    input  wire [7:0]                   xlat_seg_count,     // 段数量

    // 段描述符 BRAM 接口
    output wire [7:0]                   seg_rd_addr,
    input  wire [127:0]                 seg_rd_data,

    // MTT BRAM 接口
    output wire [MTT_IDX_WIDTH-1:0]     mtt_addr,
    input  wire [63:0]                  mtt_rdata,

    // 输出
    output wire [63:0]                  phys_page_base,     // 物理页基地址
    output wire [MTT_IDX_WIDTH-1:0]     mtt_entry_index,    // 使用的 MTT 索引

    // 推进到下一页
    input  wire                         next_page_req,
    output wire                         next_page_ready,
    output wire [63:0]                  next_phys_page,

    // 状态
    output wire [3:0]                   xlat_state
);

localparam ST_IDLE      = 4'd0;
localparam ST_SCAN_SEG  = 4'd1;  // 扫描段描述符
localparam ST_READ_MTT  = 4'd2;  // 读 MTT, 下一拍进 LATCH
localparam ST_LATCH     = 4'd3;  // 等 BRAM 输出稳定, 锁存 phys_page
localparam ST_DONE      = 4'd4;  // 当前页翻译完成
localparam ST_ERROR     = 4'd5;

reg [3:0] state;
reg [3:0] next_state;

reg [31:0] page_num;           // 要翻译的页号
reg [7:0]  seg_idx;
reg        found;

// 段描述符
wire [31:0] seg_start   = seg_rd_data[127:96];
wire [31:0] seg_mtt_off = seg_rd_data[95:64];
wire [31:0] seg_pg_cnt  = seg_rd_data[63:32];

reg [31:0]  cur_mtt_off;
reg [63:0]  phys_page;
reg         done_reg;
reg         err_reg;

// 初始页号
wire [31:0] init_page_num = xlat_va_offset >> PAGE_SHIFT;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n)
        state <= ST_IDLE;
    else
        state <= next_state;
end

always @(*) begin
    next_state = state;
    case (state)
        ST_IDLE:
            if (xlat_start)
                next_state = ST_SCAN_SEG;

        ST_SCAN_SEG: begin
            if (found)
                next_state = ST_READ_MTT;
            else if (seg_idx >= xlat_seg_count)
                next_state = ST_ERROR;
            // else stay, inc seg_idx
        end

        ST_READ_MTT:
            next_state = ST_LATCH;  // 等 BRAM 输出

        ST_LATCH:
            next_state = ST_DONE;  // 锁存完成

        ST_DONE:
            // 新翻译请求或翻页请求 → 重新扫描段表
            if (xlat_start || next_page_req)
                next_state = ST_SCAN_SEG;

        ST_ERROR:
            next_state = ST_IDLE;

        default:
            next_state = ST_IDLE;
    endcase
end

// 段扫描逻辑
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        seg_idx     <= 0;
        found       <= 0;
        page_num    <= 0;
        cur_mtt_off <= 0;
    end else begin
        case (state)
            ST_IDLE: begin
                if (xlat_start) begin
                    seg_idx  <= 0;
                    found    <= 0;
                    page_num <= init_page_num;
                end
            end

            ST_SCAN_SEG: begin
                if (!found) begin
                    // 检查 page_num 是否在当前段内
                    if (page_num >= seg_start && page_num < seg_start + seg_pg_cnt) begin
                        found       <= 1'b1;
                        // MTT 索引 = 段内偏移 + (page_num - seg_start)
                        cur_mtt_off <= seg_mtt_off + (page_num - seg_start);
                    end else begin
                        seg_idx <= seg_idx + 1;
                    end
                end
            end

            ST_DONE: begin
                // 翻译下一页或开始新请求: 复位扫描状态, 从段 0 重新查找 (支持跨段)
                if (xlat_start) begin
                    seg_idx  <= 0;
                    found    <= 1'b0;
                    page_num <= init_page_num;
                end else if (next_page_req) begin
                    seg_idx  <= 0;
                    found    <= 1'b0;
                    page_num <= page_num + 1;
                end
            end

            default: ;
        endcase
    end
end

// MTT 读地址
wire [MTT_IDX_WIDTH-1:0] mtt_rd_idx = cur_mtt_off[MTT_IDX_WIDTH-1:0];

assign mtt_addr = (state == ST_READ_MTT) ? mtt_rd_idx : {MTT_IDX_WIDTH{1'b0}};

// 段 BRAM 读地址
assign seg_rd_addr = (state == ST_SCAN_SEG) ? seg_idx : 8'd0;

// 输出寄存器
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        phys_page <= 0;
        done_reg  <= 0;
        err_reg   <= 0;
    end else begin
        if (state == ST_LATCH) begin
            phys_page <= {mtt_rdata[63:PAGE_SHIFT], {PAGE_SHIFT{1'b0}}}; // BRAM 输出在 ST_LATCH 拍稳定
            done_reg  <= 1'b1;
        end else begin
            done_reg <= 1'b0;
        end

        if (state == ST_ERROR)
            err_reg <= 1'b1;
        else if (state == ST_IDLE)
            err_reg <= 1'b0;
    end
end

assign xlat_done        = done_reg;
assign xlat_error       = err_reg;
assign phys_page_base   = phys_page;
assign mtt_entry_index  = mtt_rd_idx;
assign next_phys_page   = phys_page;
assign next_page_ready  = (state == ST_DONE);
assign xlat_state       = state;

endmodule