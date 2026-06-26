// =============================================================================
// mpt_lookup.v
// 功能：独立的 MPT 查表 + 四路校验模块
// 可单独使用或被 responder_top 实例化
// =============================================================================

module mpt_lookup #(
    parameter MPT_DEPTH      = 256,
    parameter MPT_IDX_WIDTH  = 8,
    parameter PD_WIDTH       = 16,
    parameter ENTRY_WIDTH    = 256
) (
    input  wire                         clk,
    input  wire                         rst_n,

    // 查询请求
    input  wire                         lookup_valid,
    output wire                         lookup_ready,
    input  wire [31:0]                  lookup_rkey,        // 32-bit rkey
    input  wire [63:0]                  lookup_va,          // 虚拟地址
    input  wire [31:0]                  lookup_dma_len,     // DMA 长度
    input  wire [PD_WIDTH-1:0]          lookup_qp_pd,       // QP 的 PD

    // MPT BRAM 接口
    output wire [MPT_IDX_WIDTH-1:0]     mpt_addr,
    input  wire [ENTRY_WIDTH-1:0]       mpt_rdata,

    // 校验结果
    output wire                         result_valid,
    output wire                         result_pass,        // 全部通过
    output wire [3:0]                   result_flags,       // {rkey_ok, pd_ok, access_ok, bounds_ok}
    output wire [7:0]                   result_error_code,

    // 输出的 MR 元数据
    output wire [63:0]                  mr_base_va,
    output wire [63:0]                  mr_length,
    output wire [7:0]                   mr_seg_count,
    output wire [PD_WIDTH-1:0]          mr_pd_id
);

// rkey 分解
wire [MPT_IDX_WIDTH-1:0] rkey_index = lookup_rkey[31:24];
wire [7:0]               rkey_key   = lookup_rkey[7:0];

// MPT 表项字段提取
wire mpt_valid  = mpt_rdata[255];
wire [7:0]  mpt_key   = mpt_rdata[254:247];
wire [PD_WIDTH-1:0] mpt_pd = mpt_rdata[246:231];
wire [3:0]  mpt_access = mpt_rdata[230:227];  // {RW, RR, RA, LW}
wire [63:0] mpt_base   = mpt_rdata[226:163];
wire [63:0] mpt_len    = mpt_rdata[162:99];
wire [7:0]  mpt_segcnt = mpt_rdata[98:91];

// 四路校验 (组合逻辑)
wire check_rkey   = (rkey_index < MPT_DEPTH) && mpt_valid && (rkey_key == mpt_key);
wire check_pd     = (mpt_pd == lookup_qp_pd);
wire check_access = mpt_access[0];  // REMOTE_WRITE

// 65-bit 加法防回绕
wire [64:0] va_ext      = {1'b0, lookup_va};
wire [64:0] base_ext    = {1'b0, mpt_base};
wire [64:0] len_ext     = {33'd0, lookup_dma_len};
wire [64:0] mr_len_ext  = {1'b0, mpt_len};
wire check_bounds = (lookup_dma_len == 0) ||
                     ((va_ext >= base_ext) && ((va_ext + len_ext) <= (base_ext + mr_len_ext)));

wire all_pass = check_rkey && check_pd && check_access && check_bounds;

// 流水线寄存器
reg [63:0] base_va_reg;
reg [63:0] length_reg;
reg [7:0]  seg_cnt_reg;
reg [PD_WIDTH-1:0] pd_reg;
reg        pass_reg;
reg [3:0]  flags_reg;
reg        valid_reg;

assign mpt_addr = lookup_valid ? rkey_index : {MPT_IDX_WIDTH{1'b0}};

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        base_va_reg  <= 0;
        length_reg   <= 0;
        seg_cnt_reg  <= 0;
        pd_reg       <= 0;
        pass_reg     <= 0;
        flags_reg    <= 0;
        valid_reg    <= 0;
    end else begin
        if (lookup_valid && lookup_ready) begin
            base_va_reg <= mpt_base;
            length_reg  <= mpt_len;
            seg_cnt_reg <= mpt_segcnt;
            pd_reg      <= mpt_pd;
            pass_reg    <= all_pass;
            flags_reg   <= {check_rkey, check_pd, check_access, check_bounds};
            valid_reg   <= 1'b1;
        end else begin
            valid_reg <= 1'b0;
        end
    end
end

assign lookup_ready      = 1'b1;
assign result_valid      = valid_reg;
assign result_pass       = pass_reg;
assign result_flags      = flags_reg;
assign result_error_code = pass_reg ? 8'h00 :
                            (check_rkey   ? 8'h00 : 8'h01) |
                            (check_pd     ? 8'h00 : 8'h02) |
                            (check_access ? 8'h00 : 8'h04) |
                            (check_bounds ? 8'h00 : 8'h08);
assign mr_base_va  = base_va_reg;
assign mr_length   = length_reg;
assign mr_seg_count = seg_cnt_reg;
assign mr_pd_id    = pd_reg;

endmodule