# rdma_nic_top 资源估算 (综合后)

## 目标器件: Xilinx 7 Series (XC7K325T / XC7K410T) / UltraScale
BRAM36 = 36Kb block. 公式: `ceil(depth × width / 36864)`。

---

## 1. BRAM 估算

| 模块实例                    | 深度     | 宽度 (bits) | 总容量 (bits)    | BRAM36 | 备注 |
|-----------------------------|----------|-------------|------------------|--------|------|
| `u_qpctx_bram` (主)         | 256      | 192         | 49,152           | 2      | Port A=CM写, Port B=responder读 |
| `u_qpctx_bram_mirror` (镜像) | 256      | 192         | 49,152           | 2      | Port A=CM写, Port B=packet_builder读 |
| `u_mpt_bram`                | 256      | 256         | 65,536           | 2      | MPT 表: rkey→base_va/len/seg_cnt |
| `u_mttseg_bram`             | 2048     | 128         | 262,144          | 8      | MPT_DEPTH(256)×MAX_MTT_SEGMENTS(8) |
| `u_mtt_bram`                | 4096     | 64          | 262,144          | 8      | MTT 表: 物理页基址 |
| `u_pb_payload_bram`         | 65536    | 512         | 33,554,432       | **910** | ⚠️ 最大消耗源 |
| `u_proc_ack` 内 BRAM        | 256      | 32          | 8,192            | 1      | Expected PSN 表 |
| `u_pkt_send` 内 CAM/BRAM   | 32       | 144         | 4,608            | 1      | KV WQE 重传表 |
| `u_pkt_timeout_check` 内部  | 256      | ~80         | 20,480           | 1      | QPN 超时跟踪 RAM |
| `u_rdma_cm` 内 FIFO         | 256      | ~256        | 65,536           | 2      | CM packet FIFO |
| **合计**                    |          |             |                  | **937** | |

### BRAM 超限风险

| 器件           | 总量 BRAM36 | 当前需求 | 超出量      | 状态     |
|----------------|-------------|----------|-------------|----------|
| XC7K325T       | 445         | 937      | +492 (111%) | **FAIL** |
| XC7K410T       | 795         | 937      | +142 (18%)  | **FAIL** |
| XCVU9P         | 2160        | 937      | —           | PASS     |

额外 BRAM: `proc_ack` Expected PSN BRAM (EXP_PSN_DEPTH=256) 为 1 block。

---

## 2. LUT / FF 粗略估算

| 模块                  | LUT 估计 | FF 估计  | 依据                                           |
|-----------------------|----------|----------|------------------------------------------------|
| `packet_builder`      | ~1,500   | ~1,200   | CRC 引擎 ~718 FF + 镜像组合逻辑 + FSM(3 状态) |
| `responder_wrapper`   | ~2,000   | ~1,800   | MPT/MTT 转换 + 状态机 + DMA 写控制            |
| `pcie_dma_writer`     | ~800     | ~600     | 字节移位器 + BE 生成 + 边界保护断言           |
| `packet_parser`       | ~1,200   | ~900     | 协议解析 + 字段提取 + AXI-S 流水              |
| `pkt_send`            | ~900     | ~700     | WQE 调度 + CAM 查找 + 重传控制                |
| `proc_ack`            | ~600     | ~500     | ACK/NAK 处理 + FIFO                            |
| `rdma_cm`             | ~1,000   | ~800     | CM 连接状态机 + Mac/IP 表                     |
| `pkt_timeout_check`   | ~500     | ~400     | 超时扫描 + retransmit FIFO                      |
| `rdma_top` (胶合)     | ~300     | ~400     | Payload FIFO(64×513) + barrel-shift + MUX      |
| **合计**              | **~8,800** | **~7,300** |                                                |

注:
- `packet_builder`: CRC 镜像占 640+32+32+7+7 = 718 FF; 各头部组合逻辑 ~300 LUT; `icrc_comb` 函数约 ~400 LUT (48×8 级 unrolled loop 合成后) — 组合 CRC 旁路可能推高 LUT 至 ~2000。
- `responder_wrapper`: MPT 查表 + access 校验 ~500 LUT; MTT 地址生成与 PAGE_SHIFT 加法器 ~600 LUT; FSM ~200 FF; pcie_dma_writer 例化内部复用 `rdma_dma_writer` 或内联逻辑。
- 总 LUT/FF 在 K325T 容纳范围内 (K325T = 203,800 LUT, 407,600 FF, 使用率 <5%)。LUT 不是瓶颈，BRAM 才是。

---

## 3. 时序路径风险

| 路径                              | 延迟估计    | 风险     |
|-----------------------------------|------------|----------|
| `mm_rd_addr→Payload BRAM read→mm_rd_data` (BRAM 读延迟 1 拍) | 1 cycle    | 低       |
| `mpt_raddr→MPT BRAM read→mttseg_raddr→MTTseg BRAM read→mtt_raddr→MTT BRAM read` (3 级串联 BRAM, 每级 1 拍) | 3 cycles   | 低 (寄存器切分) |
| `icrc_comb` 组合 CRC 旁路 (48 字节 unrolled for-loop, 合成后约 48×8 = 384 级 XOR 链) | ~5-8 ns (est) | **中** (200MHz 下可能收束不足; 建议在 100MHz 下评估) |
| `packet_data` 组装 (12 路 header + ICRC → 512-bit MUX) | ~2-3 ns     | 低       |
| `pcie_wr_data` 输出 (DMA writer BE 移位器, `data << (bytes_left*8)`) | ~2 ns       | 低       |
| `payload_wr_data→Payload BRAM write` 512-bit 写 | 1 cycle     | 低 (100MHz 下) |

**主要风险**: `icrc_comb` 组合逻辑长度在 200MHz 目标频率下可能成为关键路径。如果 `CRC_BYPASS_THRESH` 改为 0 (禁用旁路)，此路径消失，仅剩 1 字节/周期的流水线 LFSR (时序充裕)。

---

## 4. 结论

| 资源类型 | 总量      | K325T 可用 | 使用率 |
|----------|-----------|------------|--------|
| BRAM36   | **937**   | 445        | **211% (超标)** |
| LUT      | ~8,800    | 203,800    | 4.3%   |
| FF       | ~7,300    | 407,600    | 1.8%   |

BRAM 严重超限 — **仅 Payload BRAM 一项即 910 block, 必须裁剪** (深度降至 2048 可省至 29 block)。LUT/FF 充裕。