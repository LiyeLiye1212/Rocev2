# FPGA RDMA RoCEv2 NIC — BRAM 资源估算

## 目标器件 (参考)
- **Xilinx 7 Series**: XC7K325T / XC7K410T (每 36Kb BRAM block = 1 个 BRAM36, 或拆成 2×BRAM18)
- **Xilinx UltraScale**: XCVU9P (每 36Kb BRAM block = 1 个 BRAM36)

内存容量公式 (XPM SDPRAM, Wx_D_W):
  `BRAMs = ceil(MEMORY_SIZE / 36K)`, 其中 36K = 36864 bits

---

## 1. QP Context BRAM (主)
- **实例**: `rdma_nic_top.u_qpctx_bram`
- **深度**: QPCTX_DEPTH = 256
- **宽度**: NET_INFO_WIDTH = 192 bits
- **总容量**: 256 × 192 = 49,152 bits
- **BRAM36 占用**: ceil(49152 / 36864) = **2 blocks**
- **原语**: 简单双口 (Port A 写, Port B 读)
- **风险**: 低。顺序地址即可满足。

---

## 2. QP Context BRAM (镜像)
- **实例**: `rdma_nic_top.u_qpctx_bram_mirror`
- **与主 BRAM 同步写入**, Port B 独立给 packet_builder 读
- **深度/宽度**: 同主 BRAM
- **BRAM36 占用**: **2 blocks**
- **备注**: 镜像 BRAM 增加了 2× 资源, 但消除了 requester/responder 读口争用。若面积受限可删除镜像, 改为 packet_builder 使用主 BRAM 的缓冲读 (增加 1 拍延迟)。

---

## 3. Payload BRAM
- **实例**: `rdma_nic_top.u_pb_payload_bram`
- **深度**: 65536 (16-bit addr)
- **宽度**: 512 bits
- **总容量**: 65536 × 512 = 33,554,432 bits
- **BRAM36 占用**: ceil(33554432 / 36864) = **910 blocks**
- **原语**: 简单双口 (Port A 外部写, Port B packet_builder 读)
- **风险**: **高** — 这是设计中最大的 BRAM 消耗源。
  - 65536×512 需要 ~910 个 BRAM36, 远超 K325T (445 BRAM36) 和 K410T (795 BRAM36)。
  - **必须裁剪**: 若仅需支持小包测试, 将深度降至 2048 (地址 11 bit), 则仅需 ceil(2048×512/36K) = **29 blocks**。

---

## 4. MPT BRAM
- **实例**: `rdma_top.u_mpt_bram`
- **深度**: MPT_DEPTH = 256
- **宽度**: 256 bits
- **总容量**: 256 × 256 = 65,536 bits
- **BRAM36 占用**: ceil(65536 / 36864) = **2 blocks**
- **风险**: 低

---

## 5. MTT Segment BRAM
- **实例**: `rdma_top.u_mttseg_bram`
- **深度**: MPT_DEPTH × MAX_MTT_SEGMENTS = 256 × 8 = 2048
- **宽度**: 128 bits
- **总容量**: 2048 × 128 = 262,144 bits
- **BRAM36 占用**: ceil(262144 / 36864) = **8 blocks**
- **风险**: 低

---

## 6. MTT BRAM
- **实例**: `rdma_top.u_mtt_bram`
- **深度**: MTT_DEPTH = 4096
- **宽度**: 64 bits
- **总容量**: 4096 × 64 = 262,144 bits
- **BRAM36 占用**: ceil(262144 / 36864) = **8 blocks**
- **风险**: 低

---

## 7. proc_ack Expected PSN BRAM
- **实例**: `rdma_nic_top.u_proc_ack` 内 (参数化深度 EXP_PSN_DEPTH, 默认 256)
- **宽度**: 推测 32 bits (PSN + flags)
- **BRAM36 占用**: ceil(256 × 32 / 36864) = **1 block**
- **风险**: 低

---

## 8. pkt_send CAM / KV BRAM
- **实例**: `rdma_nic_top.u_pkt_send` 内 (KV_MAXNUM=32)
- **宽度**: WQE entry ≈ 128 + 16 = 144 bits
- **BRAM36 占用**: ceil(32 × 144 / 36864) = **1 block**
- **风险**: 低

---

## 9. pkt_timeout_check 内部 BRAM
- **实例**: `rdma_nic_top.u_pkt_timeout_check` (FIFO_DEPTH=256, QPN×128 entries)
- **宽度**: ~80 bits (QPN + s_una + s_nxt + timestamp)
- **BRAM36 占用**: ceil(256 × 80 / 36864) = **1 block**
- **风险**: 低

---

## 10. rdma_cm 内部 FIFO
- **实例**: `rdma_nic_top.u_rdma_cm` (FIFO_DEPTH=256)
- **宽度**: ~256 bits
- **BRAM36 占用**: ceil(256 × 256 / 36864) = **2 blocks**
- **风险**: 低

---

# 汇总表

| 模块                   | BRAM36 数量 | 备注                               |
|------------------------|-------------|------------------------------------|
| QP Context (主)        | 2           |                                    |
| QP Context (镜像)      | 2           | 可删除以节省 2 blocks               |
| Payload BRAM           | **910**     | **必须裁剪深度 (→29)**              |
| MPT                    | 2           |                                    |
| MTT Segment            | 8           |                                    |
| MTT                    | 8           |                                    |
| proc_ack Exp PSN       | 1           |                                    |
| pkt_send KV            | 1           |                                    |
| pkt_timeout_check      | 1           |                                    |
| rdma_cm FIFO           | 2           |                                    |
| **合计 (原)**          | **937**     | 超标 K410T (795), 严重超标 K325T (445) |
| **合计 (Payload → 2048)** | **56**  | K325T 可承载, 余量充裕              |
| **合计 (Payl + 删镜像)**  | **54**  | 最紧凑配置                          |

---

# BRAM packing 方案建议

1. **Payload BRAM**:
   - 将 `u_pb_payload_bram` 深度从 65536 降至 2048 (addr 11 bit), 同时添加软件可编程的 `payload_base` 偏移寄存器。
   - 若需大缓冲区, 使用 **DDR 内存** 作为 Packet Buffer, BRAM 仅做小 capacity cache.

2. **QP Context 镜像删除**:
   - 删除 `u_qpctx_bram_mirror`, 改为 `packet_builder` 直接使用 `u_qpctx_bram` 的独立读口 (把 Port B 扩展到两个 MUX 共享, 或增加 1 拍缓存)。
   - 节省 2×BRAM36.

3. **MTT 深度裁剪**:
   - 当前 4096 entries × 64-bit = 32 KB 物理页表。
   - 对于玩具/verification 阶段, 512 entries (512×64=4KB) 即可覆盖 2 MB 物理内存。
   - MTT_DEPTH=512 → BRAM 从 8 降至 **1 block**.

4. **MR 项压缩**:
   - MPT 256 项 对玩具足够; MTTseg 2048 项可降至 512 项, 节省 6 blocks.

---

# 最终推荐配置 (K325T)

| 参数                  | 原值   | 建议值 | BRAM36 |
|-----------------------|--------|--------|--------|
| Payload BRAM depth    | 65536  | 2048   | 29     |
| QP Context mirror     | 有     | 删除   | 0      |
| MTT_DEPTH             | 4096   | 512    | 1      |
| MAX_MTT_SEGMENTS      | 8      | 4      | 4      |
| MPT_DEPTH             | 256    | 256    | 2      |
| QPCTX_DEPTH           | 256    | 256    | 2      |
| **合计**              |        |        | **~42** |

42 BRAM36 占 K325T 总量(445) 的 **9.4%**, 剩余 90% 可供其他逻辑使用。

---

# 时序风险

- Payload BRAM 512-bit 宽口在 200 MHz+ 时需检查写恢复时间。
- MPT/MTTseq/MTT 串联 3 次 BRAM 读 (每个 1 拍延迟) 在 WRITE 路径形成 3 拍流水线, 不影响吞吐但增加 latency。
- 镜像 BRAM 消除 packet_builder 和 responder 的读争用, 但删除后需评估仲裁延迟。

---

# 结论

当前 Payload BRAM (65536×512=910 BRAM36) 是最大瓶颈, 必须裁剪。
其他 BRAM 总和仅 27 blocks, 对目标器件无压力。
裁剪后 42 BRAM36 足够部署在 K325T 上。