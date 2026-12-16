/* SPDX-License-Identifier: MIT */
/*
 * rtp_packetizer.h — H.264 Annex-B -> RTP 打包工具（无状态接口）
 *
 * 来源: 移植自 rk3568_video - claude 的 include/rtp_packetizer.h + src/rtp_packetizer.cpp,
 *       用于替代 gst-rtsp-server: 手写 RTSP 协议之外, RTP 包也自己打。
 *
 * 【移植时额外修改】
 *   原文件 #include "common.h" 并引用 Config::RTP_MAX_PAYLOAD;
 *   本工程没有那份 common.h, 这里改为在 Rtp 命名空间内自定义 RTP_MAX_PAYLOAD 常量。
 *   其余 NAL 拆分 / FU-A 分片 / RTP 头组装逻辑与原文件一致。
 *
 * 把"NAL 拆分 + FU-A 分片 + RTP 头组装"做成无状态的工具函数,
 * 调用方 (RtspSession) 注入 sendFn 决定怎么把单个 RTP 包真正发出去。
 *
 * 数据处理流程:
 *
 *   H.264 Annex-B 码流
 *   ┌──────────────────────────────────────────────┐
 *   │ 00 00 00 01 [SPS] 00 00 00 01 [PPS]         │
 *   │ 00 00 00 01 [IDR Slice]                      │
 *   └──────────────────────────────────────────────┘
 *         ↓ 按 start code 拆分成独立 NAL
 *   ┌─────────┐  ┌─────────┐  ┌──────────────┐
 *   │   SPS   │  │   PPS   │  │  IDR Slice   │
 *   └─────────┘  └─────────┘  └──────────────┘
 *         ↓ 每个 NAL:
 *             ≤1400B → Single NAL Unit Mode
 *             >1400B → FU-A 分片
 *         ↓ 组装 RTP 头 (V=2, PT=96, M 位、Seq、Timestamp、SSRC)
 *         ↓ 调 sendFn(pkt, len)
 *
 * RTP 头结构 (12 bytes, RFC 3550):
 *   Byte 0: V=2,P=0,X=0,CC=0 → 0x80
 *   Byte 1: M(1bit) | PT=96(7bit)
 *   Byte 2-3: Sequence Number (大端)，每包 +1
 *   Byte 4-7: Timestamp (大端)，同一帧的所有包共享
 *   Byte 8-11: SSRC (大端)，标识 RTP 流
 *
 * FU-A 分片 (NAL > 1400B):
 *   FU Indicator (1B) = (原 NAL 头 & 0x60) | 28
 *   FU Header    (1B) = (原 NAL 类型 & 0x1F) | S<<7 | E<<6
 *   分片数据
 */

#ifndef RTP_PACKETIZER_H
#define RTP_PACKETIZER_H

#include <cstdint>
#include <functional>

namespace Rtp {

/*
 * 【移植时额外修改】单个 RTP 包最大负载 (原工程在 common.h 的 Config 命名空间里定义)
 * MTU=1500 减去 IP(20)/UDP(8)/RTP(12) 头, 留 1400 字节, 避免 IP 分片。
 */
constexpr int RTP_MAX_PAYLOAD = 1400;

/*
 * 每个 RTP 流 (每个客户端) 独立的可变状态。
 *
 * 注意: timestamp 不放在这里, 因为它由编码器 PTS 决定, 多客户端共享同一份。
 * seq 和 ssrc 必须 per-stream 独立 (RFC 3550 §5.1)。
 */
struct SessionState {
    uint16_t seq;     // RTP 包序号，每发一个包递增（自动 wrap-around）
    uint32_t ssrc;    // 同步源标识符，构造时随机生成，标识这条 RTP 流
};

/*
 * 把一个组装好的 RTP 包（含 12 字节头 + 负载）发出去的回调。
 *
 * @param pkt  完整 RTP 包数据（头 + 负载）
 * @param len  包总长度（12 + payload_size）
 */
using SendFn = std::function<void(const uint8_t *pkt, int len)>;

/*
 * packetizeFrame — 把一帧 H.264 Annex-B 数据切成多个 RTP 包并通过 sendFn 发出
 *
 * @param data       H.264 Annex-B 码流（含 start code 0x00000001 / 0x000001）
 * @param size       data 长度（字节）
 * @param timestamp  RTP 时间戳（90 kHz 时钟）。调用方按 pts_us * 9 / 100 算
 * @param state      每流独立的可变状态（seq 会被递增）
 * @param send       发包回调
 *
 * 行为:
 *   - 按 start code 把 data 拆成最多 32 个 NAL 单元
 *   - 每个 NAL ≤ 1400 字节: 作为 Single NAL Unit Mode 发一个 RTP 包
 *   - 每个 NAL > 1400 字节: FU-A 分片为多个 RTP 包
 *   - 这一帧最后一个 NAL 的最后一个分片设 marker=1
 */
void packetizeFrame(const uint8_t *data,
                    int size,
                    uint32_t timestamp,
                    SessionState &state,
                    const SendFn &send);

}  /* namespace Rtp */

#endif /* RTP_PACKETIZER_H */
