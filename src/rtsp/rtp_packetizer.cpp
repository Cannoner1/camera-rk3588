/* SPDX-License-Identifier: MIT */
/*
 * rtp_packetizer.cpp — H.264 -> RTP 打包实现
 *
 * 来源: 移植自 rk3568_video - claude 的 src/rtp_packetizer.cpp
 *
 * 【移植时额外修改】
 *   去掉原工程 #include "common.h" / LOG_TAG / Config::RTP_MAX_PAYLOAD 的依赖,
 *   改用 rtp_packetizer.h 里自带的 Rtp::RTP_MAX_PAYLOAD;
 *   其余打包逻辑与原文件逐行一致 (原实现已在 VLC/ffplay 上验证过)。
 */

#include "rtp_packetizer.h"

#include <cstring>

namespace Rtp {

namespace {

/*
 * 组装 RTP 头并通过 sendFn 发出
 *
 * @param payload       RTP 负载（NAL 数据 或 FU-A 分片）
 * @param payload_size  负载长度
 * @param marker        帧最后一个包为 true（M 位）
 * @param timestamp     RTP 时间戳（同一帧所有包相同）
 * @param state         seq 会递增；ssrc 只读
 * @param send          实际发包回调
 */
void sendRTPPacket(const uint8_t *payload, int payload_size, bool marker,
                   uint32_t timestamp, SessionState &state, const SendFn &send)
{
    /* 12 字节固定 RTP 头 + 最大负载, 栈上缓冲即可 */
    uint8_t packet[12 + RTP_MAX_PAYLOAD];

    // Byte 0: V=2, P=0, X=0, CC=0
    packet[0] = 0x80;

    // Byte 1: M | PT=96 (H.264 动态载荷类型)
    packet[1] = (marker ? 0x80 : 0x00) | 96;

    // Byte 2-3: Sequence Number (大端)
    packet[2] = (state.seq >> 8) & 0xFF;
    packet[3] = state.seq & 0xFF;
    state.seq++;  // uint16_t 自动 wrap

    // Byte 4-7: Timestamp (大端)
    packet[4] = (timestamp >> 24) & 0xFF;
    packet[5] = (timestamp >> 16) & 0xFF;
    packet[6] = (timestamp >> 8)  & 0xFF;
    packet[7] =  timestamp        & 0xFF;

    // Byte 8-11: SSRC (大端)
    packet[8]  = (state.ssrc >> 24) & 0xFF;
    packet[9]  = (state.ssrc >> 16) & 0xFF;
    packet[10] = (state.ssrc >> 8)  & 0xFF;
    packet[11] =  state.ssrc        & 0xFF;

    memcpy(packet + 12, payload, payload_size);

    send(packet, 12 + payload_size);
}

/*
 * 发送一个 NAL 单元: ≤1400B 走 Single NAL Unit Mode, 否则 FU-A 分片
 *
 * @param nal_data   NAL 数据（不含 start code，从 NAL 头字节开始）
 * @param nal_size   NAL 长度
 * @param is_last    本帧的最后一个 NAL 为 true（决定最后一个分片的 marker 位）
 * @param timestamp  RTP 时间戳
 * @param state      seq 状态
 * @param send       发包回调
 */
void sendNAL(const uint8_t *nal_data, int nal_size, bool is_last,
             uint32_t timestamp, SessionState &state, const SendFn &send)
{
    if (nal_size <= 0)
        return;

    if (nal_size <= RTP_MAX_PAYLOAD) {
        // ---- Single NAL Unit Mode ----
        sendRTPPacket(nal_data, nal_size, is_last, timestamp, state, send);
    } else {
        // ---- FU-A 分片 ----
        uint8_t nal_header   = nal_data[0];
        uint8_t nal_type     = nal_header & 0x1F;
        uint8_t nal_nri      = nal_header & 0x60;
        uint8_t fu_indicator = nal_nri | 28;  // FU-A 类型 = 28

        const uint8_t *payload = nal_data + 1;  // 跳过原 NAL 头
        int remaining = nal_size - 1;
        bool first = true;

        // 每个分片最大负载 = RTP_MAX_PAYLOAD - 2 (FU indicator + FU header)
        int max_frag = RTP_MAX_PAYLOAD - 2;

        while (remaining > 0) {
            int frag_size = (remaining > max_frag) ? max_frag : remaining;
            bool last_frag = (remaining <= max_frag);

            uint8_t fua_buf[RTP_MAX_PAYLOAD];
            fua_buf[0] = fu_indicator;

            uint8_t fu_header = nal_type;
            if (first)     fu_header |= 0x80;  // S: 分片起始
            if (last_frag) fu_header |= 0x40;  // E: 分片结束
            fua_buf[1] = fu_header;

            memcpy(fua_buf + 2, payload, frag_size);

            // marker 只在本帧最后一个 NAL 的最后一个分片设置
            bool marker = is_last && last_frag;
            sendRTPPacket(fua_buf, frag_size + 2, marker, timestamp, state, send);

            payload   += frag_size;
            remaining -= frag_size;
            first = false;
        }
    }
}

}  /* namespace */

/*
 * packetizeFrame — 对外接口
 */
void packetizeFrame(const uint8_t *data, int size, uint32_t timestamp,
                    SessionState &state, const SendFn &send)
{
    if (!data || size <= 0 || !send)
        return;

    // ---- 按 start code 拆分 NAL ----
    struct NALUnit {
        const uint8_t *data;
        int size;
    };

    // 一帧通常 ≤ 3 个 NAL（SPS + PPS + Slice）；32 足够
    NALUnit nals[32];
    int nal_count = 0;

    int i = 0;
    while (i < size - 3 && nal_count < 32) {
        bool found_4byte = (i < size - 3) &&
                           data[i] == 0x00 && data[i + 1] == 0x00 &&
                           data[i + 2] == 0x00 && data[i + 3] == 0x01;
        bool found_3byte = !found_4byte &&
                           data[i] == 0x00 && data[i + 1] == 0x00 &&
                           data[i + 2] == 0x01;

        if (found_4byte || found_3byte) {
            int sc_len = found_4byte ? 4 : 3;
            int nal_start = i + sc_len;

            // 找下一个 start code（或到末尾）
            int nal_end = size;
            for (int j = nal_start + 1; j < size - 2; j++) {
                if (data[j] == 0x00 && data[j + 1] == 0x00 &&
                    (data[j + 2] == 0x01 ||
                     (j + 3 < size && data[j + 2] == 0x00 && data[j + 3] == 0x01))) {
                    nal_end = j;
                    break;
                }
            }

            if (nal_end > nal_start) {
                nals[nal_count].data = data + nal_start;
                nals[nal_count].size = nal_end - nal_start;
                nal_count++;
            }

            i = nal_end;
        } else {
            i++;
        }
    }

    // ---- 逐 NAL 发送 ----
    for (int n = 0; n < nal_count; n++) {
        bool is_last = (n == nal_count - 1);
        sendNAL(nals[n].data, nals[n].size, is_last, timestamp, state, send);
    }
}

}  /* namespace Rtp */
