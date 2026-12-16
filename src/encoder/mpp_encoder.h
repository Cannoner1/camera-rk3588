/* SPDX-License-Identifier: MIT */
/*
 * mpp_encoder.h — Rockchip MPP H.264 硬件编码器封装
 *
 * 来源: 移植自 rk3568_video - claude 的 include/encoder.h + src/encoder.cpp。
 * 把 NV12 帧交给 SoC 的 VPU (经 Rockchip MPP) 编码成 H.264 Annex-B 码流,
 * 编码结果通过回调交给 RtspServer::broadcast_frame()。
 *
 * 【移植时额外修改】(相对 rk3568_video 原版的改动)
 *   1. 去掉 FrameRingBuffer / Frame / common.h 依赖, 不再自带编码线程:
 *      输入改为 encode(nv12_ptr, nv12_size, pts_us), 由调用方 (本工程 output 线程)
 *      驱动, 编码结果通过 set_callback() 注册的回调返回。
 *   2. 分辨率/帧率/码率/GOP 由编译期常量 Config:: 改为 init() 运行时传入
 *      (本工程宽高帧率是摄像头驱动协商出来的); stride 也在 init 时按 16 对齐算。
 *   3. 缓冲区从"每帧 mpp_buffer_get(nullptr, ...)"改成使用 init() 时创建的
 *      独立 MppBufferGroup (原版 buf_group_ 成员从未初始化)。
 *   4. 编码接口由 Multi-callback 的 encodeLoop 拆出单独的 encode() 单帧函数,
 *      返回 bool 便于上层统计失败。
 *
 * MPP 编码流程:
 *   1. mpp_create()   创建 MPP 上下文
 *   2. mpp_init()     初始化为编码器模式 (MPP_CTX_ENC, H.264)
 *   3. 配置编码参数 (分辨率/stride/码率/帧率/GOP/profile)
 *   4. 每帧: 取 MppBuffer -> 填 NV12 -> encode_put_frame -> encode_get_packet -> 回调
 *
 * 线程模型:
 *   - encode() 只能在单个线程 (output 线程) 调用, MPP API 不保证跨线程安全;
 *   - request_idr() 可在任意线程调用 (只置一个 atomic 标志),
 *     encode() 在下一帧开头自行消费该标志并调 MPP_ENC_SET_IDR_FRAME。
 */

#ifndef MPP_ENCODER_H
#define MPP_ENCODER_H

#include <rockchip/mpp_buffer.h>
#include <rockchip/mpp_frame.h>
#include <rockchip/mpp_packet.h>
#include <rockchip/rk_mpi.h>

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <utility>

class MppEncoder {
public:
    /*
     * 编码完成回调
     * @param data     H.264 Annex-B 码流 (含 start code, 指向 MPP 内部缓冲,
     *                 回调返回后失效, 需要保存请自行拷贝)
     * @param size     字节数
     * @param pts_us   显示时间戳 (微秒)
     * @param keyframe 是否关键帧 (IDR)
     */
    using PacketCallback = std::function<void(const uint8_t *data, int size,
                                              int64_t pts_us, bool keyframe)>;

    MppEncoder();
    ~MppEncoder();

    MppEncoder(const MppEncoder &) = delete;
    MppEncoder &operator=(const MppEncoder &) = delete;

    /*
     * init — 创建 MPP 编码器并应用参数 (失败返回 false)
     * @param width       输入宽 (像素, 偶数)
     * @param height      输入高 (像素, 偶数)
     * @param fps         帧率
     * @param bitrate_bps 目标码率 (bit/s)
     * @param gop         关键帧间隔 (帧数)
     */
    bool init(int width, int height, int fps, int bitrate_bps, int gop);

    /* 注册编码完成回调 (须在 encode() 调用之前设置) */
    void set_callback(PacketCallback cb) { callback_ = std::move(cb); }

    /*
     * encode — 编码一帧 NV12
     * @param nv12      紧凑排列的 NV12 (Y 平面 width*height + UV 交错平面 width*height/2)
     * @param nv12_size 缓冲长度, 不足 width*height*3/2 时返回 false
     * @param pts_us    显示时间戳 (微秒), 会原样带到输出回调
     */
    bool encode(const uint8_t *nv12, size_t nv12_size, int64_t pts_us);

    /* 请求下一帧编码为 IDR (线程安全, 仅置标志; 由下一次 encode() 消费) */
    void request_idr() { force_idr_pending_.store(true); }

    /* 释放 MPP 资源 (析构时也会自动调用, 可重复调用) */
    void release();

private:
    bool setup_encoder();

    // ---- MPP 句柄 ----
    MppCtx mpp_ctx_;
    MppApi *mpp_api_;
    MppBufferGroup buf_group_;

    // ---- 运行时参数 ----
    int width_;
    int height_;
    int stride_w_;      // 水平步长, 16 对齐
    int stride_h_;      // 垂直步长, 16 对齐 (1080 -> 1088)
    int fps_;
    int bitrate_bps_;
    int gop_;

    // ---- 输出回调与强制 IDR 标志 ----
    PacketCallback callback_;
    std::atomic<bool> force_idr_pending_;
};

#endif /* MPP_ENCODER_H */
