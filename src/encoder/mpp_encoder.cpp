/* SPDX-License-Identifier: MIT */
/*
 * mpp_encoder.cpp — Rockchip MPP H.264 硬件编码器封装实现
 *
 * 来源: 移植自 rk3568_video - claude 的 src/encoder.cpp (setupEncoder /
 *       encodeFrame / cleanup)。MPP 调用序列、编码参数项与原版保持一致。
 *
 * 【移植时额外修改】逐项说明:
 *   1. 构造不再接收 FrameRingBuffer, 去掉 encoderLoop 线程/日志统计:
 *      本文件只提供"初始化 + 编码单帧 + 回调", 线程由 pipeline 的 output 线程驱动。
 *   2. 分辨率/stride/帧率/码率/GOP 全部来自 init() 参数, 不再引用编译期
 *      常量 Config::WIDTH/HEIGHT/STRIDE_WIDTH/STRIDE_HEIGHT/FPS/ENCODER_FRAME_SIZE。
 *   3. bps_max / bps_min 由固定 4500000 / 3500000 改为按 bitrate ±12.5%
 *      计算 (与原版 4Mbps 时 4.5M/3.5M 的取值比例一致, 但适配任意码率)。
 *   4. 输入缓冲改用 init() 创建并持有的独立 MppBufferGroup (原版成员
 *      buf_group_ 从未初始化, 实际走的是 mpp_buffer_get(nullptr,...) 默认组),
 *      并在 release() 中释放。
 *   5. 原始 NV12 (紧凑排列) -> stride 对齐缓冲的拷贝逻辑与原版相同.
 *   6. encode() 返回 bool; encode_get_packet 返回 OK 但 packet 为空时
 *      (MPP 内部缓冲暂未吐包) 视为成功且不回调, 不算错误。
 *   7. 日志由 LOG_INFO/LOG_WARN/LOG_ERROR 宏改为本文件内的 fprintf(stderr) 宏。
 */

#include "mpp_encoder.h"

#include <cstdio>
#include <cstring>

/* 本文件日志宏【移植时额外修改】: 替代原工程的 LOG_* 宏 (依赖 common.h) */
#define MPP_INFO(fmt, ...)  fprintf(stderr, "[MPP][INFO ] " fmt "\n", ##__VA_ARGS__)
#define MPP_WARN(fmt, ...)  fprintf(stderr, "[MPP][WARN ] " fmt "\n", ##__VA_ARGS__)
#define MPP_ERROR(fmt, ...) fprintf(stderr, "[MPP][ERROR] " fmt "\n", ##__VA_ARGS__)

MppEncoder::MppEncoder()
    : mpp_ctx_(nullptr)
    , mpp_api_(nullptr)
    , buf_group_(nullptr)
    , width_(0)
    , height_(0)
    , stride_w_(0)
    , stride_h_(0)
    , fps_(0)
    , bitrate_bps_(0)
    , gop_(0)
    , force_idr_pending_(false)
{
}

MppEncoder::~MppEncoder() {
    release();
}

/*
 * init — 创建 MPP 上下文、初始化为 H.264 编码器、应用参数、创建缓冲组
 * 【移植时额外修改】原版 init() 无参数, 参数取自 Config:: 编译期常量;
 *                   这里改为运行时传入, 并在函数内校验、计算 stride。
 */
bool MppEncoder::init(int width, int height, int fps, int bitrate_bps, int gop) {
    if (mpp_ctx_) {
        MPP_WARN("编码器已初始化, 先释放旧实例");
        release();
    }

    if (width < 16 || height < 16 || fps <= 0 || bitrate_bps <= 0 || gop <= 0) {
        MPP_ERROR("init 参数非法: %dx%d@%d, bitrate=%d, gop=%d",
                  width, height, fps, bitrate_bps, gop);
        return false;
    }

    // 保存运行时参数; stride 按 16 对齐 (1080 -> 1088), 原版是编译期常量
    width_       = width;
    height_      = height;
    stride_w_    = (width  + 15) & ~15;
    stride_h_    = (height + 15) & ~15;
    fps_         = fps;
    bitrate_bps_ = bitrate_bps;
    gop_         = gop;

    // ---- 1. 创建 MPP 上下文 ----
    // mpp_create 会分配 MppCtx (编码器上下文) 和 MppApi (方法表)
    MPP_RET ret = mpp_create(&mpp_ctx_, &mpp_api_);
    if (ret != MPP_OK) {
        MPP_ERROR("mpp_create 失败: %d", ret);
        mpp_ctx_ = nullptr;
        mpp_api_ = nullptr;
        return false;
    }

    // ---- 2. 初始化为 H.264 编码器 ----
    // MPP_CTX_ENC = 编码模式; MPP_VIDEO_CodingAVC = H.264
    ret = mpp_init(mpp_ctx_, MPP_CTX_ENC, MPP_VIDEO_CodingAVC);
    if (ret != MPP_OK) {
        MPP_ERROR("mpp_init 失败: %d", ret);
        release();
        return false;
    }

    // ---- 3. 配置编码参数 ----
    if (!setup_encoder()) {
        release();
        return false;
    }

    // ---- 4. 创建独立输入缓冲组【移植时额外修改】 ----
    // 原版用 mpp_buffer_get(nullptr, ...) 走默认全局缓冲组; 这里显式建立
    // 本编码器专属的组, 编码结束 release() 时一起销毁, 避免缓冲泄漏。
    ret = mpp_buffer_group_get_internal(&buf_group_, MPP_BUFFER_TYPE_ION);
    if (ret != MPP_OK || !buf_group_) {
        MPP_ERROR("mpp_buffer_group_get_internal 失败: %d", ret);
        buf_group_ = nullptr;
        release();
        return false;
    }

    MPP_INFO("H.264 硬件编码器初始化完成: %dx%d, stride=%dx%d, %dfps, %d bps CBR, GOP=%d",
             width_, height_, stride_w_, stride_h_, fps_, bitrate_bps_, gop_);
    return true;
}

/*
 * setup_encoder — 配置 MPP 编码参数
 * 流程: mpp_enc_cfg_init -> control(MPP_ENC_GET_CFG) -> 逐项 set ->
 *       control(MPP_ENC_SET_CFG) -> control(MPP_ENC_SET_HEADER_MODE)
 * 【移植时额外修改】配置值与原版逐项一致, 只是数值来源由 Config:: 改为成员变量;
 *                   改为返回 bool (原版返回 int, 0 成功)。
 */
bool MppEncoder::setup_encoder() {
    MppEncCfg cfg = nullptr;
    MPP_RET ret = mpp_enc_cfg_init(&cfg);
    if (ret != MPP_OK) {
        MPP_ERROR("mpp_enc_cfg_init 失败: %d", ret);
        return false;
    }

    // 先取默认配置, 再在默认配置基础上修改
    ret = mpp_api_->control(mpp_ctx_, MPP_ENC_GET_CFG, cfg);
    if (ret != MPP_OK) {
        MPP_ERROR("MPP_ENC_GET_CFG 失败: %d", ret);
        mpp_enc_cfg_deinit(cfg);
        return false;
    }

    // ---- prep: 输入视频参数 ----
    mpp_enc_cfg_set_s32(cfg, "prep:width",      width_);
    mpp_enc_cfg_set_s32(cfg, "prep:height",     height_);
    mpp_enc_cfg_set_s32(cfg, "prep:hor_stride", stride_w_);
    mpp_enc_cfg_set_s32(cfg, "prep:ver_stride", stride_h_);
    // NV12 (Semi-Planar): Y 平面 + UV 交错平面
    mpp_enc_cfg_set_s32(cfg, "prep:format",     MPP_FMT_YUV420SP);

    // ---- rc: 码率控制 ----
    // CBR 适合网络推流, 码率稳定
    mpp_enc_cfg_set_s32(cfg, "rc:mode", MPP_ENC_RC_MODE_CBR);
    // 【移植时额外修改】bps_max/min 由目标码率按 ±12.5% 算出
    // (原版固定 4000000 / 4500000 / 3500000)
    mpp_enc_cfg_set_s32(cfg, "rc:bps_target", bitrate_bps_);
    mpp_enc_cfg_set_s32(cfg, "rc:bps_max",    bitrate_bps_ + bitrate_bps_ / 8);
    mpp_enc_cfg_set_s32(cfg, "rc:bps_min",    bitrate_bps_ - bitrate_bps_ / 8);

    // 帧率: fps_in = fps_out = fps_ / 1
    mpp_enc_cfg_set_s32(cfg, "rc:fps_in_flex",    0);
    mpp_enc_cfg_set_s32(cfg, "rc:fps_in_num",     fps_);
    mpp_enc_cfg_set_s32(cfg, "rc:fps_in_denorm",  1);
    mpp_enc_cfg_set_s32(cfg, "rc:fps_out_flex",   0);
    mpp_enc_cfg_set_s32(cfg, "rc:fps_out_num",    fps_);
    mpp_enc_cfg_set_s32(cfg, "rc:fps_out_denorm", 1);

    // GOP: 多少个编码帧一个 I 帧
    mpp_enc_cfg_set_s32(cfg, "rc:gop", gop_);

    // ---- codec: H.264 参数 ----
    // High Profile (100) + Level 4.1 (41) —— 与 rtsp_server.cpp SDP 里的
    // profile-level-id=640029 对应, 改这里要同步改 SDP
    mpp_enc_cfg_set_s32(cfg, "codec:id",       MPP_VIDEO_CodingAVC);
    mpp_enc_cfg_set_s32(cfg, "h264:profile",   100);
    mpp_enc_cfg_set_s32(cfg, "h264:level",     41);
    mpp_enc_cfg_set_s32(cfg, "h264:cabac_en",  1);
    mpp_enc_cfg_set_s32(cfg, "h264:trans8x8",  1);

    // ---- 应用配置 ----
    ret = mpp_api_->control(mpp_ctx_, MPP_ENC_SET_CFG, cfg);
    if (ret != MPP_OK) {
        MPP_ERROR("MPP_ENC_SET_CFG 失败: %d", ret);
        mpp_enc_cfg_deinit(cfg);
        return false;
    }

    // 每个 IDR 帧前都带 SPS/PPS, 新客户端(PLAY 时强制 IDR) 才能立刻解码
    MppEncHeaderMode header_mode = MPP_ENC_HEADER_MODE_EACH_IDR;
    ret = mpp_api_->control(mpp_ctx_, MPP_ENC_SET_HEADER_MODE, &header_mode);
    if (ret != MPP_OK) {
        MPP_WARN("MPP_ENC_SET_HEADER_MODE 失败: %d (非致命)", ret);
    }

    mpp_enc_cfg_deinit(cfg);
    return true;
}

/*
 * encode — 编码一帧 NV12
 * 流程: 处理 force_idr 标志 -> 取 MppBuffer -> 拷贝到 stride 对齐布局 ->
 *       组 MppFrame -> encode_put_frame -> encode_get_packet -> 回调 -> 释放
 * 【移植时额外修改】原版 encodeFrame(const Frame&) 返回 int(0 成功);
 *                   这里改为 encode(nv12, nv12_size, pts_us) 返回 bool,
 *                   缓冲区从成员 buf_group_ 分配, 回调签名中 pts 直接透传 pts_us。
 */
bool MppEncoder::encode(const uint8_t *nv12, size_t nv12_size, int64_t pts_us) {
    if (!mpp_ctx_ || !mpp_api_) {
        MPP_ERROR("encode 时编码器未初始化");
        return false;
    }
    if (!nv12) {
        MPP_ERROR("encode 输入为空");
        return false;
    }

    // 紧凑 NV12 大小 = width*height*3/2
    const size_t need = (size_t)width_ * (size_t)height_ * 3 / 2;
    if (nv12_size < need) {
        MPP_ERROR("输入帧过小: %zu < %zu", nv12_size, need);
        return false;
    }

    // ---- 0. 处理"下一帧强制 IDR"请求 (在调用 encode 的同一线程里调 control) ----
    if (force_idr_pending_.exchange(false)) {
        MPP_RET idr_ret = mpp_api_->control(mpp_ctx_, MPP_ENC_SET_IDR_FRAME, nullptr);
        if (idr_ret != MPP_OK) {
            MPP_WARN("MPP_ENC_SET_IDR_FRAME 失败: %d (非致命)", idr_ret);
        }
    }

    // ---- 1. 分配 MppBuffer (来自本编码器自己的缓冲组) ----
    const size_t buf_size = (size_t)stride_w_ * (size_t)stride_h_ * 3 / 2;
    MppBuffer mpp_buf = nullptr;
    MPP_RET ret = mpp_buffer_get(buf_group_, &mpp_buf, buf_size);
    if (ret != MPP_OK || !mpp_buf) {
        MPP_ERROR("mpp_buffer_get 失败: %d", ret);
        return false;
    }

    // 把紧凑 NV12 重排到 stride 对齐缓冲; 右侧/底部 padding 填中性值
    // (Y=16 黑, UV=128 无色度), 与原版一致
    uint8_t *dst = static_cast<uint8_t *>(mpp_buffer_get_ptr(mpp_buf));
    if (!dst) {
        MPP_ERROR("mpp_buffer_get_ptr 返回空");
        mpp_buffer_put(mpp_buf);
        return false;
    }
    memset(dst, 16, (size_t)stride_w_ * (size_t)stride_h_);
    memset(dst + (size_t)stride_w_ * (size_t)stride_h_, 128, buf_size / 2);

    const uint8_t *src_y  = nv12;
    const uint8_t *src_uv = nv12 + (size_t)width_ * (size_t)height_;
    uint8_t *dst_y  = dst;
    uint8_t *dst_uv = dst + (size_t)stride_w_ * (size_t)stride_h_;

    for (int y = 0; y < height_; y++) {
        memcpy(dst_y + (size_t)y * stride_w_,
               src_y + (size_t)y * width_,
               (size_t)width_);
    }
    for (int y = 0; y < height_ / 2; y++) {
        memcpy(dst_uv + (size_t)y * stride_w_,
               src_uv + (size_t)y * width_,
               (size_t)width_);
    }

    // ---- 2. 创建 MppFrame 并设置参数 ----
    MppFrame mpp_frm = nullptr;
    mpp_frame_init(&mpp_frm);
    mpp_frame_set_width(mpp_frm,       width_);
    mpp_frame_set_height(mpp_frm,      height_);
    mpp_frame_set_hor_stride(mpp_frm,  stride_w_);
    mpp_frame_set_ver_stride(mpp_frm,  stride_h_);
    mpp_frame_set_fmt(mpp_frm,         MPP_FMT_YUV420SP);
    mpp_frame_set_buffer(mpp_frm,      mpp_buf);
    mpp_frame_set_pts(mpp_frm,         pts_us);

    // ---- 3. 送入编码器 ----
    ret = mpp_api_->encode_put_frame(mpp_ctx_, mpp_frm);
    if (ret != MPP_OK) {
        MPP_ERROR("encode_put_frame 失败: %d", ret);
        mpp_frame_deinit(&mpp_frm);
        mpp_buffer_put(mpp_buf);
        return false;
    }

    // ---- 4. 取出编码后的 H.264 数据包 ----
    MppPacket packet = nullptr;
    ret = mpp_api_->encode_get_packet(mpp_ctx_, &packet);
    if (ret != MPP_OK) {
        MPP_ERROR("encode_get_packet 失败: %d", ret);
        mpp_frame_deinit(&mpp_frm);
        mpp_buffer_put(mpp_buf);
        return false;
    }

    // ---- 5. 回调交出码流 ----
    if (packet) {
        const uint8_t *pkt_data = static_cast<const uint8_t *>(mpp_packet_get_pos(packet));
        size_t pkt_size = mpp_packet_get_length(packet);
        int64_t pkt_pts = mpp_packet_get_pts(packet);

        // 是否关键帧: 从 MPP meta 的 KEY_OUTPUT_INTRA 取
        bool keyframe = false;
        MppMeta meta = mpp_packet_get_meta(packet);
        if (meta) {
            int32_t is_intra = 0;
            mpp_meta_get_s32(meta, KEY_OUTPUT_INTRA, &is_intra);
            keyframe = (is_intra != 0);
        }

        if (callback_ && pkt_data && pkt_size > 0) {
            callback_(pkt_data, (int)pkt_size, pkt_pts, keyframe);
        }

        mpp_packet_deinit(&packet);
    }

    // ---- 6. 释放本帧资源 ----
    mpp_frame_deinit(&mpp_frm);
    mpp_buffer_put(mpp_buf);
    return true;
}

/*
 * release — 释放 MPP 资源, 可重复调用
 * 【移植时额外修改】原版 cleanup() 只做 mpp_destroy + 缓冲组释放;
 *                   这里额外把成员清空, 并把日志级别改为 INFO。
 */
void MppEncoder::release() {
    if (mpp_ctx_) {
        mpp_destroy(mpp_ctx_);
        mpp_ctx_ = nullptr;
        mpp_api_ = nullptr;
    }
    if (buf_group_) {
        mpp_buffer_group_put(buf_group_);
        buf_group_ = nullptr;
    }
}
