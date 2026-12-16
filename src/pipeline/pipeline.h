/* SPDX-License-Identifier: MIT */
/*
 * 流水线: 摄像头采集 -> RKNN 推理 -> RTSP 推流
 *
 *   采集线程  : V4L2 取帧, 转 RGB24, 写入 "最新帧" 槽位
 *   推理线程  : letterbox -> NPU 推理 -> YOLOv5 后处理, 写入 "最新结果" 槽位
 *   推流线程  : 取最新帧, 画框, 转 NV12 经 MPP 硬编, 推给 RTSP 服务器
 *
 * 槽位只保留最新一帧 (新帧覆盖旧帧), 因此慢的环节不会拖慢其他线程,
 * 也无需无界队列。
 *
 * 【移植时额外修改】推流段由 GStreamer (gst-rtsp-server + mpph264enc + appsrc)
 * 换成 手写 RtspServer + MppEncoder (移植自 rk3568_video - claude 工程),
 * PipelineOptions 里的 encoder/encoder_props 相应替换为 bitrate_bps/gop。
 */

#ifndef PIPELINE_H
#define PIPELINE_H

#include <string>

struct PipelineOptions {
    /* 摄像头: 实际分辨率/帧率以驱动协商结果为准 */
    std::string device = "/dev/video0";
    int width = 1280;
    int height = 720;
    int fps = 30;

    /* 模型 */
    std::string model_path;           /* 必填: .rknn 文件路径 */
    std::string labels_path;          /* 可选: 类别名文件, 每行一个 */
    float conf_threshold = 0.3f;
    float nms_threshold = 0.45f;
    bool apply_sigmoid = true;        /* 模型输出为 logit 时为 true; 已融合 sigmoid 时为 false */
    bool model_expects_bgr = false;   /* 模型输入为 BGR 时为 true (默认按 RGB 送入) */

    /* RTSP */
    bool enable_rtsp = true;
    int rtsp_port = 8554;
    std::string rtsp_mount = "/live";
    /*
     * 【移植时额外修改】原版这里把 GStreamer 编码器名/properties 透传给
     * gst-rtsp-server (encoder="mpph264enc", encoder_props="bps=.. gop=..")。
     * 换成手写 RTSP + MPP 硬编后, 改为直接给 MppEncoder 两个参数:
     *   bitrate_bps 目标码率 (bit/s, CBR)
     *   gop         关键帧间隔 (帧数)
     */
    int bitrate_bps = 4000000;
    int gop = 30;
};

/* 运行流水线, 返回 0 正常退出, 非 0 表示出错 */
int run_pipeline(const PipelineOptions &opt);

#endif /* PIPELINE_H */
