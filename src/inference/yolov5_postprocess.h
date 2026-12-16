/* SPDX-License-Identifier: MIT */
/*
 * YOLOv5 后处理 (decode + NMS)
 *
 * 支持 RKNN 常见两种输出布局:
 *   1) [1, 3*(5+nc), gh, gw]      (NCHW, 每 anchor 连续)
 *   2) [1, 3, gh, gw, 5+nc]       (NHWC, anchor 维在通道前)
 * stride 由 grid 尺寸推导 (net_w / gw), 类别数由 shape 推导。
 */

#ifndef YOLOV5_POSTPROCESS_H
#define YOLOV5_POSTPROCESS_H

#include "../common/detection.h"

#include <cstdint>
#include <vector>

/* 一个输出层的只读视图, 直接引用引擎里的 float32 数据 */
struct OutputTensor {
    const float *data = nullptr;
    uint32_t n_elems = 0;     /* 元素个数 */
    uint32_t n_dims = 0;      /* 维度个数 */
    uint32_t dims[8] = {0};   /* 各维大小 */
};

struct PostprocessOptions {
    float conf_threshold = 0.3f;  /* 置信度阈值 (目标概率 x 类别概率) */
    float nms_threshold = 0.45f;  /* NMS 的 IoU 阈值 */
    /* 模型输出为 logit 时置 true; 已在模型内融合 sigmoid 时置 false */
    bool apply_sigmoid = true;
    int max_detections = 100;     /* 最多保留的目标数 */
};

/* 输出的检测框坐标位于网络输入空间 (letterbox 之后), 调用方需自行映射回原图 */
void yolov5_postprocess(const std::vector<OutputTensor> &outputs,
                        int net_w, int net_h,
                        const PostprocessOptions &opt,
                        std::vector<Detection> *dets);

#endif /* YOLOV5_POSTPROCESS_H */
