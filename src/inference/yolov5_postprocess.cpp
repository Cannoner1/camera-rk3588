/* SPDX-License-Identifier: MIT */

#include "yolov5_postprocess.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace {

/* YOLOv5 默认 anchor (按 stride 对应, 每组 3 个 anchor 的宽高) */
const int kAnchors[3][6] = {
    {10, 13, 16, 30, 33, 23},      /* stride 8  */
    {30, 61, 62, 45, 59, 119},     /* stride 16 */
    {116, 90, 156, 198, 373, 326}, /* stride 32 */
};

inline float sigmoid(float x)
{
    return 1.0f / (1.0f + expf(-x));
}

/* 模型输出可能是 logit 也可能已经是概率, 由 apply_sigmoid 决定是否激活 */
inline float activate(float v, bool apply_sigmoid)
{
    return apply_sigmoid ? sigmoid(v) : v;
}

/* 两个框的交并比 */
float iou(const Detection &a, const Detection &b)
{
    float xx1 = std::max(a.x1, b.x1);
    float yy1 = std::max(a.y1, b.y1);
    float xx2 = std::min(a.x2, b.x2);
    float yy2 = std::min(a.y2, b.y2);

    float w = std::max(0.0f, xx2 - xx1);
    float h = std::max(0.0f, yy2 - yy1);
    float inter = w * h;

    float area_a = (a.x2 - a.x1) * (a.y2 - a.y1);
    float area_b = (b.x2 - b.x1) * (b.y2 - b.y1);
    float uni = area_a + area_b - inter;

    return uni > 0.0f ? inter / uni : 0.0f;
}

/* 一个输出层的解析结果 + 按布局取值的下标换算 */
struct LayerView {
    const float *data = nullptr;
    int gh = 0;                  /* 网格高 */
    int gw = 0;                  /* 网格宽 */
    int stride = 0;              /* 该层相对输入的步长 */
    int box = 0;                 /* 每个 anchor 的通道数 = 5 + nc */
    int nc = 0;                  /* 类别数 */
    bool channel_first = true;   /* true: [3, 5+nc, gh, gw]; false: [gh, gw, 3, 5+nc] */
    const int *anchors = nullptr;

    /* 取第 anchor 个 anchor 在网格点 (i,j) 上的第 k 个通道值 */
    inline float at(int anchor, int k, int i, int j) const
    {
        if (channel_first)
            return data[((size_t)(anchor * box + k) * gh + i) * gw + j];
        return data[(((size_t)(i * gw + j) * 3 + anchor) * box) + k];
    }
};

/*
 * 解析单个输出层的 shape, 推导 grid 尺寸 / stride / 类别数。
 * 解析不了 (非 YOLOv5 头) 返回 false, 由调用方跳过该层。
 */
bool parse_layer(const OutputTensor &t, int net_w, LayerView *view)
{
    if (!t.data || t.n_dims < 4)
        return false;

    int gh = 0, gw = 0, box = 0;
    bool channel_first = true;

    if (t.n_dims == 4 && t.dims[0] == 1) {
        /* [1, 3*(5+nc), gh, gw] : 通道维在前, 3 个 anchor 各占 (5+nc) 个通道 */
        int channels = (int)t.dims[1];
        gh = (int)t.dims[2];
        gw = (int)t.dims[3];
        if (channels % 3 != 0)
            return false;
        box = channels / 3;
        channel_first = true;
    } else if (t.n_dims == 5 && t.dims[0] == 1 && t.dims[1] == 3) {
        /* [1, 3, gh, gw, 5+nc] : anchor 维在通道前, 每个格子连续存 (5+nc) 个值 */
        gh = (int)t.dims[2];
        gw = (int)t.dims[3];
        box = (int)t.dims[4];
        channel_first = false;
    } else {
        return false;
    }

    /* box = 5 (cx,cy,w,h,obj) + 类别数; 少于 6 说明 shape 不对 */
    if (box < 6 || gh <= 0 || gw <= 0 || net_w % gw != 0)
        return false;

    /* stride 由 grid 反推, 不用写死 8/16/32 */
    int stride = net_w / gw;
    const int *anchors = nullptr;
    for (int s = 0; s < 3; s++) {
        if (kAnchors[s][0] != 0 && (8 << s) == stride)
            anchors = kAnchors[s];
    }
    if (!anchors)
        return false;

    view->data = t.data;
    view->gh = gh;
    view->gw = gw;
    view->stride = stride;
    view->box = box;
    view->nc = box - 5;
    view->channel_first = channel_first;
    view->anchors = anchors;
    return true;
}

/*
 * 遍历一个输出层的所有 anchor 与网格点, 解码出候选框。
 * 先用 obj 置信度做粗筛 (绝大多数格子在这里就被跳过), 再取最大类别概率。
 */
void decode_layer(const LayerView &lv, const PostprocessOptions &opt,
                  std::vector<Detection> *candidates)
{
    for (int a = 0; a < 3; a++) {          /* 3 个 anchor */
        for (int i = 0; i < lv.gh; i++) {  /* 网格行 */
            for (int j = 0; j < lv.gw; j++) {  /* 网格列 */
                float obj = activate(lv.at(a, 4, i, j), opt.apply_sigmoid);
                if (obj < opt.conf_threshold)
                    continue;

                /* 取概率最大的类别 */
                int best_cls = 0;
                float best_prob = -1.0f;
                for (int c = 0; c < lv.nc; c++) {
                    float p = activate(lv.at(a, 5 + c, i, j), opt.apply_sigmoid);
                    if (p > best_prob) {
                        best_prob = p;
                        best_cls = c;
                    }
                }

                float score = obj * best_prob;
                if (score < opt.conf_threshold)
                    continue;

                /* YOLOv5 的框解码公式 (坐标单位为网络输入像素) */
                float bx = (activate(lv.at(a, 0, i, j), opt.apply_sigmoid) * 2.0f - 0.5f + j) * lv.stride;
                float by = (activate(lv.at(a, 1, i, j), opt.apply_sigmoid) * 2.0f - 0.5f + i) * lv.stride;
                float bw = activate(lv.at(a, 2, i, j), opt.apply_sigmoid) * 2.0f;
                float bh = activate(lv.at(a, 3, i, j), opt.apply_sigmoid) * 2.0f;
                bw = bw * bw * lv.anchors[a * 2];
                bh = bh * bh * lv.anchors[a * 2 + 1];

                /* 中心点 + 宽高 -> 左上/右下角点 */
                Detection d;
                d.x1 = bx - bw / 2.0f;
                d.y1 = by - bh / 2.0f;
                d.x2 = d.x1 + bw;
                d.y2 = d.y1 + bh;
                d.score = score;
                d.cls = best_cls;
                candidates->push_back(d);
            }
        }
    }
}

}  /* namespace */

void yolov5_postprocess(const std::vector<OutputTensor> &outputs,
                        int net_w, int net_h,
                        const PostprocessOptions &opt,
                        std::vector<Detection> *dets)
{
    dets->clear();

    std::vector<Detection> candidates;

    for (const OutputTensor &t : outputs) {
        LayerView lv;
        if (!parse_layer(t, net_w, &lv)) {
            fprintf(stderr, "[Post] skip unsupported output (n_dims=%u dims=[%u,%u,%u,%u])\n",
                    t.n_dims, t.dims[0], t.dims[1], t.dims[2], t.dims[3]);
            continue;
        }
        decode_layer(lv, opt, &candidates);
    }

    if (candidates.empty())
        return;

    /* 按置信度降序 */
    std::sort(candidates.begin(), candidates.end(),
              [](const Detection &a, const Detection &b) { return a.score > b.score; });

    /*
     * 逐类 NMS: 从高分到低分依次保留, 与已保留的同类框 IoU 超过阈值则丢弃。
     * 不同类别之间互不抑制 (多类别模型必须这样做)。
     */
    std::vector<Detection> kept;
    for (const Detection &cand : candidates) {
        bool suppressed = false;
        for (const Detection &k : kept) {
            if (k.cls != cand.cls)
                continue;
            if (iou(k, cand) > opt.nms_threshold) {
                suppressed = true;
                break;
            }
        }
        if (suppressed)
            continue;

        /* 裁剪到网络输入范围内 */
        Detection d = cand;
        d.x1 = std::max(0.0f, std::min(d.x1, (float)net_w));
        d.y1 = std::max(0.0f, std::min(d.y1, (float)net_h));
        d.x2 = std::max(0.0f, std::min(d.x2, (float)net_w));
        d.y2 = std::max(0.0f, std::min(d.y2, (float)net_h));
        kept.push_back(d);

        if ((int)kept.size() >= opt.max_detections)
            break;
    }

    *dets = std::move(kept);
}
