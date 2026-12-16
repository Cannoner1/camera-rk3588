/* SPDX-License-Identifier: MIT */
/*
 * RKNN (RKNN-Toolkit1 / librknn_api) 推理引擎封装
 *
 * 适用 RK3399Pro (RK1808 NPU, 单核):
 *   - rknn_init / rknn_query / rknn_inputs_set / rknn_run / rknn_outputs_get
 *   - 输入 uint8 NHWC, 输出统一取 float32
 */

#ifndef RKNN_ENGINE_H
#define RKNN_ENGINE_H

#include "rknn_api.h"

#include <cstdint>
#include <string>
#include <vector>

class RknnEngine {
public:
    RknnEngine() = default;
    ~RknnEngine() { release(); }

    RknnEngine(const RknnEngine &) = delete;
    RknnEngine &operator=(const RknnEngine &) = delete;

    /* 读入模型文件并初始化 NPU 上下文, 同时查询输入/输出张量属性 */
    bool load(const std::string &model_path);

    /* 销毁 NPU 上下文并清空缓存 (析构时自动调用) */
    void release();

    /*
     * 执行一次推理。
     * input: uint8, NHWC, 长度 = input_w * input_h * input_c
     * 结果写入 output(i), 可在下次 run() 之前读取。
     */
    bool run(const uint8_t *input);

    /* 模型输入尺寸 (由 load() 从模型属性解析) */
    int input_width() const { return _input_w; }
    int input_height() const { return _input_h; }
    int input_channels() const { return _input_c; }

    int num_outputs() const { return _n_output; }
    /* 第 index 个输出层的 float32 数据 (长度 = output_attr(index).n_elems) */
    const std::vector<float> &output(int index) const { return _outputs[index]; }
    const rknn_tensor_attr &output_attr(int index) const { return _out_attrs[index]; }

    /* 最近一次 NPU 推理耗时 (微秒), 由驱动统计 */
    int64_t last_run_us() const { return _last_run_us; }

private:
    rknn_context _ctx = 0;                       /* NPU 上下文句柄 */
    rknn_tensor_attr _in_attr{};                 /* 输入张量属性 */
    std::vector<rknn_tensor_attr> _out_attrs;    /* 各输出层属性 */
    std::vector<std::vector<float>> _outputs;    /* 各输出层数据的本地副本 */

    int _n_output = 0; 
    int _input_w = 0; 
    int _input_h = 0;
    int _input_c = 0;
    int64_t _last_run_us = 0;
};

#endif /* RKNN_ENGINE_H */
