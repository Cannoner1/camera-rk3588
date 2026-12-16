/* SPDX-License-Identifier: MIT */

#include "rknn_engine.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace {

/* 打印张量属性, 便于确认模型输入输出是否符合预期 */
void dump_attr(const char *prefix, const rknn_tensor_attr &attr)
{
    printf("[RKNN] %s index=%u name=%s n_dims=%u dims=[", prefix, attr.index, attr.name, attr.n_dims);
    for (uint32_t i = 0; i < attr.n_dims && i < RKNN_MAX_DIMS; i++)
        printf("%u%s", attr.dims[i], i + 1 < attr.n_dims ? "," : "");
    printf("] n_elems=%u type=%d qnt=%d\n", attr.n_elems, (int)attr.type, (int)attr.qnt_type);
}

/* 把模型文件整体读进内存 (rknn_init 需要传入模型数据) */
bool read_file(const std::string &path, std::vector<unsigned char> *out)
{
    FILE *fp = fopen(path.c_str(), "rb");
    if (!fp) {
        fprintf(stderr, "[RKNN] cannot open model %s\n", path.c_str());
        return false;
    }

    fseek(fp, 0, SEEK_END);
    long size = ftell(fp);
    fseek(fp, 0, SEEK_SET);

    if (size <= 0) {
        fprintf(stderr, "[RKNN] invalid model size %ld\n", size);
        fclose(fp);
        return false;
    }

    out->resize((size_t)size);
    size_t got = fread(out->data(), 1, (size_t)size, fp);
    fclose(fp);

    if (got != (size_t)size) {
        fprintf(stderr, "[RKNN] short read: %zu/%ld\n", got, size);
        return false;
    }
    return true;
}

}  /* namespace */

bool RknnEngine::load(const std::string &model_path)
{
    release();  /* 若之前加载过模型, 先释放旧上下文 */

    std::vector<unsigned char> model;
    if (!read_file(model_path, &model))
        return false;

    /* flag 传 0: 不收集性能明细, 兼容较老的 NPU 驱动版本 */
    //初始化
    int ret = rknn_init(&_ctx, model.data(), (uint32_t)model.size(), 0, nullptr);
    if (ret < 0) {
        fprintf(stderr, "[RKNN] rknn_init failed: %d (model=%s)\n", ret, model_path.c_str());
        _ctx = 0;
        return false;
    }

    rknn_sdk_version version;
    memset(&version, 0, sizeof(version));
    //查询模型与sdk的信息
    if (rknn_query(_ctx, RKNN_QUERY_SDK_VERSION, &version, sizeof(version)) >= 0)
        printf("[RKNN] api=%s driver=%s\n", version.api_version, version.drv_version);

    rknn_input_output_num io_num;
    memset(&io_num, 0, sizeof(io_num));
    if (rknn_query(_ctx, RKNN_QUERY_IN_OUT_NUM, &io_num, sizeof(io_num)) < 0) {
        fprintf(stderr, "[RKNN] query IN_OUT_NUM failed\n");
        release();
        return false;
    }

    if (io_num.n_input != 1) {
        fprintf(stderr, "[RKNN] only single-input models supported (n_input=%u)\n", io_num.n_input);
        release();
        return false;
    }

    _n_output = (int)io_num.n_output;

    memset(&_in_attr, 0, sizeof(_in_attr));
    _in_attr.index = 0;
    if (rknn_query(_ctx, RKNN_QUERY_INPUT_ATTR, &_in_attr, sizeof(_in_attr)) < 0) {
        fprintf(stderr, "[RKNN] query input attr failed\n");
        release();
        return false;
    }
    dump_attr("input ", _in_attr);

    /* 解析输入尺寸: NCHW 与 NHWC 的维度顺序不同, 这里统一成 w/h/c */
    if (_in_attr.n_dims == 4) {
        if (_in_attr.fmt == RKNN_TENSOR_NCHW) {
            _input_c = _in_attr.dims[1];
            _input_h = _in_attr.dims[2];
            _input_w = _in_attr.dims[3];
        } else {
            _input_h = _in_attr.dims[1];
            _input_w = _in_attr.dims[2];
            _input_c = _in_attr.dims[3];
        }
    } else if (_in_attr.n_dims == 3) {
        _input_h = _in_attr.dims[0];
        _input_w = _in_attr.dims[1];
        _input_c = _in_attr.dims[2];
    } else {
        fprintf(stderr, "[RKNN] unsupported input dims count %u\n", _in_attr.n_dims);
        release();
        return false;
    }

    if (_input_w <= 0 || _input_h <= 0 || _input_c != 3) {
        fprintf(stderr, "[RKNN] unsupported input shape %dx%dx%d\n",
                _input_w, _input_h, _input_c);
        release();
        return false;
    }

    _out_attrs.resize(_n_output);
    _outputs.resize(_n_output);
    for (int i = 0; i < _n_output; i++) {
        memset(&_out_attrs[i], 0, sizeof(rknn_tensor_attr));
        _out_attrs[i].index = i;  /* 查询前必须先填 index */
        if (rknn_query(_ctx, RKNN_QUERY_OUTPUT_ATTR, &_out_attrs[i], sizeof(rknn_tensor_attr)) < 0) {
            fprintf(stderr, "[RKNN] query output attr %d failed\n", i);
            release();
            return false;
        }
        dump_attr("output", _out_attrs[i]);
        _outputs[i].resize(_out_attrs[i].n_elems);  /* 预分配, 推理时直接拷入 */
    }

    printf("[RKNN] model loaded: input=%dx%dx%d, outputs=%d\n",
           _input_w, _input_h, _input_c, _n_output);
    return true;
}

void RknnEngine::release()
{
    if (_ctx) {
        rknn_destroy(_ctx);
        _ctx = 0;
    }
    _out_attrs.clear();
    _outputs.clear();
    _n_output = 0;
}

bool RknnEngine::run(const uint8_t *input)
{
    if (!_ctx)
        return false;

    /*
     * 拷贝模式送入输入: pass_through=0 时驱动会按 type/fmt 做必要转换。
     * 这里固定按 uint8 + NHWC 传入 RGB 原始数据。
     */
    rknn_input in;
    memset(&in, 0, sizeof(in));
    in.index = 0;
    in.buf = const_cast<uint8_t *>(input);  /* 驱动只读, 不会修改数据 */
    in.size = (uint32_t)_input_w * _input_h * _input_c;
    in.pass_through = 0;
    in.type = RKNN_TENSOR_UINT8;
    in.fmt = RKNN_TENSOR_NHWC;
    //设置模型输入设置
    int ret = rknn_inputs_set(_ctx, 1, &in);
    if (ret < 0) {
        fprintf(stderr, "[RKNN] rknn_inputs_set failed: %d\n", ret);
        return false;
    }
    //执行一次模型推理
    ret = rknn_run(_ctx, nullptr);  /* 同步执行, 返回即推理完成 */
    if (ret < 0) {
        fprintf(stderr, "[RKNN] rknn_run failed: %d\n", ret);
        return false;
    }

    /* want_float=1: 让驱动把量化输出统一反量化成 float32 */
    std::vector<rknn_output> outs(_n_output);
    memset(outs.data(), 0, outs.size() * sizeof(rknn_output));
    for (int i = 0; i < _n_output; i++) {
        outs[i].index = i;
        outs[i].want_float = 1;
        outs[i].is_prealloc = 0;  /* 由驱动分配缓冲, 我们拷走后释放 */
    }
    //获取模型推理数据
    ret = rknn_outputs_get(_ctx, _n_output, outs.data(), nullptr);
    if (ret < 0) {
        fprintf(stderr, "[RKNN] rknn_outputs_get failed: %d\n", ret);
        return false;
    }

    /* 必须在 outputs_release 之前拷贝: release 后 buf 指针即失效 */
    for (int i = 0; i < _n_output; i++) {
        if (!outs[i].buf)
            continue;
        uint32_t n = _out_attrs[i].n_elems;
        if (_outputs[i].size() != n)
            _outputs[i].resize(n);
        memcpy(_outputs[i].data(), outs[i].buf, (size_t)n * sizeof(float));
    }
    //释放rknn_output对象
    rknn_outputs_release(_ctx, _n_output, outs.data());

    /* 驱动侧统计的真实推理耗时 */
    rknn_perf_run perf;
    memset(&perf, 0, sizeof(perf));
    if (rknn_query(_ctx, RKNN_QUERY_PERF_RUN, &perf, sizeof(perf)) >= 0)
        _last_run_us = perf.run_duration;
    else
        _last_run_us = 0;

    return true;
}
