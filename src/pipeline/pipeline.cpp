/* SPDX-License-Identifier: MIT */

#include "pipeline.h"

#include "../camera/v4l2_camera.h"
#include "../common/detection.h"
#include "../encoder/mpp_encoder.h"  /* 【移植时额外修改】MPP 硬编封装 (替代 GStreamer mpph264enc) */
#include "../image/image_ops.h"
#include "../inference/rknn_engine.h"
#include "../inference/yolov5_postprocess.h"
#include "../rtsp/rtsp_server.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

/* 【移植时额外修改】新的手写 RTSP 服务器类放在 namespace Rtsp 里,
 * 这里引入 RtspServer 名字, 下面的代码不用到处写 Rtsp:: 前缀 */
using Rtsp::RtspServer;

namespace {

/*
 * 全局退出标志: 信号处理函数里只做置位 (信号安全), 不做其他事情。
 * 三个工作线程和主线程都轮询它。
 */
std::atomic<bool> g_stop{false};

void on_signal(int /*sig*/)
{
    g_stop.store(true);
}

/* 一帧 RGB24 图像 (采集线程产生, 推理/推流线程只读共享) */
struct Frame {
    int index = 0;
    int width = 0;
    int height = 0;
    int64_t timestamp_us = 0;
    std::vector<uint8_t> rgb; 
};

/*
 * 只保留最新一项的线程安全槽位 (生产者覆盖旧值, 消费者阻塞等待新值)。
 *
 * 相比有界队列的好处:
 *   - 慢的消费者 (如 NPU 推理) 不会让生产者 (采集) 阻塞, 也不会堆积内存;
 *   - 消费者醒来时拿到的总是最新数据, 天然丢弃过时帧, 延迟不会累积。
 * 用 shared_ptr 传递, 多个消费者共享同一份帧数据, 避免重复拷贝。
 */
template <typename T>
class LatestSlot {
public:
    /* 放入新数据并唤醒所有等待者 */
    void put(std::shared_ptr<T> item)
    {
        {
            std::lock_guard<std::mutex> lock(_mutex);
            _item = std::move(item);
            _seq++;
        }
        _cv.notify_all();
    }

    /*
     * 阻塞直到出现比 last_seq 更新的数据, 取出后把 last_seq 更新为当前序号;
     * 返回 false 表示槽位已停止 (进程正在退出)。
     * 每个消费者都要维护自己的 last_seq。
     */
    bool wait_new(uint64_t *last_seq, std::shared_ptr<T> *out)
    {
        std::unique_lock<std::mutex> lock(_mutex);
        _cv.wait(lock, [&] { return _stop || (_seq != *last_seq && _item != nullptr); });
        if (_stop)
            return false;
        *last_seq = _seq;
        *out = _item;
        return true;
    }

    /* 非阻塞取当前值 (可能为空) */
    std::shared_ptr<T> latest()
    {
        std::lock_guard<std::mutex> lock(_mutex);
        return _item;
    }

    /* 唤醒并让所有 wait_new() 返回 false */
    void stop()
    {
        {
            std::lock_guard<std::mutex> lock(_mutex);
            _stop = true;
        }
        _cv.notify_all();
    }

private:
    std::mutex _mutex;
    std::condition_variable _cv; //cv的条件变量
    std::shared_ptr<T> _item; //内容
    uint64_t _seq = 0;   /* 序列号，每次 put 自增 */
    bool _stop = false; //是否停止
};

/* 不同类别用不同颜色的框 */
const img::Color kPalette[] = {
    {255, 0, 0},   {0, 255, 0},   {0, 0, 255},  {255, 255, 0}, {255, 0, 255},
    {0, 255, 255}, {255, 128, 0}, {128, 0, 255}, {0, 128, 255}, {255, 255, 255},
};

/* 读取标签文件: 每行一个类别名, 行号即类别 ID */
std::vector<std::string> load_labels(const std::string &path)
{
    std::vector<std::string> labels;
    if (path.empty())
        return labels;

    std::ifstream in(path);
    if (!in) {
        fprintf(stderr, "[Pipeline] cannot open labels %s\n", path.c_str());
        return labels;
    }

    std::string line;
    while (std::getline(in, line)) {
        while (!line.empty() && (line.back() == '\r' || line.back() == '\n'))
            line.pop_back();
        if (!line.empty())
            labels.push_back(line);
    }
    printf("[Pipeline] loaded %zu labels\n", labels.size());
    return labels;
}

/* ── 采集线程 ──────────────────────────────────────────── */

/*
 * 循环取帧并写入帧槽位。
 * 摄像头对象由主线程打开, 这里只负责 start/取帧/close。
 */
void capture_thread(V4l2Camera *camera, LatestSlot<Frame> *slot)
{
    if (!camera->start()) {
        fprintf(stderr, "[Pipeline] camera start failed\n");
        g_stop.store(true);
        slot->stop();
        return;
    }

    int index = 0;
    while (!g_stop.load()) {
        /* 超时返回 false, 回到循环检查退出标志 (不会永久阻塞) */
        if (!camera->read_rgb(500))
            continue;

        /* 拷贝一份 RGB 出来 (相机内部缓冲区下次取帧就会被覆盖) */
        auto frame = std::make_shared<Frame>();
        frame->index = index++;
        frame->width = camera->width();
        frame->height = camera->height();
        frame->timestamp_us = camera->timestamp_us();
        frame->rgb.assign(camera->rgb_data(),
                          camera->rgb_data() + (size_t)frame->width * frame->height * 3);

        slot->put(std::move(frame));
    }

    camera->close();
    printf("[Pipeline] capture thread exited\n");
}

/* ── 推理线程 ──────────────────────────────────────────── */

/*
 * 取最新帧 -> letterbox 缩放到模型输入尺寸 -> NPU 推理
 * -> YOLOv5 后处理 -> 把框坐标换算回原始帧坐标, 写入结果槽位。
 *
 * 推理比采集慢时, 槽位里会被更新的帧覆盖, 这里自然跳过中间帧。
 */
void inference_thread(const PipelineOptions &opt, RknnEngine *engine,
                      const std::vector<std::string> &labels,
                      LatestSlot<Frame> *frame_slot,
                      LatestSlot<std::vector<Detection>> *det_slot)
{
    const int net_w = engine->input_width();
    const int net_h = engine->input_height();
    /* 模型输入缓冲, 整个线程复用 */
    std::vector<uint8_t> input((size_t)net_w * net_h * 3);

    PostprocessOptions post_opt;
    post_opt.conf_threshold = opt.conf_threshold;
    post_opt.nms_threshold = opt.nms_threshold;
    post_opt.apply_sigmoid = opt.apply_sigmoid;

    uint64_t last_seq = 0;
    int processed = 0;
    int64_t last_print_ms = 0;
    float avg_ms = 0.0f;

    while (!g_stop.load()) {
        std::shared_ptr<Frame> frame;
        if (!frame_slot->wait_new(&last_seq, &frame))
            break;

        /* 等比缩放 + 居中填充, lb 记录缩放系数与填充量, 用于后面坐标还原 */
        img::Letterbox lb;
        img::letterbox_rgb(frame->rgb.data(), frame->width, frame->height,
                           input.data(), net_w, net_h, &lb);

        /* 部分模型训练时用的是 BGR, 这里按需交换通道 */
        if (opt.model_expects_bgr) {
            for (size_t i = 0; i + 2 < input.size(); i += 3)
                std::swap(input[i], input[i + 2]);
        }

        if (!engine->run(input.data())) {
            fprintf(stderr, "[Pipeline] inference failed on frame %d\n", frame->index);
            continue;
        }

        /* 把引擎输出包装成后处理需要的视图 (只引用数据, 不拷贝) */
        std::vector<OutputTensor> tensors(engine->num_outputs());
        for (int i = 0; i < engine->num_outputs(); i++) {
            const rknn_tensor_attr &attr = engine->output_attr(i);
            tensors[i].data = engine->output(i).data();
            tensors[i].n_elems = attr.n_elems;
            tensors[i].n_dims = attr.n_dims;
            for (uint32_t d = 0; d < attr.n_dims && d < 8; d++)
                tensors[i].dims[d] = attr.dims[d];
        }

        auto dets = std::make_shared<std::vector<Detection>>();
        yolov5_postprocess(tensors, net_w, net_h, post_opt, dets.get());

        /* 从网络输入坐标映射回原始帧坐标: 去掉填充, 再除以缩放系数 */
        for (Detection &d : *dets) {
            d.x1 = (d.x1 - lb.pad_x) / lb.scale;
            d.y1 = (d.y1 - lb.pad_y) / lb.scale;
            d.x2 = (d.x2 - lb.pad_x) / lb.scale;
            d.y2 = (d.y2 - lb.pad_y) / lb.scale;

            d.x1 = std::max(0.0f, std::min(d.x1, (float)frame->width));
            d.y1 = std::max(0.0f, std::min(d.y1, (float)frame->height));
            d.x2 = std::max(0.0f, std::min(d.x2, (float)frame->width));
            d.y2 = std::max(0.0f, std::min(d.y2, (float)frame->height));
        }

        det_slot->put(dets);

        /* 统计: 推理耗时的滑动平均, 每秒打印一次检测结果 */
        processed++;
        float cost_ms = engine->last_run_us() / 1000.0f;
        avg_ms = avg_ms == 0.0f ? cost_ms : avg_ms * 0.9f + cost_ms * 0.1f;

        auto now = std::chrono::steady_clock::now();
        int64_t now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                             now.time_since_epoch()).count();
        if (now_ms - last_print_ms >= 1000) {
            last_print_ms = now_ms;
            printf("[Pipeline] infer avg=%.1fms, frames=%d, objects=%zu\n",
                   avg_ms, processed, dets->size());
            for (const Detection &d : *dets) {
                const char *name = (d.cls >= 0 && (size_t)d.cls < labels.size())
                                       ? labels[d.cls].c_str() : "";
                printf("             cls=%d %s score=%.2f box=(%.0f,%.0f,%.0f,%.0f)\n",
                       d.cls, name, d.score, d.x1, d.y1, d.x2, d.y2);
            }
        }
    }

    printf("[Pipeline] inference thread exited\n");
}

/* ── 推流线程 ──────────────────────────────────────────── */

/*
 * 取最新帧, 把最新的检测框画上去, 转 NV12 后交给 MPP 编码器, 编码结果经
 * 回调进入 RtspServer::broadcast_frame() 发给各客户端。
 * 检测结果来自推理线程, 可能比当前帧旧几帧 (推理较慢), 属于预期行为。
 *
 * 【移植时额外修改】相对原 GStreamer 版:
 *   1. 多了 MppEncoder *encoder 参数, 不再调用 rtsp->push_frame();
 *   2. RGB24 画完框后要先 img::rgb_to_nv12() 转成 MPP 需要的 NV12;
 *   3. 时间戳单位由纳秒改为微秒 (与 MPP 回调 / rtsp_server 的 pts_us 一致),
 *      frame_duration 相应改为 1000000 / fps。
 */
void output_thread(const PipelineOptions &opt, int fps, RtspServer *rtsp,
                   MppEncoder *encoder,
                   const std::vector<std::string> &labels,
                   LatestSlot<Frame> *frame_slot,
                   LatestSlot<std::vector<Detection>> *det_slot)
{
    uint64_t last_seq = 0;
    int64_t pushed = 0;
    /* 【移植时额外修改】原版是 frame_duration_ns = 1000000000 / fps */
    const int64_t frame_duration_us = 1000000 / (fps > 0 ? fps : 30);

    while (!g_stop.load()) {
        std::shared_ptr<Frame> frame;
        if (!frame_slot->wait_new(&last_seq, &frame))
            break;

        /* 没有客户端时不画框也不推流, 省下 CPU 和内存带宽 */
        if (!opt.enable_rtsp || !rtsp->is_running() || !rtsp->has_client())
            continue;

        /* 必须拷一份再画框: 帧数据与推理线程共享, 不能就地修改 */
        size_t size = (size_t)frame->width * frame->height * 3;
        std::unique_ptr<uint8_t[]> buf(new uint8_t[size]);
        memcpy(buf.get(), frame->rgb.data(), size);

        std::shared_ptr<std::vector<Detection>> dets = det_slot->latest();
        if (dets) {
            for (const Detection &d : *dets) {
                /* 按类别取颜色 */
                const int palette_size = (int)(sizeof(kPalette) / sizeof(kPalette[0]));
                const img::Color &color = kPalette[(d.cls < 0 ? 0 : d.cls) % palette_size];

                int x1 = (int)d.x1;
                int y1 = (int)d.y1;
                int x2 = (int)d.x2;
                int y2 = (int)d.y2;

                img::draw_rect(buf.get(), frame->width, frame->height,
                               x1, y1, x2, y2, color, 2);

                /* 标签文字: 有类别名就用名字, 否则只显示类别 ID */
                char text[64];
                if (d.cls >= 0 && (size_t)d.cls < labels.size())
                    snprintf(text, sizeof(text), "%s %.2f", labels[d.cls].c_str(), d.score);
                else
                    snprintf(text, sizeof(text), "%d %.2f", d.cls, d.score);

                /* 文字画在框上方的色块里; 框顶到画面上沿时改画在框内 */
                const int scale = 2;
                int text_w = (int)strlen(text) * 6 * scale;
                int text_h = 7 * scale;
                int ty = y1 - text_h - 2;
                if (ty < 0) ty = y1 + 2;

                img::fill_rect(buf.get(), frame->width, frame->height,
                               x1, ty, x1 + text_w + 2, ty + text_h + 2, color);
                img::draw_text(buf.get(), frame->width, frame->height,
                               x1 + 2, ty + 1, text, {0, 0, 0}, scale);
            }
        }

        /* 【移植时额外修改】原先这里直接 rtsp->push_frame(HSV/RGB 数据, 纳秒 PTS);
         * 现在先转紧凑 NV12, 再交给 MppEncoder 硬编, 编码完成回调里
         * rtsp.broadcast_frame() 负责发给各客户端。
         * 时间戳按"已推帧数 x 帧间隔(微秒)"递增, 保证流内时间轴均匀。 */
        const size_t nv12_size = (size_t)frame->width * frame->height * 3 / 2;
        std::unique_ptr<uint8_t[]> nv12(new uint8_t[nv12_size]);
        img::rgb_to_nv12(buf.get(), frame->width, frame->height, nv12.get());
        if (!encoder->encode(nv12.get(), nv12_size, pushed * frame_duration_us)) {
            fprintf(stderr, "[Pipeline] MPP encode failed on frame %d\n", frame->index);
        }
        pushed++;
    }

    printf("[Pipeline] output thread exited\n");
}

}  /* namespace */

/* ── 入口 ──────────────────────────────────────────────── */

/*
 * 启动顺序: 读标签 -> 开摄像头 -> 加载模型 -> 起 RTSP -> 起三个线程。
 * 退出顺序: 置位退出标志 -> 唤醒槽位 -> join 线程 -> 停 RTSP -> 释放 NPU。
 */
int run_pipeline(const PipelineOptions &opt)
{
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    std::vector<std::string> labels = load_labels(opt.labels_path);

    /* 先开摄像头, 因为 RTSP 的 caps 要用驱动实际协商出的分辨率 */
    V4l2Camera camera;
    if (!camera.open(opt.device, opt.width, opt.height, opt.fps)) {
        fprintf(stderr, "[Pipeline] failed to open camera %s\n", opt.device.c_str());
        return 1;
    }

    //初始化推理部分
    RknnEngine engine;
    if (!engine.load(opt.model_path)) {
        fprintf(stderr, "[Pipeline] failed to load model: %s\n", opt.model_path.c_str());
        return 1;
    }

    /*
     * 推流链路【移植时额外修改】: 原版是 RtspServer 内部起 gst-rtsp-server +
     * mpph264enc + appsrc, 这里换成 手写 RtspServer + MppEncoder:
     *   output 线程 --(NV12)--> MppEncoder::encode()
     *     MppEncoder 回调 --(H.264 Annex-B, 微秒 pts)--> RtspServer::broadcast_frame()
     *   RTSP 客户端 PLAY 时 RtspServer 调 idr 回调 -> MppEncoder::request_idr()
     */
    RtspServer rtsp;
    MppEncoder encoder;
    if (opt.enable_rtsp) {
        if (!encoder.init(camera.width(), camera.height(), camera.fps(),
                          opt.bitrate_bps, opt.gop)) {
            fprintf(stderr, "[Pipeline] failed to init MppEncoder\n");
            engine.release();
            return 1;
        }

        /* RTSP 客户端 PLAY 时强制下一帧为 IDR (须在 rtsp.start() 之前设置) */
        rtsp.set_idr_callback([&encoder]() { encoder.request_idr(); });
        /* 编码完成 -> 广播给所有 PLAYING 客户端 (内含 RTSP/RTP 打包) */
        encoder.set_callback([&rtsp](const uint8_t *data, int size,
                                     int64_t pts_us, bool keyframe) {
            rtsp.broadcast_frame(data, size, pts_us, keyframe);
        });

        /* 以驱动实际协商出的分辨率/帧率作为推流参数 */
        if (rtsp.start(opt.rtsp_port, opt.rtsp_mount,
                       camera.width(), camera.height(), camera.fps()) != 0) {
            fprintf(stderr, "[Pipeline] failed to start RTSP server\n");
            encoder.release();
            engine.release();
            return 1;
        }
    }

    LatestSlot<Frame> frame_slot;                          /* 采集 -> 推理/推流 */
    LatestSlot<std::vector<Detection>> det_slot;           /* 推理 -> 推流 */

    //新增摄像头获取帧的线程，推理线程，输出线程
    std::thread capture_th(capture_thread, &camera, &frame_slot);
    std::thread infer_th(inference_thread, std::cref(opt), &engine,
                         std::cref(labels), &frame_slot, &det_slot);
    std::thread output_th(output_thread, std::cref(opt), camera.fps(), &rtsp,
                          &encoder, std::cref(labels), &frame_slot, &det_slot);

    printf("[Pipeline] running, press Ctrl+C to stop\n");

    /* 主线程只负责等待退出信号 */
    while (!g_stop.load())
        std::this_thread::sleep_for(std::chrono::milliseconds(100));

    printf("[Pipeline] shutting down...\n");

    /* 唤醒所有阻塞在槽位上的线程, 让它们看到退出标志后返回 */
    frame_slot.stop();
    det_slot.stop();

    if (capture_th.joinable())
        capture_th.join();
    if (infer_th.joinable())
        infer_th.join();
    if (output_th.joinable())
        output_th.join();

    /* 【移植时额外修改】顺序: 先停 RTSP (output 线程已退出, 不会再有广播),
     * 再释放 MPP 编码器, 最后释放 NPU。原版此处只有 rtsp.stop()。 */
    rtsp.stop();
    encoder.release();
    engine.release();

    printf("[Pipeline] stopped\n");
    return 0;
}
