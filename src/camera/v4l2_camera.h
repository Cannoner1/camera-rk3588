/* SPDX-License-Identifier: MIT */
/*
 * V4L2 摄像头采集
 *
 * 打开 /dev/videoX, 自动协商像素格式 (NV12 / YUYV / RGB24 / BGR24),
 * 使用 mmap 缓冲 + select 超时读取, 并统一转换为 RGB24。
 *
 * 调用顺序: open() -> start() -> read_rgb() 循环 -> close()
 * read_rgb() 内部会立刻把 V4L2 缓冲区归还给驱动, 拿到的只是内部 RGB 副本,
 * 因此调用方不必关心缓冲区生命周期。
 */

#ifndef V4L2_CAMERA_H
#define V4L2_CAMERA_H

#include <cstdint>
#include <string>
#include <vector>

class V4l2Camera {
public:
    V4l2Camera() = default;
    ~V4l2Camera() { close(); }

    V4l2Camera(const V4l2Camera &) = delete;
    V4l2Camera &operator=(const V4l2Camera &) = delete;

    /* 打开设备并完成格式协商/缓冲区申请; 失败返回 false */
    bool open(const std::string &device, int width, int height, int fps);

    /* 把所有缓冲区入队并启动视频流 */
    bool start();
    void stop();
    void close();

    /* 读取一帧并转换为 RGB24; 超时或出错返回 false (超时不会卡死, 便于退出) */
    bool read_rgb(int timeout_ms);

    /* 指向内部 RGB24 缓冲区 (width*height*3), 下次 read_rgb 后失效 */
    const uint8_t *rgb_data() const { return _rgb.data(); }

    /* 以下均为驱动实际协商后的值, 可能与 open() 传入的参数不同 */
    int width() const { return _width; }
    int height() const { return _height; }
    int fps() const { return _fps; }
    int64_t timestamp_us() const { return _timestamp_us; }
    uint32_t pixel_format() const { return _pixel_format; }

private:
    /* 一块 mmap 到用户态的 V4L2 缓冲区 */
    struct Buffer {
        void *start = nullptr;
        size_t length = 0;
    };

    bool negotiate_format(int width, int height);
    bool request_buffers();
    bool dequeue(int timeout_ms);
    /* 按协商出的像素格式把原始缓冲区转换成 RGB24 */
    void convert(const void *data, size_t length);

    std::string _device;
    int _fd = -1;
    int _width = 0;
    int _height = 0;
    int _fps = 30;
    int _bytes_per_line = 0;   /* 行跨度, 可能大于 width (驱动做对齐) */
    uint32_t _pixel_format = 0;
    bool _streaming = false;

    std::vector<Buffer> _buffers;
    std::vector<uint8_t> _rgb;  /* 转换后的 RGB24 帧 */
    int64_t _timestamp_us = 0;  /* V4L2 提供的帧时间戳 */
};

#endif /* V4L2_CAMERA_H */
