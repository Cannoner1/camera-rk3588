/* SPDX-License-Identifier: MIT */

#include "v4l2_camera.h"
#include "../image/image_ops.h"

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/select.h>
#include <unistd.h>

namespace {

/*
 * 按优先级尝试的像素格式。
 * MIPI 摄像头经 ISP 一般输出 NV12, USB 摄像头多为 YUYV/MJPEG,
 * RGB24/BGR24 放在最后兜底 (部分驱动不支持, 转换开销也最大)。
 */
const uint32_t kTryFormats[] = {
    V4L2_PIX_FMT_NV12,
    V4L2_PIX_FMT_YUYV,
    V4L2_PIX_FMT_RGB24,
    V4L2_PIX_FMT_BGR24,
};

/* ioctl 包装: 被信号打断时自动重试 */
int xioctl(int fd, unsigned long request, void *arg)
{
    int ret;
    do {
        ret = ioctl(fd, request, arg);
    } while (ret < 0 && errno == EINTR);
    return ret;
}

/* 把 fourcc 转成可打印字符串 */
const char *format_name(uint32_t fmt)
{
    static char name[5];
    memcpy(name, &fmt, 4);
    name[4] = '\0';
    return name;
}

}  /* namespace */

/* ── 打开设备 ──────────────────────────────────────────── */

bool V4l2Camera::open(const std::string &device, int width, int height, int fps)
{
    close();  /* 支持重复打开: 先释放上一次的资源 */

    _device = device;
    _fps = fps;

    /* O_NONBLOCK: 配合 select 实现带超时的取帧, 避免退出时卡在 DQBUF */
    _fd = ::open(device.c_str(), O_RDWR | O_NONBLOCK);
    if (_fd < 0) {
        fprintf(stderr, "[Camera] open %s failed: %s\n", device.c_str(), strerror(errno));
        return false;
    }

    struct v4l2_capability cap;
    memset(&cap, 0, sizeof(cap));
    if (xioctl(_fd, VIDIOC_QUERYCAP, &cap) < 0) {
        fprintf(stderr, "[Camera] VIDIOC_QUERYCAP failed: %s\n", strerror(errno));
        close();
        return false;
    }

    /* device_caps 才是该设备节点的真实能力 (USB 摄像头常见) */
    uint32_t caps = cap.capabilities;
    if (caps & V4L2_CAP_DEVICE_CAPS)
        caps = cap.device_caps;

    printf("[Camera] %s driver=%s card=%s\n", device.c_str(), cap.driver, cap.card);

    if (!(caps & V4L2_CAP_VIDEO_CAPTURE)) {
        fprintf(stderr, "[Camera] not a video capture device\n");
        close();
        return false;
    }
    if (!(caps & V4L2_CAP_STREAMING)) {
        fprintf(stderr, "[Camera] device does not support streaming\n");
        close();
        return false;
    }

    if (!negotiate_format(width, height)) {
        close();
        return false;
    }

    /* 帧率 (部分驱动不支持, 失败不致命) */
    struct v4l2_streamparm parm;
    memset(&parm, 0, sizeof(parm));
    parm.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    parm.parm.capture.timeperframe.numerator = 1;
    parm.parm.capture.timeperframe.denominator = fps;
    if (xioctl(_fd, VIDIOC_S_PARM, &parm) < 0)
        printf("[Camera] VIDIOC_S_PARM not supported, using driver default\n");
    else if (parm.parm.capture.timeperframe.denominator > 0)
        _fps = parm.parm.capture.timeperframe.denominator;

    if (!request_buffers()) {
        close();
        return false;
    }
    
    _rgb.resize((size_t)_width * _height * 3);

    printf("[Camera] ready: %dx%d @%dfps, format=%s\n",
           _width, _height, _fps, format_name(_pixel_format));
    return true;
}

//检查是否支持这个格式
bool V4l2Camera::negotiate_format(int width, int height)
{
    /* 逐个尝试格式, 第一个驱动接受且返回格式仍在我们支持列表里的即采用 */
    for (uint32_t fmt : kTryFormats) {
        struct v4l2_format vfmt;
        memset(&vfmt, 0, sizeof(vfmt));
        vfmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        vfmt.fmt.pix.width = width;
        vfmt.fmt.pix.height = height;
        vfmt.fmt.pix.pixelformat = fmt;
        vfmt.fmt.pix.field = V4L2_FIELD_NONE;

        if (xioctl(_fd, VIDIOC_S_FMT, &vfmt) < 0)
            continue;

        /* 驱动可能回退到其他格式/分辨率, 以返回值为准 */
        _pixel_format = vfmt.fmt.pix.pixelformat;
        _width = vfmt.fmt.pix.width;
        _height = vfmt.fmt.pix.height;
        _bytes_per_line = vfmt.fmt.pix.bytesperline;

        bool supported = false;
        for (uint32_t f : kTryFormats) {
            if (f == _pixel_format) {
                supported = true;
                break;
            }
        }
        if (!supported) {
            printf("[Camera] driver returned unsupported format %s, retrying\n",
                   format_name(_pixel_format));
            continue;
        }

        if (_width != width || _height != height)
            printf("[Camera] resolution adjusted to %dx%d\n", _width, _height);
        return true;
    }

    fprintf(stderr, "[Camera] no supported pixel format (tried NV12/YUYV/RGB24/BGR24)\n");
    return false;
}

//申请缓冲区并获取数据
bool V4l2Camera::request_buffers()
{
    /* 申请 4 个 mmap 缓冲区: 太少容易丢帧, 太多增加延迟 */
    struct v4l2_requestbuffers req;
    memset(&req, 0, sizeof(req));
    req.count = 4;
    req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    req.memory = V4L2_MEMORY_MMAP;

    if (xioctl(_fd, VIDIOC_REQBUFS, &req) < 0 || req.count < 2) {
        fprintf(stderr, "[Camera] VIDIOC_REQBUFS failed: %s\n", strerror(errno));
        return false;
    }

    _buffers.resize(req.count);

    for (unsigned int i = 0; i < req.count; i++) {
        struct v4l2_buffer buf;
        memset(&buf, 0, sizeof(buf));
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = i;

        if (xioctl(_fd, VIDIOC_QUERYBUF, &buf) < 0) {
            fprintf(stderr, "[Camera] VIDIOC_QUERYBUF(%u) failed: %s\n", i, strerror(errno));
            return false;
        }

        void *start = mmap(nullptr, buf.length, PROT_READ | PROT_WRITE,
                           MAP_SHARED, _fd, buf.m.offset);
        if (start == MAP_FAILED) {
            fprintf(stderr, "[Camera] mmap(%u) failed: %s\n", i, strerror(errno));
            return false;
        }

        _buffers[i].start = start;
        _buffers[i].length = buf.length;
    }

    return true;
}

/* ── 启停 ──────────────────────────────────────────────── */

bool V4l2Camera::start()
{
    if (_fd < 0 || _streaming)
        return _streaming;

    /* 所有缓冲区必须先入队, 驱动才会开始往里填数据 */
    for (size_t i = 0; i < _buffers.size(); i++) {
        struct v4l2_buffer buf;
        memset(&buf, 0, sizeof(buf));
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = (unsigned int)i;

        if (xioctl(_fd, VIDIOC_QBUF, &buf) < 0) {
            fprintf(stderr, "[Camera] VIDIOC_QBUF failed: %s\n", strerror(errno));
            return false;
        }
    }

    enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (xioctl(_fd, VIDIOC_STREAMON, &type) < 0) {
        fprintf(stderr, "[Camera] VIDIOC_STREAMON failed: %s\n", strerror(errno));
        return false;
    }

    _streaming = true;
    printf("[Camera] streaming started\n");
    return true;
}
//停流
void V4l2Camera::stop()
{
    if (_fd < 0 || !_streaming)
        return;

    enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    xioctl(_fd, VIDIOC_STREAMOFF, &type);
    _streaming = false;
    printf("[Camera] streaming stopped\n");
}

void V4l2Camera::close()
{
    stop();  /* 必须先停流, 否则驱动可能还在写缓冲区 */

    for (Buffer &b : _buffers) {
        if (b.start && b.start != MAP_FAILED)
            munmap(b.start, b.length);
    }
    _buffers.clear();

    if (_fd >= 0) {
        ::close(_fd);
        _fd = -1;
    }
}

/* ── 取帧 + 转换 ───────────────────────────────────────── */

bool V4l2Camera::dequeue(int timeout_ms)
{
    /* 先用 select 等待可读, 超时直接返回 (不阻塞取帧线程) */
    fd_set fds;
    FD_ZERO(&fds);
    FD_SET(_fd, &fds);

    struct timeval tv;
    tv.tv_sec = timeout_ms / 1000;
    tv.tv_usec = (timeout_ms % 1000) * 1000;

    int ret = select(_fd + 1, &fds, nullptr, nullptr, &tv);
    if (ret <= 0)
        return false;  /* 超时或出错 */

    struct v4l2_buffer buf;
    memset(&buf, 0, sizeof(buf));
    buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buf.memory = V4L2_MEMORY_MMAP;

    if (xioctl(_fd, VIDIOC_DQBUF, &buf) < 0) {
        if (errno != EAGAIN)
            fprintf(stderr, "[Camera] VIDIOC_DQBUF failed: %s\n", strerror(errno));
        return false;
    }

    if (buf.index >= _buffers.size()) {
        fprintf(stderr, "[Camera] invalid buffer index %u\n", buf.index);
        return false;
    }

    _timestamp_us = (int64_t)buf.timestamp.tv_sec * 1000000 + buf.timestamp.tv_usec;

    /* 趁缓冲区还在手里完成转换, 转换后立刻归还驱动 */
    convert(_buffers[buf.index].start, buf.bytesused);

    /* 立即归还缓冲区, 避免驱动饥饿 */
    if (xioctl(_fd, VIDIOC_QBUF, &buf) < 0)
        fprintf(stderr, "[Camera] VIDIOC_QBUF failed: %s\n", strerror(errno));

    return true;
}
//将数据转换成rgb
void V4l2Camera::convert(const void *data, size_t length)
{
    const uint8_t *src = (const uint8_t *)data;
    size_t frame_bytes = (size_t)_width * _height * 3;
    if (_rgb.size() != frame_bytes)
        _rgb.resize(frame_bytes);

    /* 驱动未填 bytesperline 时按紧凑排列处理 */
    int stride = _bytes_per_line > 0 ? _bytes_per_line : _width;

    switch (_pixel_format) {
    case V4L2_PIX_FMT_NV12: {
        /* NV12: 前半部分是 Y 平面, 紧接着是 UV 交错平面 (高度为一半) */
        size_t uv_offset = (size_t)stride * _height;
        if (length < uv_offset) {
            fprintf(stderr, "[Camera] short NV12 frame (%zu bytes)\n", length);
            return;
        }
        img::nv12_to_rgb(src, src + uv_offset, stride, stride,
                         _width, _height, _rgb.data());
        break;
    }
    case V4L2_PIX_FMT_YUYV:
        img::yuyv_to_rgb(src, stride, _width, _height, _rgb.data());
        break;
    case V4L2_PIX_FMT_BGR24:
        img::bgr_to_rgb(src, stride, _width, _height, _rgb.data());
        break;
    case V4L2_PIX_FMT_RGB24:
    default:
        img::rgb_copy(src, stride, _width, _height, _rgb.data());
        break;
    }
}

bool V4l2Camera::read_rgb(int timeout_ms)
{
    if (_fd < 0)
        return false;
    /* 首次调用时自动开流, 调用方不必显式调 start() */
    if (!_streaming && !start())
        return false;
    return dequeue(timeout_ms);
}
