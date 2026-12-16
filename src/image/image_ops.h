/* SPDX-License-Identifier: MIT */
/*
 * 图像处理工具: 像素格式转换 / letterbox 缩放 / 画框与文字
 */

#ifndef IMAGE_OPS_H
#define IMAGE_OPS_H

#include <cstdint>
#include <cstddef>

namespace img {

struct Color {
    uint8_t r, g, b;
};

/*
 * 以下四个转换函数都按"行跨度 stride"读取源数据:
 * V4L2 驱动的 bytesperline 可能大于 width (对齐填充), 直接按 width 读会错位。
 */

/* NV12 (YUV420 半平面): Y 平面 + UV 交错平面 -> RGB24 */
void nv12_to_rgb(const uint8_t *y_plane, const uint8_t *uv_plane,
                 int y_stride, int uv_stride,
                 int width, int height, uint8_t *rgb);

/*
 * 【移植时额外修改】RGB24 -> 紧凑 NV12 (Y 平面 + UV 交错平面)
 * 原 rk3568_video 工程采集的就是 NV12、框也画在 NV12 上, 不需要这一步;
 * 本工程沿用 RGB24 画框, 换成 MPP 硬编后由这里转成 MPP 接受的 NV12。
 * width / height 应为偶数 (MPP/摄像头都是偶数尺寸); 奇数时只转换偶数的
 * 宽/高区域, 最后 1 列/1 行的色度不做, 保证按 width*height*3/2 分配时不越界。
 */
void rgb_to_nv12(const uint8_t *rgb, int width, int height, uint8_t *nv12);

/* YUYV (YUV422 打包, 每 2 个像素共用一组 UV) -> RGB24 */
void yuyv_to_rgb(const uint8_t *src, int stride,
                 int width, int height, uint8_t *rgb);

/* RGB24 行拷贝 (处理 stride != width*3 的情况) */
void rgb_copy(const uint8_t *src, int stride,
              int width, int height, uint8_t *rgb);

/* BGR24 -> RGB24 */
void bgr_to_rgb(const uint8_t *src, int stride,
                int width, int height, uint8_t *rgb);

/* letterbox 的几何参数: 用于把检测框从网络输入坐标换算回原图 */
struct Letterbox {
    float scale = 1.0f;  /* 源图 -> 网络输入 的缩放系数 */
    int pad_x = 0;       /* 左侧填充像素 */
    int pad_y = 0;       /* 顶部填充像素 */
};

/* 等比缩放 + 居中填充 (填充色 114), 双线性插值 */
void letterbox_rgb(const uint8_t *src, int src_w, int src_h,
                   uint8_t *dst, int dst_w, int dst_h,
                   Letterbox *info);

/* 画矩形边框 (thickness 为线宽, 坐标自动裁剪到画面内) */
void draw_rect(uint8_t *rgb, int width, int height,
               int x1, int y1, int x2, int y2,
               const Color &color, int thickness);

/* 画实心矩形 */
void fill_rect(uint8_t *rgb, int width, int height,
               int x1, int y1, int x2, int y2, const Color &color);

/* 5x7 点阵字体, 仅支持数字/大写字母/少量符号, 小写自动转大写; scale 为放大倍数 */
void draw_text(uint8_t *rgb, int width, int height,
               int x, int y, const char *text,
               const Color &color, int scale);

}  /* namespace img */

#endif /* IMAGE_OPS_H */
