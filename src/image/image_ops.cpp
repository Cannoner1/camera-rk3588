/* SPDX-License-Identifier: MIT */

#include "image_ops.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace img {

/* ── 像素格式转换 ──────────────────────────────────────── */

static inline uint8_t clamp_u8(int v)
{
    return (uint8_t)(v < 0 ? 0 : (v > 255 ? 255 : v));
}

/* BT.601 limited range: Y 减去 16, UV 减去 128 后做定点矩阵运算 */
static inline void yuv_to_rgb(int y, int u, int v, uint8_t *out)
{
    int c = y - 16;
    int d = u - 128;
    int e = v - 128;
    out[0] = clamp_u8((298 * c + 409 * e + 128) >> 8);          /* R */
    out[1] = clamp_u8((298 * c - 100 * d - 208 * e + 128) >> 8); /* G */
    out[2] = clamp_u8((298 * c + 516 * d + 128) >> 8);          /* B */
}

void nv12_to_rgb(const uint8_t *y_plane, const uint8_t *uv_plane,
                 int y_stride, int uv_stride,
                 int width, int height, uint8_t *rgb)
{
    for (int j = 0; j < height; j++) {
        const uint8_t *y_row = y_plane + (size_t)j * y_stride;
        /* UV 平面高度只有一半, 每 2 行共用一行 UV */
        const uint8_t *uv_row = uv_plane + (size_t)(j / 2) * uv_stride;
        uint8_t *out = rgb + (size_t)j * width * 3;

        for (int i = 0; i < width; i++) {
            /* 每 2 个像素共用一组 (U, V), 且 U 在前 V 在后 */
            int uv_idx = (i / 2) * 2;
            yuv_to_rgb(y_row[i], uv_row[uv_idx], uv_row[uv_idx + 1], out + i * 3);
        }
    }
}

/*
 * 【移植时额外修改】RGB24 -> 紧凑 NV12, 新增函数
 * 与上面 yuv_to_rgb 使用同一套 BT.601 limited range (Y 16~235, UV 16~240)
 * 系数, 保证 RGB->NV12->RGB 往返后颜色基本一致。
 */
void rgb_to_nv12(const uint8_t *rgb, int width, int height, uint8_t *nv12)
{
    uint8_t *y_plane = nv12;
    uint8_t *uv_plane = nv12 + (size_t)width * height;

    /* Y 平面: 每个像素独立换算 */
    for (int j = 0; j < height; j++) {
        const uint8_t *row = rgb + (size_t)j * width * 3;
        uint8_t *yrow = y_plane + (size_t)j * width;
        for (int i = 0; i < width; i++) {
            int r = row[i * 3 + 0];
            int g = row[i * 3 + 1];
            int b = row[i * 3 + 2];
            int yy = ((66 * r + 129 * g + 25 * b + 128) >> 8) + 16;
            yrow[i] = clamp_u8(yy);
        }
    }

    /*
     * UV 平面: 每 2x2 像素共用一组 (U, V)。
     * 先对 4 个像素的 R/G/B 求平均 (各 +2 再右移 2 做四舍五入),
     * 再换算成 U/V, 按 U 在前 V 在后写入。
     * NV12 要求宽高为偶数; 奇数尺寸时只转换偶数的宽/高区域 (多发一个
     * 像素/一行在色度平面里无法完整表示, 直接跳过, 保证不越界)。
     */
    const int uv_w = width & ~1;
    const int uv_h = height & ~1;
    for (int j = 0; j < uv_h; j += 2) {
        const uint8_t *row0 = rgb + (size_t)j * width * 3;
        const uint8_t *row1 = rgb + (size_t)(j + 1) * width * 3;
        uint8_t *uvrow = uv_plane + (size_t)(j / 2) * width;

        for (int i = 0; i < uv_w; i += 2) {
            int i1 = i + 1;

            int r = (row0[i * 3 + 0] + row0[i1 * 3 + 0] +
                     row1[i * 3 + 0] + row1[i1 * 3 + 0] + 2) >> 2;
            int g = (row0[i * 3 + 1] + row0[i1 * 3 + 1] +
                     row1[i * 3 + 1] + row1[i1 * 3 + 1] + 2) >> 2;
            int b = (row0[i * 3 + 2] + row0[i1 * 3 + 2] +
                     row1[i * 3 + 2] + row1[i1 * 3 + 2] + 2) >> 2;

            int uu = ((-38 * r - 74 * g + 112 * b + 128) >> 8) + 128;
            int vv = ((112 * r - 94 * g - 18 * b + 128) >> 8) + 128;

            uvrow[i] = clamp_u8(uu);
            uvrow[i + 1] = clamp_u8(vv);
        }
    }
}

void yuyv_to_rgb(const uint8_t *src, int stride,
                 int width, int height, uint8_t *rgb)
{
    for (int j = 0; j < height; j++) {
        const uint8_t *row = src + (size_t)j * stride;
        uint8_t *out = rgb + (size_t)j * width * 3;

        /* 内存布局: Y0 U Y1 V, 即每 4 字节表示 2 个像素 */
        for (int i = 0; i < width; i += 2) {
            int y0 = row[i * 2];
            int u  = row[i * 2 + 1];
            int y1 = row[i * 2 + 2];
            int v  = row[i * 2 + 3];

            yuv_to_rgb(y0, u, v, out + i * 3);
            if (i + 1 < width)
                yuv_to_rgb(y1, u, v, out + (i + 1) * 3);
        }
    }
}

void rgb_copy(const uint8_t *src, int stride,
              int width, int height, uint8_t *rgb)
{
    size_t row_bytes = (size_t)width * 3;
    if (stride == (int)row_bytes) {
        memcpy(rgb, src, row_bytes * height);
        return;
    }
    for (int j = 0; j < height; j++)
        memcpy(rgb + (size_t)j * row_bytes, src + (size_t)j * stride, row_bytes);
}

void bgr_to_rgb(const uint8_t *src, int stride,
                int width, int height, uint8_t *rgb)
{
    for (int j = 0; j < height; j++) {
        const uint8_t *row = src + (size_t)j * stride;
        uint8_t *out = rgb + (size_t)j * width * 3;

        for (int i = 0; i < width; i++) {
            out[i * 3 + 0] = row[i * 3 + 2];
            out[i * 3 + 1] = row[i * 3 + 1];
            out[i * 3 + 2] = row[i * 3 + 0];
        }
    }
}

/* ── letterbox 缩放 ─────────────────────────────────────── */

void letterbox_rgb(const uint8_t *src, int src_w, int src_h,
                   uint8_t *dst, int dst_w, int dst_h,
                   Letterbox *info)
{
    /* 取较小的缩放系数, 保证整幅图都能放进目标尺寸 */
    float scale = std::min((float)dst_w / src_w, (float)dst_h / src_h);
    int new_w = (int)(src_w * scale + 0.5f);
    int new_h = (int)(src_h * scale + 0.5f);
    new_w = std::max(1, std::min(new_w, dst_w));
    new_h = std::max(1, std::min(new_h, dst_h));

    /* 居中摆放, 四周用 114 (YOLO 训练时的填充灰度) 填满 */
    int pad_x = (dst_w - new_w) / 2;
    int pad_y = (dst_h - new_h) / 2;

    if (info) {
        info->scale = scale;
        info->pad_x = pad_x;
        info->pad_y = pad_y;
    }

    memset(dst, 114, (size_t)dst_w * dst_h * 3);

    for (int y = 0; y < new_h; y++) {
        /* 目标像素中心 -> 源图坐标 (减 0.5 是因为像素中心对齐), 并夹到合法范围 */
        float sy = ((y + 0.5f) / scale) - 0.5f;
        if (sy < 0.0f) sy = 0.0f;
        if (sy > (float)(src_h - 1)) sy = (float)(src_h - 1);

        int y0 = (int)sy;
        int y1 = std::min(y0 + 1, src_h - 1);
        float fy = sy - y0;  /* 垂直方向插值权重 */

        const uint8_t *row0 = src + (size_t)y0 * src_w * 3;
        const uint8_t *row1 = src + (size_t)y1 * src_w * 3;
        uint8_t *out = dst + ((size_t)(y + pad_y) * dst_w + pad_x) * 3;

        for (int x = 0; x < new_w; x++) {
            float sx = ((x + 0.5f) / scale) - 0.5f;
            if (sx < 0.0f) sx = 0.0f;
            if (sx > (float)(src_w - 1)) sx = (float)(src_w - 1);

            int x0 = (int)sx;
            int x1 = std::min(x0 + 1, src_w - 1);
            float fx = sx - x0;  /* 水平方向插值权重 */

            const uint8_t *p00 = row0 + x0 * 3;
            const uint8_t *p01 = row0 + x1 * 3;
            const uint8_t *p10 = row1 + x0 * 3;
            const uint8_t *p11 = row1 + x1 * 3;

            /* 对 R/G/B 三个通道分别做双线性插值 */
            for (int c = 0; c < 3; c++) {
                float top = p00[c] + (p01[c] - p00[c]) * fx;
                float bot = p10[c] + (p11[c] - p10[c]) * fx;
                out[x * 3 + c] = clamp_u8((int)(top + (bot - top) * fy + 0.5f));
            }
        }
    }
}

/* ── 绘制 ───────────────────────────────────────────────── */

static inline void put_pixel(uint8_t *rgb, int width, int x, int y,
                             const Color &color)
{
    uint8_t *p = rgb + ((size_t)y * width + x) * 3;
    p[0] = color.r;
    p[1] = color.g;
    p[2] = color.b;
}

/* 画矩形边框: 每画一层就向内收缩 1 像素, 共画 thickness 层 */
void draw_rect(uint8_t *rgb, int width, int height,
               int x1, int y1, int x2, int y2,
               const Color &color, int thickness)
{
    /* 坐标可能是浮点转来的任意值, 先规整顺序并裁剪到画面内 */
    if (x1 > x2) std::swap(x1, x2);
    if (y1 > y2) std::swap(y1, y2);

    x1 = std::max(0, std::min(x1, width - 1));
    x2 = std::max(0, std::min(x2, width - 1));
    y1 = std::max(0, std::min(y1, height - 1));
    y2 = std::max(0, std::min(y2, height - 1));

    if (x2 < x1 || y2 < y1)
        return;

    for (int t = 0; t < thickness; t++) {
        int lx1 = x1 + t, ly1 = y1 + t;
        int lx2 = x2 - t, ly2 = y2 - t;
        if (lx2 < lx1 || ly2 < ly1)
            break;

        for (int x = lx1; x <= lx2; x++) {
            put_pixel(rgb, width, x, ly1, color);
            put_pixel(rgb, width, x, ly2, color);
        }
        for (int y = ly1 + 1; y < ly2; y++) {
            put_pixel(rgb, width, lx1, y, color);
            put_pixel(rgb, width, lx2, y, color);
        }
    }
}

void fill_rect(uint8_t *rgb, int width, int height,
               int x1, int y1, int x2, int y2, const Color &color)
{
    x1 = std::max(0, std::min(x1, width - 1));
    x2 = std::max(0, std::min(x2, width - 1));
    y1 = std::max(0, std::min(y1, height - 1));
    y2 = std::max(0, std::min(y2, height - 1));

    for (int y = y1; y <= y2; y++) {
        uint8_t *row = rgb + ((size_t)y * width + x1) * 3;
        for (int x = x1; x <= x2; x++) {
            row[0] = color.r;
            row[1] = color.g;
            row[2] = color.b;
            row += 3;
        }
    }
}

/* 5x7 点阵字模, 每列一个字节, bit0 为最上一行 (共 7 行, 最高位不用) */
static const uint8_t kFontDigits[10][5] = {
    {0x3E, 0x51, 0x49, 0x45, 0x3E},  /* 0 */
    {0x00, 0x42, 0x7F, 0x40, 0x00},  /* 1 */
    {0x42, 0x61, 0x51, 0x49, 0x46},  /* 2 */
    {0x21, 0x41, 0x45, 0x4B, 0x31},  /* 3 */
    {0x18, 0x14, 0x12, 0x7F, 0x10},  /* 4 */
    {0x27, 0x45, 0x45, 0x45, 0x39},  /* 5 */
    {0x3C, 0x4A, 0x49, 0x49, 0x30},  /* 6 */
    {0x01, 0x71, 0x09, 0x05, 0x03},  /* 7 */
    {0x36, 0x49, 0x49, 0x49, 0x36},  /* 8 */
    {0x06, 0x49, 0x49, 0x29, 0x1E},  /* 9 */
};

static const uint8_t kFontUpper[26][5] = {
    {0x7E, 0x11, 0x11, 0x11, 0x7E},  /* A */
    {0x7F, 0x49, 0x49, 0x49, 0x36},  /* B */
    {0x3E, 0x41, 0x41, 0x41, 0x22},  /* C */
    {0x7F, 0x41, 0x41, 0x22, 0x1C},  /* D */
    {0x7F, 0x49, 0x49, 0x49, 0x41},  /* E */
    {0x7F, 0x09, 0x09, 0x09, 0x01},  /* F */
    {0x3E, 0x41, 0x49, 0x49, 0x7A},  /* G */
    {0x7F, 0x08, 0x08, 0x08, 0x7F},  /* H */
    {0x00, 0x41, 0x7F, 0x41, 0x00},  /* I */
    {0x20, 0x40, 0x41, 0x3F, 0x01},  /* J */
    {0x7F, 0x08, 0x14, 0x22, 0x41},  /* K */
    {0x7F, 0x40, 0x40, 0x40, 0x40},  /* L */
    {0x7F, 0x02, 0x0C, 0x02, 0x7F},  /* M */
    {0x7F, 0x04, 0x08, 0x10, 0x7F},  /* N */
    {0x3E, 0x41, 0x41, 0x41, 0x3E},  /* O */
    {0x7F, 0x09, 0x09, 0x09, 0x06},  /* P */
    {0x3E, 0x41, 0x51, 0x21, 0x5E},  /* Q */
    {0x7F, 0x09, 0x19, 0x29, 0x46},  /* R */
    {0x46, 0x49, 0x49, 0x49, 0x31},  /* S */
    {0x01, 0x01, 0x7F, 0x01, 0x01},  /* T */
    {0x3F, 0x40, 0x40, 0x40, 0x3F},  /* U */
    {0x1F, 0x20, 0x40, 0x20, 0x1F},  /* V */
    {0x3F, 0x40, 0x38, 0x40, 0x3F},  /* W */
    {0x63, 0x14, 0x08, 0x14, 0x63},  /* X */
    {0x07, 0x08, 0x70, 0x08, 0x07},  /* Y */
    {0x61, 0x51, 0x49, 0x45, 0x43},  /* Z */
};

static const uint8_t kFontSpace[5]   = {0x00, 0x00, 0x00, 0x00, 0x00};
static const uint8_t kFontDot[5]     = {0x00, 0x60, 0x60, 0x00, 0x00};
static const uint8_t kFontDash[5]    = {0x08, 0x08, 0x08, 0x08, 0x08};
static const uint8_t kFontUnder[5]   = {0x40, 0x40, 0x40, 0x40, 0x40};
static const uint8_t kFontPercent[5] = {0x23, 0x13, 0x08, 0x64, 0x62};

/* 把字符映射到字模; 不支持的字符按空格处理 */
static const uint8_t *glyph_for(char c)
{
    if (c >= '0' && c <= '9') return kFontDigits[c - '0'];
    if (c >= 'A' && c <= 'Z') return kFontUpper[c - 'A'];
    if (c >= 'a' && c <= 'z') return kFontUpper[c - 'a'];
    switch (c) {
    case '.': return kFontDot;
    case '-': return kFontDash;
    case '_': return kFontUnder;
    case '%': return kFontPercent;
    default:  return kFontSpace;
    }
}

void draw_text(uint8_t *rgb, int width, int height,
               int x, int y, const char *text,
               const Color &color, int scale)
{
    if (scale < 1) scale = 1;

    /* 逐字符绘制, 每个字符 5 列 x 7 行, 字符间距 1 列 (即步进 6*scale) */
    for (const char *p = text; *p; p++) {
        const uint8_t *glyph = glyph_for(*p);

        for (int col = 0; col < 5; col++) {
            for (int row = 0; row < 7; row++) {
                if (!(glyph[col] & (1 << row)))
                    continue;

                /* 每个点放大成 scale x scale 的方块, 超出画面的部分跳过 */
                int px = x + col * scale;
                int py = y + row * scale;
                for (int dy = 0; dy < scale; dy++) {
                    for (int dx = 0; dx < scale; dx++) {
                        int cx = px + dx;
                        int cy = py + dy;
                        if (cx < 0 || cy < 0 || cx >= width || cy >= height)
                            continue;
                        put_pixel(rgb, width, cx, cy, color);
                    }
                }
            }
        }
        x += 6 * scale;
    }
}

}  /* namespace img */
