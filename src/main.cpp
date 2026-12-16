/* SPDX-License-Identifier: MIT */
/*
 * rknn_rtsp_camera — 摄像头采集 + RKNN 识别 + RTSP 推流
 *
 * 用法:
 *   rknn_rtsp_camera -m /opt/models/yolov5n.rknn
 *   rknn_rtsp_camera -m model.rknn -d /dev/video1 -W 1920 -H 1080 -f 30
 *   rknn_rtsp_camera -m model.rknn --labels labels.txt --conf 0.4 --nms 0.5
 */

#include "pipeline/pipeline.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <getopt.h>

namespace {

/* getopt_long 的长选项表: 最后一列是短选项字符 */
struct option long_options[] = {
    {"model",         required_argument, nullptr, 'm'},
    {"labels",        required_argument, nullptr, 'l'},
    {"device",        required_argument, nullptr, 'd'},
    {"width",         required_argument, nullptr, 'W'},
    {"height",        required_argument, nullptr, 'H'},
    {"fps",           required_argument, nullptr, 'f'},
    {"conf",          required_argument, nullptr, 'c'},
    {"nms",           required_argument, nullptr, 'n'},
    {"prob",          no_argument,       nullptr, 'p'},
    {"bgr",           no_argument,       nullptr, 'b'},
    {"no-rtsp",       no_argument,       nullptr, 'R'},
    {"port",          required_argument, nullptr, 'P'},
    {"mount",         required_argument, nullptr, 'M'},
    /*
     * 【移植时额外修改】去掉原 GStreamer 版的 -e/--encoder、-E/--encoder-props
     * (编码器由 gst-rtsp-server 的 mpph264enc 换成内置 MppEncoder,
     *  不再需要元素名和自由格式属性串), 改为直接指定码率和 GOP。
     */
    {"bitrate",       required_argument, nullptr, 'B'},
    {"gop",           required_argument, nullptr, 'g'},
    {"help",          no_argument,       nullptr, 'h'},
    {nullptr, 0, nullptr, 0},
};

void print_usage(const char *prog)
{
    printf("Usage: %s -m MODEL.rknn [OPTIONS]\n\n", prog);
    printf("Camera:\n");
    printf("  -d, --device PATH       V4L2 device (default /dev/video0)\n");
    printf("  -W, --width N           capture width (default 1280)\n");
    printf("  -H, --height N          capture height (default 720)\n");
    printf("  -f, --fps N             capture fps (default 30)\n");
    printf("\nModel:\n");
    printf("  -m, --model PATH        RKNN model file (required)\n");
    printf("  -l, --labels PATH       labels file, one class name per line\n");
    printf("  -c, --conf F            confidence threshold (default 0.3)\n");
    printf("  -n, --nms F             NMS IoU threshold (default 0.45)\n");
    printf("  -p, --prob              model output is already probability (skip sigmoid)\n");
    printf("  -b, --bgr               model expects BGR input (default RGB)\n");
    printf("\nRTSP (custom server + MPP H.264 encoder):\n");
    printf("  -R, --no-rtsp           disable RTSP server\n");
    printf("  -P, --port N            RTSP port (default 8554)\n");
    printf("  -M, --mount PATH        RTSP mount point (default /live)\n");
    /* 【移植时额外修改】原 -e/--encoder、-E/--encoder-props 帮助改为下面两项 */
    printf("  -B, --bitrate KBPS      H.264 CBR bitrate in kbps (default 4000)\n");
    printf("  -g, --gop N             keyframe interval in frames (default 30)\n");
    printf("  -h, --help              show this help\n");
}

}  /* namespace */

int main(int argc, char *argv[])
{
    PipelineOptions opt;

    /* 解析命令行, 覆盖 PipelineOptions 里的默认值 */
    int c;
    /* 【移植时额外修改】getopt 串里的 "e:E:" 换成 "B:g:" */
    while ((c = getopt_long(argc, argv, "m:l:d:W:H:f:c:n:pbRP:M:B:g:h",
                            long_options, nullptr)) != -1) {
        switch (c) {
        case 'm': opt.model_path = optarg; break;
        case 'l': opt.labels_path = optarg; break;
        case 'd': opt.device = optarg; break;
        case 'W': opt.width = atoi(optarg); break;
        case 'H': opt.height = atoi(optarg); break;
        case 'f': opt.fps = atoi(optarg); break;
        case 'c': opt.conf_threshold = (float)atof(optarg); break;
        case 'n': opt.nms_threshold = (float)atof(optarg); break;
        case 'p': opt.apply_sigmoid = false; break;
        case 'b': opt.model_expects_bgr = true; break;
        case 'R': opt.enable_rtsp = false; break;
        case 'P': opt.rtsp_port = atoi(optarg); break;
        case 'M': opt.rtsp_mount = optarg; break;
        /* 【移植时额外修改】原 case 'e'/'E' 设置 GStreamer 编码器参数, 现改为码率(kbps)/GOP */
        case 'B': opt.bitrate_bps = atoi(optarg) * 1000; break;
        case 'g': opt.gop = atoi(optarg); break;
        case 'h': print_usage(argv[0]); return 0;
        default:  print_usage(argv[0]); return 1;
        }
    }

    if (opt.model_path.empty()) {
        fprintf(stderr, "Error: --model is required\n\n");
        print_usage(argv[0]);
        return 1;
    }

    if (opt.width <= 0 || opt.height <= 0 || opt.fps <= 0) {
        fprintf(stderr, "Error: invalid width/height/fps\n");
        return 1;
    }

    /* 【移植时额外修改】新增码率/GOP 合法性检查 (原版没有, 因为编码器参数是字符串透传) */
    if (opt.bitrate_bps <= 0 || opt.gop <= 0) {
        fprintf(stderr, "Error: invalid bitrate/gop\n");
        return 1;
    }

    return run_pipeline(opt);
}
