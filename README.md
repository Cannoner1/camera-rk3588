# rknn_rtsp_camera

RK3399Pro 嵌入式 AI 摄像头工程：**V4L2 采集 → RKNN (NPU) 目标检测 → MPP H.264 硬件编码 → 手写 RTSP/RTP (UDP) 推流**。

在 Rockchip 官方/原 `embedded-ai-vision` 工程的基础上裁剪而来，去掉了 MQTT、OTA、Python 训练等部分，只保留摄像头采集、模型推理和 RTSP 推流这条主链路。

---

## 1. 主要工作（数据是怎么流动的）

```
/dev/video0 (V4L2)
   │  采集线程 capture_thread: read mmap 缓冲 → YUYV/NV12 等 → RGB24
   ▼
LatestSlot<Frame>  (只保留最新一帧，新帧覆盖旧帧)
   │
   ├──► 推理线程 inference_thread:
   │       RGB24 → letterbox(640×640) → RKNN 模型推理(NPU) → YOLOv5 后处理
   │       → 坐标映射回原图 → LatestSlot<Detection>
   │
   └──► 推流线程 output_thread:
           取最新帧 + 最新检测框 → 在 RGB24 上画框/画标签
           → rgb_to_nv12() 转 NV12 → MppEncoder::encode()  (VPU 硬编 H.264)
           → 编码回调 → RtspServer::broadcast_frame()
           → 每个 PLAYING 客户端: rtp_packetizer 拆 NAL / FU-A 打包 → sendto(UDP)
   ▼
RTSP 客户端 (VLC / ffplay / gstreamer)
   rtsp://<板子IP>:8554/live
```

特点：

- **三个工作线程 + 两个单槽位**（`LatestSlot`）：慢的环节会自动丢帧，不排队、不堆积延迟。
- **推流不依赖 GStreamer**：RTSP 服务器、RTP 打包、MPP 编码全部在本工程源码内（移植自 `rk3568_video - claude` 工程，改动处注释里都标了 `【移植时额外修改】`）。
- **没有客户端时不编码不画框**，省 CPU/带宽；客户端 PLAY 时 `RtspServer` 调回调让 `MppEncoder` 下一帧强制输出 IDR（带 SPS/PPS），首帧等待约 1 帧。

---

## 2. 目录结构

```
rknn_rtsp_camera/
├── CMakeLists.txt                 构建脚本：链接 rknn_api + librockchip_mpp + pthread
├── cmake/
│   └── aarch64-toolchain.cmake    aarch64 交叉编译工具链文件 (Cortex-A72/A53)
├── src/
│   ├── main.cpp                   命令行参数解析，调用 run_pipeline()
│   ├── pipeline/
│   │   ├── pipeline.h             运行参数结构 PipelineOptions + run_pipeline()
│   │   └── pipeline.cpp           线程调度：采集/推理/推流线程 + LatestSlot + 启停顺序
│   ├── camera/
│   │   ├── v4l2_camera.h          V4L2 采集封装接口
│   │   └── v4l2_camera.cpp        打开设备、协商格式/分辨率/帧率、mmap 取帧、时间戳
│   ├── inference/
│   │   ├── rknn_engine.h/.cpp     RKNN 模型加载、输入设置、NPU 推理、输出读取
│   │   ├── yolov5_postprocess.h/.cpp  YOLOv5 输出解码 + NMS，支持多种输出布局
│   ├── image/
│   │   ├── image_ops.h/.cpp       像素格式转换 (YUYV/NV12 → RGB、RGB → NV12)、
│   │   │                          letterbox 缩放、画框/填充/点阵文字绘制
│   ├── encoder/
│   │   ├── mpp_encoder.h/.cpp     Rockchip MPP H.264 硬件编码封装 (MppEncoder)
│   ├── rtsp/
│   │   ├── rtsp_server.h/.cpp     手写多客户端 RTSP 服务器 (TCP 信令 + 每客户端 UDP RTP)
│   │   ├── rtp_packetizer.h/.cpp  H.264 Annex-B → RTP 打包 (单 NAL / FU-A 分片)
│   ├── common/
│   │   └── detection.h            检测框结构体 Detection (坐标/置信度/类别)
├── kernel/                        ★ 内核侧参考文件，不参与应用编译（见第 4 节）
│   ├── config/
│   │   └── rk3399pro_camera_fragment.config   内核配置片段 (合并到 BSP defconfig)
│   ├── dts/rk3399pro/
│   │   ├── rk3399pro-edge-ai-camera.dts       板级设备树 (引用下面 dtsi)
│   │   └── rk3399pro-camera-imx415.dtsi       IMX415 摄像头 + MIPI/ISP 节点
│   └── drivers/
│       ├── camera/                IMX415 V4L2 subdev 驱动参考实现
│       └── npu/                   RK1808 NPU 驱动骨架（仅参考，不要编进内核）
└── 3rdparty/
    └── librknn_api/
        ├── include/rknn_api.h      RKNN 用户态头文件
        └── aarch64/                ★ 需自行放入 librknn_api.so (由板端/ SDK 拷贝)
```

### 运行所需组件的作用

| 组件 | 作用 |
| --- | --- |
| `librknn_api.so` | RKNN 用户态库。`rknn_init/rknn_run/rknn_outputs_get` 通过 `/dev/rknpu` 把推理任务下发给 NPU；必须与板端 lib 版本匹配 |
| `librockchip_mpp.so` | Rockchip MPP 媒体处理库。`MppEncoder` 用它驱动 VPU 做 H.264 硬编码，不会占满 CPU |
| 内核驱动 | V4L2/ISP 驱动负责让 `/dev/video0` 出图；rknpu 驱动负责让 `/dev/rknpu` 可用（详见第 4 节） |

---

## 3. 驱动的作用（板端内核侧）

应用本身不认识硬件寄存器，所有硬件能力都来自 **板子上运行的 BSP 内核驱动**：

1. **NPU 驱动 (`rknpu`)**
   - 应用只链接 `librknn_api`，它对 `/dev/rknpu` 发 ioctl；
   - `/dev/rknpu` 由 Rockchip BSP 内核自带的 `drivers/rknpu/` 驱动提供（对应内核符号 `CONFIG_RKNPU`、`CONFIG_RKNPU_MMU`）；
   - 板端需要做的只是：设备树里 `rknpu` / `rknpu_mmu` 节点 `status = "okay"`，并预留足够 CMA 内存（RK3399Pro 至少 256MB，本工程 DTS 预留 512MB 并加 `cma=512M` 启动参数），内核配置开启 `CONFIG_RKNPU`。
   - ⚠️ `kernel/drivers/npu/` 里的 `rknpu_drv.c` 是**参考骨架**（不完整，不真正下发推理任务），**不要编译进内核**，否则会和 BSP 自带的 rknpu 驱动抢同一个设备节点，导致 `rknn_init` 失败。实际使用的是 BSP 内核里原有的那套驱动。

2. **摄像头驱动 + ISP**
   - 传感器（本工程按 Sony IMX415 编写设备树）走 I2C 配置寄存器 + MIPI CSI-2 4-lane 输出 RAW 到 ISP，经 `rkisp1` 处理后在 `/dev/video0` 提供图像流；
   - 设备树：`kernel/dts/rk3399pro/rk3399pro-camera-imx415.dtsi`（MIPI PHY / ISP / sensor 节点）与 `rk3399pro-edge-ai-camera.dts`（板级 + NPU CMA + 网络）；
   - Rockchip BSP 内核通常已自带 `drivers/media/i2c/imx415.c` 并适配 rkisp1，多数情况直接用 BSP 驱动 + DTS 即可；`kernel/drivers/camera/imx415_v4l2.c` 是移植参考（注意里面用的是 5.10+ 的 `v4l2_subdev_state` 接口，RK3399Pro 的 4.19 内核需要改成 `v4l2_subdev_pad_config *cfg` 签名，且寄存器表是占位示例，上板前需按 datasheet 核对）。

3. **内核配置片段** `kernel/config/rk3399pro_camera_fragment.config`
   - 开启 NPU、ION/CMA/DMA-BUF、V4L2 + Media Controller、MIPI CSI、ISP、`VIDEO_ROCKCHIP_VCODEC`（MFC H.264/H.265 硬编解码）、I2C、网络、ext4/UBIFS/tmpfs、systemd 所需选项、PREEMPT 等；
   - 并入方式见文件头部注释（`merge_config.sh`）。

---

## 4. 编译

### 依赖

- aarch64 交叉编译工具链（如 `aarch64-none-linux-gnu-` / `aarch64-linux-gnu-`，或 Buildroot 的 host 工具链）
- CMake ≥ 3.13，C++17
- RKNN 头文件：`3rdparty/librknn_api/include/rknn_api.h`（已带）
- RKNN 动态库：**自行拷贝** `librknn_api.so` 到 `3rdparty/librknn_api/aarch64/`
- Rockchip MPP 开发文件：头文件 `<rockchip/rk_mpi.h>` 等 + `librockchip_mpp.so`（一般来自板端 SDK / Buildroot sysroot / 板子上 `/usr/include`、`/usr/lib`）
- 不再需要 GStreamer 及 pkg-config

### 命令

```bash
mkdir build && cd build

# 方式一：工具链在 PATH 中
cmake .. -DCMAKE_TOOLCHAIN_FILE=../cmake/aarch64-toolchain.cmake

# 方式二：手动指定工具链前缀 / sysroot（Buildroot 可 export BUILDROOT_SYSROOT=...）
cmake .. -DCMAKE_TOOLCHAIN_FILE=../cmake/aarch64-toolchain.cmake \
         -DCROSS_PREFIX=/opt/toolchains/aarch64-none-linux-gnu/bin/aarch64-none-linux-gnu-

# 如果 MPP 不在 sysroot/默认路径，再额外指定：
#   -DMPP_INCLUDE_DIR=/path/to/mpp/include -DMPP_LIBRARY=/path/to/librockchip_mpp.so

make -j$(nproc)
```

产物：`build/rknn_rtsp_camera`（`make install` 会装到 `bin/`）。

把可执行文件、`.rknn` 模型、标签文件拷到板子上运行。

---

## 5. 运行

```bash
# 基本用法
./rknn_rtsp_camera -m /opt/models/yolov5n.rknn

# 指定摄像头/分辨率/标签/阈值/码率
./rknn_rtsp_camera -m model.rknn -l labels.txt -d /dev/video0 \
    -W 1280 -H 720 -f 30 -c 0.3 -n 0.45 -B 4000 -g 30
```

播放端（同一局域网）：

```bash
ffplay -rtsp_transport udp rtsp://<板子IP>:8554/live
vlc rtsp://<板子IP>:8554/live
```

### 命令行参数

| 参数 | 说明 | 默认 |
| --- | --- | --- |
| `-m, --model PATH` | RKNN 模型文件（**必填**） | — |
| `-l, --labels PATH` | 类别名文件，每行一个 | 无 |
| `-d, --device PATH` | V4L2 设备 | `/dev/video0` |
| `-W, --width N` | 采集宽 | 1280 |
| `-H, --height N` | 采集高 | 720 |
| `-f, --fps N` | 采集帧率 | 30 |
| `-c, --conf F` | 置信度阈值 | 0.3 |
| `-n, --nms F` | NMS IoU 阈值 | 0.45 |
| `-p, --prob` | 模型输出已过 sigmoid（跳过 sigmoid） | 关 |
| `-b, --bgr` | 模型输入为 BGR（默认 RGB） | 关 |
| `-R, --no-rtsp` | 不开 RTSP，只做检测 | 关 |
| `-P, --port N` | RTSP 监听 TCP 端口 | 8554 |
| `-M, --mount PATH` | RTSP 挂载路径 | `/live` |
| `-B, --bitrate KBPS` | H.264 CBR 码率（kbps） | 4000 |
| `-g, --gop N` | 关键帧间隔（帧） | 30 |
| `-h, --help` | 帮助 | — |

> 分辨率/帧率以摄像头驱动实际协商结果为准，RTSP/SDP 和编码器都用协商后的值。

---

## 6. 推流实现说明与限制

- **多客户端**：每个 RTSP 客户端一个 control 线程，会话状态机 `INIT → READY → PLAYING`；支持 `OPTIONS / DESCRIBE / SETUP / PLAY / TEARDOWN / GET_PARAMETER`。
- **仅 RTP-over-UDP**：`SETUP` 请求 `RTP/AVP/TCP`（interleaved）会被 `461 Unsupported Transport` 拒绝；不实现 RTCP、不支持组播、仅 IPv4。
- **SDP**：`profile-level-id=640029`、`a=framerate` 与 MPP 编码器 `h264:profile=100`、`h264:level=41`、摄像头帧率对应，改编码参数要同步改 `rtsp_server.cpp` 的 `buildSDP()`。
- **RTP**：PT=96，单 NAL ≤ 1400 字节走 Single NAL Unit，超过走 FU-A；每帧最后一个 NAL 的最后一个分片置 marker；每个 session 独立 seq/SSRC。
- **关键帧**：`MPP_ENC_HEADER_MODE_EACH_IDR`，每个 IDR 前带 SPS/PPS，客户端随时接入可解码。
- 软件 `rgb_to_nv12()` 每帧在 CPU 上转换；若帧率吃紧可后续换 RGA 硬件转换。
- 调试阶段如果只想验证模型/采集，可先加 `-R` 关掉推流。

---

## 7. 与原 `rk3568_video - claude` 工程的关系

`rtsp_server.*`、`rtp_packetizer.*`、`mpp_encoder.*` 移植自该工程，主要适配点（源码注释中均以 `【移植时额外修改】` 标出）：

1. 去掉 `common.h` / `Config` 编译期常量，分辨率、帧率、码率、GOP、端口等全部运行时传入；
2. 编码器不再自带线程，改为 `encode()` 单帧调用 + 输出回调；输入改为紧凑 NV12（本工程在 RGB24 上画框，新增 `rgb_to_nv12()`）；
3. `RtspServer` 通过 `set_idr_callback()` / `set_callback()` 注入回调，不再依赖 `EncoderModule*`；
4. 时间戳统一用微秒；
5. 编码/推流参数由 `-B/--bitrate`、`-g/--gop` 指定（原 GStreamer 版的 `-e/-E` 已移除）。
