/* SPDX-License-Identifier: MIT */
/*
 * rtsp_server.h — 多客户端 RTSP/RTP 服务器（手写 socket 版，替代 gst-rtsp-server）
 *
 * 来源: 移植自 rk3568_video - claude 的 include/rtsp_server.h + src/rtsp_server.cpp。
 * 完全手写，不引入 live555 / ffmpeg-rtsp / gstreamer，只依赖 POSIX socket。
 *
 * 【移植时额外修改】(相对 rk3568_video 原版的改动)
 *   1. 去掉对 EncoderModule 的依赖: 原版构造时要传 EncoderModule* 以便 PLAY 时调
 *      forceIdr(); 这里改成 set_idr_callback() 注入任意回调
 *      (本工程接的是 MppEncoder::request_idr)。
 *   2. 去掉对 common.h / Config 全局常量的依赖: 端口、挂载路径、宽高、帧率改为
 *      start(port, mount, width, height, fps) 运行时传入 (原版是编译期常量)。
 *   3. 对外接口改成与本工程 pipeline 风格一致: is_running() / has_client() /
 *      broadcast_frame() / session_count(), 对应原版 broadcastPacket() / sessionCount()。
 *   4. SDP 的 s= / a=tool: 名称由 "RK3568 AI Monitor" 改为 "RK3399Pro AI Camera" /
 *      "rknn_rtsp_camera"; a=framerate 取 start() 传入的 fps。
 *   5. 日志由原工程的 LOG_INFO/LOG_WARN 宏改为本文件内的 fprintf(stderr) 宏。
 *
 * 功能:
 *   在 TCP 端口上接受 RTSP 客户端 (VLC / ffplay / gst-rtspsrc / …) 连接,
 *   通过文本协议协商后, 向每个 PLAYING 状态的客户端单播 H.264/RTP 流。
 *   客户端 URL: rtsp://<board-ip>:<port>/<mount>
 *
 * 设计要点:
 *   1. 支持多客户端并发拉流 (实际上限受码率/CPU 制约)
 *   2. 仅 RTP-over-UDP; TCP interleaved (RTP/AVP/TCP) 直接 461 拒绝
 *   3. 客户端 PLAY 时调一次 idr 回调, 让下一帧编码为 IDR,
 *      把首帧等待从 ≤1 个 GOP 降到约 1 帧
 *   4. NAL/FU-A/RTP 打包逻辑在 rtp_packetizer.h 里
 *
 * 协议方法支持:
 *   OPTIONS        — 广告支持的方法
 *   DESCRIBE       — 返回 SDP
 *   SETUP          — 解析 client_port, 建立 udp socket, 分配 server_port
 *   PLAY           — 状态切到 PLAYING, 触发 idr 回调
 *   TEARDOWN       — 结束会话
 *   GET_PARAMETER  — 当 NAT keepalive 用, 回 200 OK
 *
 * 线程模型:
 *   accept 线程 (RtspServer::acceptLoop):
 *     listen TCP -> accept() -> spawn 一个 control 线程, 加入 sessions_
 *   control 线程 × N (RtspSession::controlLoop):
 *     收 RTSP 文本请求 -> 分发处理 -> 回响应
 *   output 线程 (pipeline.cpp 的 output_thread):
 *     每编码完一帧 -> RtspServer::broadcast_frame()
 *       -> 加锁 copy vector<shared_ptr<RtspSession>>, 释放锁
 *       -> 对每个 PLAYING 会话: sendEncodedFrame() -> sendto(udp_fd)
 *
 * 并发同步:
 *   - sessions_mutex_ 保护 sessions_ 列表 (accept 写、control 移除、output 线程读)
 *   - 锁内只复制 vector<shared_ptr>, 发包动作在锁外
 *   - 每个 session 独占自己的 udp_fd + control_fd, sendto/send 无需用户态锁
 */

#ifndef RTSP_SERVER_H
#define RTSP_SERVER_H

#include "rtp_packetizer.h"

#include <netinet/in.h>  // ::sockaddr_in（成员变量类型需要完整类型，必须在头里 include）

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace Rtsp {

// ---- 默认监听端口 ----
// 8554 是 RTSP 业内事实默认（非特权端口）。RFC 标准 554 需要 root。
constexpr uint16_t DEFAULT_PORT = 8554;

// ---- 单 session recv 缓冲上限 ----
// 8KB 足够任何合理的 RTSP 请求；超过即视为恶意/异常，断开
constexpr int MAX_RECV_BUFFER = 8 * 1024;

/*
 * RtspSession — 每客户端一份的会话状态
 */
class RtspSession : public std::enable_shared_from_this<RtspSession> {
public:
    /*
     * @param control_fd  accept() 返回的 TCP 文件描述符（会被 session 接管）
     * @param client_ip   客户端 IPv4 字符串（仅用于日志/目标地址）
     * @param idr_cb      PLAY 时调用的"下一帧强制 IDR"回调，可为空
     *                    【移植时额外修改】原版这里传的是 EncoderModule*
     * @param fps         推流帧率, 写进 SDP 的 a=framerate
     *                    【移植时额外修改】原版取自全局 Config::FPS
     */
    RtspSession(int control_fd,
                const std::string &client_ip,
                std::function<void()> idr_cb,
                int fps);

    ~RtspSession();

    /* 启动 control 线程开始处理 RTSP 请求 (须先加入 sessions_ 再调, 避免漏掉 PLAY) */
    void start();

    /*
     * 通知 session 立即结束: shutdown control_fd 唤醒阻塞中的 recv, 置 stopping_=true。
     * 不阻塞; 不 join 线程。线程的 join 在析构里发生。
     */
    void stop();

    /* 是否处于 PLAYING 状态 (broadcast_frame 据此筛选) */
    bool isPlaying() const { return state_.load() == State::PLAYING; }

    /* control 线程是否已经退出 (server 用来回收已结束的 session) */
    bool finished() const { return finished_.load(); }

    /*
     * 把一帧编码后的 H.264 数据通过 RTP 发给本客户端。
     * 由 output 线程调用; 线程安全 (每 session 独占 udp_fd 和 rtp_state_)。
     */
    void sendEncodedFrame(const uint8_t *data, int size, uint32_t timestamp_90k);

private:
    // RTSP 状态机
    enum class State { INIT, READY, PLAYING };

    // 已解析的 RTSP 请求
    struct Request {
        std::string method;    // OPTIONS / DESCRIBE / SETUP / PLAY / TEARDOWN / GET_PARAMETER
        std::string uri;       // 完整 URL，如 rtsp://x/live
        std::string version;   // RTSP/1.0
        std::string cseq;      // CSeq 头字段，必须 echo
        std::string session;   // Session 头字段
        std::string transport; // Transport 头字段（仅 SETUP 用）
    };

    // control 线程入口（self 是 shared_ptr 自指，确保线程跑完前 session 不析构）
    void controlLoop(std::shared_ptr<RtspSession> self);

    // 从 recv 缓冲区切出一个完整 RTSP 请求（按 \r\n\r\n）；切不出返回 false
    bool extractRequest(std::string &out);

    // 解析一个请求文本块到 Request 结构
    bool parseRequest(const std::string &raw, Request &out);

    // 各方法处理器
    void handleOptions(const Request &req);
    void handleDescribe(const Request &req);
    void handleSetup(const Request &req);
    void handlePlay(const Request &req);
    void handleTeardown(const Request &req);
    void handleGetParameter(const Request &req);

    // 错误响应
    void sendError(const std::string &cseq, int code, const char *reason);

    // 通用响应工具：发送一个完整 RTSP 响应到 control_fd_
    void sendResponse(const std::string &resp);

    // 解析 Transport: header，从 client_port=X-Y 提取 X；若是 TCP 模式返回 false
    bool parseTransport(const std::string &transport_hdr,
                        uint16_t &client_rtp_port,
                        bool &is_tcp);

    // 生成 SDP（DESCRIBE 响应体）
    std::string buildSDP();

    // ---- 网络 ----
    int control_fd_;              // RTSP 命令 TCP socket
    int udp_fd_;                  // RTP 数据 UDP socket（SETUP 时创建）
    std::string client_ip_;       // 客户端 IPv4（accept getpeername 取到）
    // 注意 ::sockaddr_in 强制全局命名空间查找 —— 写 `struct sockaddr_in` 会被
    // C++ 当作 `Rtsp::sockaddr_in`（一个新的前置声明），导致编译错。
    ::sockaddr_in client_rtp_addr_;  // 客户端 RTP 端口（SETUP 协商得到）
    uint16_t server_rtp_port_;    // 本端 RTP 源端口（getsockname 取）

    // ---- RTSP / RTP 状态 ----
    std::atomic<State> state_;    // INIT / READY / PLAYING
    std::string session_id_;      // 8 位 hex，SETUP 时生成
    Rtp::SessionState rtp_state_; // seq + ssrc（per-session 独立）

    // ---- 强制 IDR 回调（PLAY 时调用） ----
    // 【移植时额外修改】原版是 EncoderModule* encoder_
    std::function<void()> idr_cb_;
    int fps_;                     // SDP 里的 a=framerate（【移植时额外修改】新增成员）

    // ---- 接收缓冲区 ----
    std::string recv_buffer_;

    // ---- 线程控制 ----
    std::thread control_thread_;
    std::atomic<bool> stopping_;
    std::atomic<bool> finished_;
};

/*
 * RtspServer — 顶层服务器，管理 accept 线程和 sessions 列表
 */
class RtspServer {
public:
    RtspServer();
    ~RtspServer();

    /*
     * start — 绑定端口、启动 accept 线程
     *
     * 【移植时额外修改】原版是 RtspServer(EncoderModule*, port) + 无参 start();
     * 这里改成把全部推流参数集中到 start() 传入, 因为本工程的宽高帧率是
     * 摄像头驱动协商出来的运行时值。
     *
     * @param port    监听 TCP 端口 (通常 8554)
     * @param mount   挂载路径, 如 "/live" (只用于日志, RTSP 服务器不校验路径)
     * @param width   视频宽 (仅日志用)
     * @param height  视频高 (仅日志用)
     * @param fps     帧率 (写进 SDP)
     * @return 0=成功, -1=失败（端口占用、权限等）
     */
    int start(uint16_t port, const std::string &mount,
              int width, int height, int fps);

    /*
     * stop — 优雅退出: shutdown listen_fd 唤醒 accept; 通知所有 session 退出;
     * 等待 accept 线程 join。必须在 output 线程退出之后调用, 否则
     * broadcast_frame 可能访问正在析构的 sessions。
     */
    void stop();

    /* 服务器是否已启动 (【移植时额外修改】对应原 gstreamer 版的 is_running) */
    bool is_running() const { return running_.load(); }

    /* 当前是否有 PLAYING 的客户端 (【移植时额外修改】对应原 gstreamer 版的 has_client) */
    bool has_client();

    /* 当前 PLAYING 客户端数 */
    int session_count();

    /*
     * 设置 PLAY 时触发的"下一帧强制 IDR"回调。
     * 须在 start() 之前设置; accept 线程后续创建的 session 会拷贝一份该回调。
     * 【移植时额外修改】原版通过构造函数传 EncoderModule* 实现同样目的。
     */
    void set_idr_callback(std::function<void()> cb) { idr_cb_ = std::move(cb); }

    /*
     * broadcast_frame — 把一帧编码后的 H.264 数据广播给所有 PLAYING 客户端。
     * 由 output 线程调用。
     *
     * 【移植时额外修改】原版名字是 broadcastPacket(data, size, pts_us, keyframe),
     * 这里改名并把 data 改为 const, 方便传入 MppEncoder 回调里的 const 缓冲。
     *
     * @param data    H.264 Annex-B 码流
     * @param size    字节数
     * @param pts_us  显示时间戳（微秒）; RTP 时间戳按 pts_us*9/100 换算成 90kHz
     * @param keyframe 是否关键帧（仅日志/预留用）
     */
    void broadcast_frame(const uint8_t *data, int size, int64_t pts_us, bool keyframe);

private:
    void acceptLoop();          // accept 线程主体

    // 在 broadcast 时顺手回收 finished_ 的 session（无独立 reaper 线程）
    void reapFinishedLocked();  // 调用者必须已持 sessions_mutex_

    std::function<void()> idr_cb_;  // 【移植时额外修改】原版是 EncoderModule*
    std::string mount_;             // 挂载路径（仅用于日志）
    int width_;                     // 视频宽（仅用于日志）
    int height_;                    // 视频高（仅用于日志）
    int fps_;                       // 帧率（传给 session 写进 SDP）
    uint16_t port_;
    int listen_fd_;
    std::thread accept_thread_;
    std::atomic<bool> running_;

    std::mutex sessions_mutex_;
    std::vector<std::shared_ptr<RtspSession>> sessions_;
};

}  /* namespace Rtsp */

#endif /* RTSP_SERVER_H */
