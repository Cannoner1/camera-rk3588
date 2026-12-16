/* SPDX-License-Identifier: MIT */
/*
 * rtsp_server.cpp — 多客户端 RTSP/RTP 服务器（实现）
 *
 * 来源: 移植自 rk3568_video - claude 的 src/rtsp_server.cpp。
 *
 * 【移植时额外修改】(相对原版的改动, 逻辑主体不变)
 *   - 去掉 #include "encoder.h" / "common.h", 不再引用 Config 与 LOG_* 宏,
 *     日志改用本文件顶部定义的 RTSP_INFO/RTSP_WARN/RTSP_ERROR (fprintf 到 stderr);
 *   - RtspSession 构造参数由 EncoderModule* 改为 std::function<void()> idr 回调,
 *     并新增 fps 参数给 buildSDP 使用;
 *   - RtspServer 改为无参构造 + start(port, mount, width, height, fps),
 *     新增 is_running() / has_client() / set_idr_callback();
 *   - broadcastPacket() 改名 broadcast_frame(), 参数 pts 明确为微秒;
 *   - SDP 的会话名/工具名改为本工程名字, 帧率用成员 fps_。
 *
 * 关键实现技巧 (与原版一致):
 *
 * 1. 线程生命周期 & shared_from_this
 *    Session 启动时 control 线程捕获 `shared_from_this()`, 自此 session 至少有
 *    一个引用持有。线程退出时这个引用释放; 当 vector 里也没有引用了, Session 析构。
 *    如果析构发生在 control 线程内部 (thread joining itself), 用 detach() 规避自死锁。
 *
 * 2. 锁内只 copy, 发包在锁外
 *    broadcast_frame 持 sessions_mutex_ 时仅 copy `vector<shared_ptr>`,
 *    立刻释放锁, 再迭代调每个 session 的 sendEncodedFrame。这样 SETUP/TEARDOWN
 *    永远不会被一次广播阻塞。
 *
 * 3. UDP fd O_NONBLOCK + EAGAIN 静默丢包
 *    一个慢客户端的内核 sndbuf 满, 不能拖垮 output 线程 (其他客户端、编码帧率都会受影响)。
 *    所以 fd 设 O_NONBLOCK, sendto 返回 EAGAIN 时直接丢包。
 *
 * 4. server_port 分配
 *    SETUP 响应里要带 `server_port=A-B` 告诉客户端"我的 RTP 源端口"。做法是
 *    bind(udp_fd, port=0), 再 getsockname() 拿到内核分配的端口。
 */

#include "rtsp_server.h"

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <random>
#include <sstream>

/* 【移植时额外修改】原工程用 common.h 里的 LOG_TAG/LOG_* 宏, 这里自带一套简单日志 */
#define RTSP_INFO(fmt, ...)  fprintf(stderr, "[RTSP][INFO ] " fmt "\n", ##__VA_ARGS__)
#define RTSP_WARN(fmt, ...)  fprintf(stderr, "[RTSP][WARN ] " fmt "\n", ##__VA_ARGS__)
#define RTSP_ERROR(fmt, ...) fprintf(stderr, "[RTSP][ERROR] " fmt "\n", ##__VA_ARGS__)

namespace Rtsp {

// =============================================================================
// 工具函数
// =============================================================================

namespace {

/*
 * 不区分大小写比较两个 std::string 是否相等（用于 RTSP header 名匹配）
 */
bool iequals(const std::string &a, const std::string &b)
{
    if (a.size() != b.size())
        return false;
    for (size_t i = 0; i < a.size(); i++) {
        if (std::tolower((unsigned char)a[i]) != std::tolower((unsigned char)b[i]))
            return false;
    }
    return true;
}

/*
 * 修剪字符串两端空白
 */
std::string trim(const std::string &s)
{
    size_t b = 0, e = s.size();
    while (b < e && std::isspace((unsigned char)s[b])) b++;
    while (e > b && std::isspace((unsigned char)s[e - 1])) e--;
    return s.substr(b, e - b);
}

/*
 * 生成 8 位 hex session id，加密强度无关，只要唯一即可
 */
std::string generateSessionId()
{
    static thread_local std::mt19937_64 rng{std::random_device{}()};
    std::uniform_int_distribution<uint32_t> dist;
    char buf[16];
    std::snprintf(buf, sizeof(buf), "%08X", dist(rng));
    return std::string(buf);
}

/*
 * 生成一个 32 位随机 SSRC（每条 RTP 流独立）
 */
uint32_t generateSsrc()
{
    static thread_local std::mt19937_64 rng{std::random_device{}()};
    return (uint32_t)std::uniform_int_distribution<uint32_t>{}(rng);
}

/*
 * 当前 RFC 3339 风格的日期串，写入 Date: 头（部分挑剔客户端会读）
 */
std::string httpDate()
{
    char buf[128];
    time_t t = time(nullptr);
    struct tm tmv;
    gmtime_r(&t, &tmv);
    strftime(buf, sizeof(buf), "%a, %d %b %Y %H:%M:%S GMT", &tmv);
    return std::string(buf);
}

}  /* anonymous namespace */

// =============================================================================
// RtspSession - 构造 / 析构
// =============================================================================

RtspSession::RtspSession(int control_fd,
                         const std::string &client_ip,
                         std::function<void()> idr_cb,
                         int fps)
    : control_fd_(control_fd)
    , udp_fd_(-1)
    , client_ip_(client_ip)
    , server_rtp_port_(0)
    , state_(State::INIT)
    , rtp_state_{0, generateSsrc()}
    , idr_cb_(std::move(idr_cb))   // 【移植时额外修改】原版 encoder_(encoder)
    , fps_(fps > 0 ? fps : 30)     // 【移植时额外修改】原版没有 fps 成员
    , stopping_(false)
    , finished_(false)
{
    memset(&client_rtp_addr_, 0, sizeof(client_rtp_addr_));
}

RtspSession::~RtspSession()
{
    // 不主动 stop()，让 server.stop() 或 finished 回收路径来。
    // 这里只确保线程被妥善处理。
    if (control_thread_.joinable()) {
        // 如果析构发生在 control 线程自己内部（thread joining itself 会
        // 死锁），就 detach；否则 join 等线程退出。
        if (control_thread_.get_id() == std::this_thread::get_id()) {
            control_thread_.detach();
        } else {
            control_thread_.join();
        }
    }
    if (control_fd_ >= 0) ::close(control_fd_);
    if (udp_fd_ >= 0) ::close(udp_fd_);
    RTSP_INFO("session 已析构 (client=%s)", client_ip_.c_str());
}

// =============================================================================
// RtspSession::start - 启动 control 线程
// =============================================================================
void RtspSession::start()
{
    // shared_from_this() 拿到自身的 shared_ptr，作为线程 lambda 的捕获，
    // 保证 control loop 跑完之前 session 不会析构。
    auto self = shared_from_this();
    control_thread_ = std::thread([self]() {
        self->controlLoop(self);
    });
}

// =============================================================================
// RtspSession::stop - 通知退出（不阻塞）
// =============================================================================
void RtspSession::stop()
{
    if (stopping_.exchange(true))
        return;  // 幂等

    // shutdown 唤醒可能阻塞在 recv 上的 control 线程
    if (control_fd_ >= 0) {
        ::shutdown(control_fd_, SHUT_RDWR);
    }
    // shutdown UDP 没意义，close 在析构里做。这里仅唤醒 control。
}

// =============================================================================
// RtspSession::controlLoop - control 线程主体
// =============================================================================
void RtspSession::controlLoop(std::shared_ptr<RtspSession> self)
{
    // self 的存在意义是让 shared_ptr 引用计数活到函数返回，
    // 保证 controlLoop 跑完前 session 不会被析构。函数体内不需要用它。
    (void)self;

    RTSP_INFO("session 启动 (client=%s, fd=%d, ssrc=0x%08X)",
              client_ip_.c_str(), control_fd_, rtp_state_.ssrc);

    char chunk[2048];
    while (!stopping_.load()) {
        ssize_t n = ::recv(control_fd_, chunk, sizeof(chunk), 0);
        if (n == 0) {
            RTSP_INFO("session client=%s 主动关闭连接", client_ip_.c_str());
            break;
        }
        if (n < 0) {
            if (errno == EINTR)
                continue;
            // shutdown 触发的退出走这里（errno 通常 EBADF/ECONNRESET）
            if (!stopping_.load()) {
                RTSP_WARN("session client=%s recv 错误: %s",
                          client_ip_.c_str(), strerror(errno));
            }
            break;
        }

        // 累积到接收缓冲区
        recv_buffer_.append(chunk, (size_t)n);
        if ((int)recv_buffer_.size() > MAX_RECV_BUFFER) {
            RTSP_WARN("session client=%s recv 缓冲超过 %d，断开",
                      client_ip_.c_str(), MAX_RECV_BUFFER);
            break;
        }

        // 把缓冲里所有完整请求都处理掉
        std::string raw;
        while (extractRequest(raw)) {
            Request req;
            if (!parseRequest(raw, req)) {
                RTSP_WARN("session client=%s 收到不可解析的请求", client_ip_.c_str());
                sendError("0", 400, "Bad Request");
                stopping_.store(true);
                break;
            }

            const std::string &m = req.method;
            if      (iequals(m, "OPTIONS"))       handleOptions(req);
            else if (iequals(m, "DESCRIBE"))      handleDescribe(req);
            else if (iequals(m, "SETUP"))         handleSetup(req);
            else if (iequals(m, "PLAY"))          handlePlay(req);
            else if (iequals(m, "TEARDOWN"))      { handleTeardown(req); stopping_.store(true); }
            else if (iequals(m, "GET_PARAMETER")) handleGetParameter(req);
            else {
                RTSP_WARN("session client=%s 收到不支持的方法 %s",
                          client_ip_.c_str(), m.c_str());
                sendError(req.cseq, 501, "Not Implemented");
            }
        }
    }

    finished_.store(true);
    RTSP_INFO("session control 线程退出 (client=%s)", client_ip_.c_str());
    // 函数返回时 self 释放；如果是最后一个引用，session 在本线程内析构 —
    // 析构函数检测到 thread::get_id() 相同会 detach 自己，不会死锁。
}

// =============================================================================
// RtspSession::extractRequest - 从 recv_buffer_ 切出一个完整请求
// =============================================================================
/*
 * RTSP 请求块以 \r\n\r\n 结束（本服务器实现的所有方法都没有请求体）。
 * 返回 true 表示提取了一个，并从 buffer 删除。
 */
bool RtspSession::extractRequest(std::string &out)
{
    size_t pos = recv_buffer_.find("\r\n\r\n");
    if (pos == std::string::npos)
        return false;
    out = recv_buffer_.substr(0, pos + 4);
    recv_buffer_.erase(0, pos + 4);
    return true;
}

// =============================================================================
// RtspSession::parseRequest - 解析请求文本到结构体
// =============================================================================
bool RtspSession::parseRequest(const std::string &raw, Request &out)
{
    std::istringstream iss(raw);
    std::string line;

    // 第一行：METHOD URI VERSION
    if (!std::getline(iss, line))
        return false;
    if (!line.empty() && line.back() == '\r')
        line.pop_back();

    std::istringstream firstLine(line);
    if (!(firstLine >> out.method >> out.uri >> out.version))
        return false;

    // 后续行：Header: value
    while (std::getline(iss, line)) {
        if (!line.empty() && line.back() == '\r')
            line.pop_back();
        if (line.empty())
            break;  // 空行 = headers 结束

        size_t colon = line.find(':');
        if (colon == std::string::npos)
            continue;
        std::string name = trim(line.substr(0, colon));
        std::string val  = trim(line.substr(colon + 1));

        if      (iequals(name, "CSeq"))      out.cseq = val;
        else if (iequals(name, "Session"))   out.session = val;
        else if (iequals(name, "Transport")) out.transport = val;
        // 其他头字段（User-Agent / Accept / Authorization 等）忽略
    }
    return true;
}

// =============================================================================
// RtspSession::sendResponse - 写一整个响应到 control TCP socket
// =============================================================================
void RtspSession::sendResponse(const std::string &resp)
{
    if (control_fd_ < 0)
        return;
    // RTSP 响应一般很短（< 2KB）；用 MSG_NOSIGNAL 避免对端关闭后 SIGPIPE
    ssize_t n = ::send(control_fd_, resp.data(), resp.size(), MSG_NOSIGNAL);
    if (n < 0) {
        RTSP_WARN("session client=%s 响应发送失败: %s",
                  client_ip_.c_str(), strerror(errno));
    }
}

// =============================================================================
// RtspSession::sendError - 简短错误响应
// =============================================================================
void RtspSession::sendError(const std::string &cseq, int code, const char *reason)
{
    std::ostringstream os;
    os << "RTSP/1.0 " << code << " " << reason << "\r\n"
       << "CSeq: " << (cseq.empty() ? "0" : cseq) << "\r\n"
       << "Date: " << httpDate() << "\r\n"
       << "\r\n";
    sendResponse(os.str());
}

// =============================================================================
// RtspSession::handleOptions
// =============================================================================
void RtspSession::handleOptions(const Request &req)
{
    std::ostringstream os;
    os << "RTSP/1.0 200 OK\r\n"
       << "CSeq: " << req.cseq << "\r\n"
       << "Date: " << httpDate() << "\r\n"
       << "Public: OPTIONS, DESCRIBE, SETUP, PLAY, TEARDOWN, GET_PARAMETER\r\n"
       << "\r\n";
    sendResponse(os.str());
}

// =============================================================================
// RtspSession::buildSDP - DESCRIBE 响应体
// =============================================================================
/*
 * 注意:
 *   - m=video 0 — 端口写 0，由 SETUP 的 client_port 协商
 *   - 不放 sprop-parameter-sets: 依赖 MPP 的 EACH_IDR header mode + PLAY 时
 *     触发 IDR，新客户端约 1 帧后即可解码。
 *   - profile-level-id=640029 表示 High Profile @ Level 4.1（1080p@30fps），
 *     必须与 mpp_encoder.cpp 里的 h264:profile=100 / h264:level=41 保持一致,
 *     改编码参数时这里要同步改。
 *   - a=control:trackID=0 让 SETUP 的 URL 能定位到单一 track
 *   - b=AS:4000 是 bandwidth hint，告诉客户端预估码率（kbps）
 *
 * 【移植时额外修改】s= / a=tool: 名字换成 rknn_rtsp_camera 工程; 帧率用 fps_。
 */
std::string RtspSession::buildSDP()
{
    std::ostringstream sdp;
    sdp << "v=0\r\n"
        << "o=- 0 0 IN IP4 0.0.0.0\r\n"
        << "s=RK3399Pro AI Camera\r\n"
        << "c=IN IP4 0.0.0.0\r\n"
        << "t=0 0\r\n"
        << "a=tool:rknn_rtsp_camera\r\n"
        << "a=range:npt=0-\r\n"
        << "m=video 0 RTP/AVP 96\r\n"
        << "b=AS:4000\r\n"
        << "a=rtpmap:96 H264/90000\r\n"
        << "a=fmtp:96 packetization-mode=1;profile-level-id=640029\r\n"
        << "a=framerate:" << fps_ << "\r\n"
        << "a=control:trackID=0\r\n";
    return sdp.str();
}

// =============================================================================
// RtspSession::handleDescribe
// =============================================================================
void RtspSession::handleDescribe(const Request &req)
{
    std::string sdp = buildSDP();
    std::ostringstream os;
    os << "RTSP/1.0 200 OK\r\n"
       << "CSeq: " << req.cseq << "\r\n"
       << "Date: " << httpDate() << "\r\n"
       << "Content-Base: " << req.uri << "/\r\n"
       << "Content-Type: application/sdp\r\n"
       << "Content-Length: " << sdp.size() << "\r\n"
       << "\r\n"
       << sdp;
    sendResponse(os.str());
}

// =============================================================================
// RtspSession::parseTransport
// =============================================================================
/*
 * Transport: RTP/AVP;unicast;client_port=8000-8001
 * Transport: RTP/AVP/UDP;unicast;client_port=8000-8001
 * Transport: RTP/AVP/TCP;unicast;interleaved=0-1   ← 本服务器拒绝
 *
 * 返回 false 表示要拒绝（TCP interleaved 或解析失败）。
 */
bool RtspSession::parseTransport(const std::string &transport_hdr,
                                 uint16_t &client_rtp_port,
                                 bool &is_tcp)
{
    is_tcp = false;
    client_rtp_port = 0;

    // 拆 ";" 分隔的段
    std::istringstream iss(transport_hdr);
    std::string seg;
    bool got_port = false;
    while (std::getline(iss, seg, ';')) {
        seg = trim(seg);
        if (seg.empty())
            continue;

        // 检测 TCP 隧道
        if (seg.find("/TCP") != std::string::npos ||
            seg.find("interleaved=") != std::string::npos) {
            is_tcp = true;
        }

        // client_port=X-Y 或 client_port=X
        const std::string prefix = "client_port=";
        if (seg.compare(0, prefix.size(), prefix) == 0) {
            std::string val = seg.substr(prefix.size());
            int x = std::atoi(val.c_str());
            if (x > 0 && x < 65536) {
                client_rtp_port = (uint16_t)x;
                got_port = true;
            }
        }
    }

    if (is_tcp) return false;
    if (!got_port) return false;
    return true;
}

// =============================================================================
// RtspSession::handleSetup
// =============================================================================
/*
 * 关键步骤:
 *   1. 解析 Transport，拒绝 TCP 模式
 *   2. 创建 UDP socket，bind 到 port=0 让内核分配一个 server_port
 *   3. 解析客户端 IP/port 到 client_rtp_addr_
 *   4. 生成 session_id，状态 INIT->READY
 *   5. 响应带 Transport（含 server_port、ssrc）和 Session
 */
void RtspSession::handleSetup(const Request &req)
{
    uint16_t client_rtp_port = 0;
    bool is_tcp = false;
    if (!parseTransport(req.transport, client_rtp_port, is_tcp)) {
        if (is_tcp) {
            RTSP_WARN("session client=%s 请求 TCP 隧道，已拒绝", client_ip_.c_str());
            sendError(req.cseq, 461, "Unsupported Transport");
        } else {
            RTSP_WARN("session client=%s SETUP Transport 头不可解析: %s",
                      client_ip_.c_str(), req.transport.c_str());
            sendError(req.cseq, 400, "Bad Request");
        }
        stopping_.store(true);
        return;
    }

    // 创建 UDP 发送 socket
    udp_fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (udp_fd_ < 0) {
        RTSP_ERROR("session client=%s 创建 UDP socket 失败: %s",
                   client_ip_.c_str(), strerror(errno));
        sendError(req.cseq, 500, "Internal Server Error");
        stopping_.store(true);
        return;
    }

    // 增大 sndbuf 减少高码率下的内核丢包；失败不致命
    int sndbuf = 512 * 1024;
    ::setsockopt(udp_fd_, SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf));

    // 设为非阻塞 — 慢客户端不能拖垮 output 线程
    int flags = ::fcntl(udp_fd_, F_GETFL, 0);
    ::fcntl(udp_fd_, F_SETFL, flags | O_NONBLOCK);

    // bind 到 port=0 让内核分配一个本地源端口
    ::sockaddr_in local{};
    local.sin_family = AF_INET;
    local.sin_addr.s_addr = htonl(INADDR_ANY);
    local.sin_port = 0;
    if (::bind(udp_fd_, (::sockaddr *)&local, sizeof(local)) < 0) {
        RTSP_ERROR("session client=%s bind UDP 失败: %s",
                   client_ip_.c_str(), strerror(errno));
        sendError(req.cseq, 500, "Internal Server Error");
        stopping_.store(true);
        return;
    }

    socklen_t llen = sizeof(local);
    ::getsockname(udp_fd_, (::sockaddr *)&local, &llen);
    server_rtp_port_ = ntohs(local.sin_port);

    // 客户端目标地址
    memset(&client_rtp_addr_, 0, sizeof(client_rtp_addr_));
    client_rtp_addr_.sin_family = AF_INET;
    client_rtp_addr_.sin_port   = htons(client_rtp_port);
    if (::inet_pton(AF_INET, client_ip_.c_str(), &client_rtp_addr_.sin_addr) <= 0) {
        RTSP_ERROR("session client=%s inet_pton 失败", client_ip_.c_str());
        sendError(req.cseq, 500, "Internal Server Error");
        stopping_.store(true);
        return;
    }

    // 生成 session id（首次 SETUP）；后续 SETUP 复用同一个
    if (session_id_.empty())
        session_id_ = generateSessionId();

    state_.store(State::READY);

    RTSP_INFO("session client=%s SETUP ok: client_port=%u server_port=%u session=%s",
              client_ip_.c_str(), client_rtp_port, server_rtp_port_,
              session_id_.c_str());

    // 响应
    std::ostringstream os;
    os << "RTSP/1.0 200 OK\r\n"
       << "CSeq: " << req.cseq << "\r\n"
       << "Date: " << httpDate() << "\r\n"
       << "Transport: RTP/AVP;unicast"
       << ";client_port=" << client_rtp_port << "-" << (client_rtp_port + 1)
       << ";server_port=" << server_rtp_port_ << "-" << (server_rtp_port_ + 1)
       << ";ssrc="
       << std::hex << rtp_state_.ssrc << std::dec
       << "\r\n"
       << "Session: " << session_id_ << ";timeout=60\r\n"
       << "\r\n";
    sendResponse(os.str());
}

// =============================================================================
// RtspSession::handlePlay
// =============================================================================
void RtspSession::handlePlay(const Request &req)
{
    if (state_.load() != State::READY) {
        RTSP_WARN("session client=%s PLAY 时状态不是 READY", client_ip_.c_str());
        sendError(req.cseq, 455, "Method Not Valid In This State");
        return;
    }

    // 触发强制 IDR，让新客户端立即拿到可解码帧（最坏等到下一帧编码完）
    // 【移植时额外修改】原版是 encoder_->forceIdr(), 这里改为通用回调
    if (idr_cb_) {
        idr_cb_();
    }

    state_.store(State::PLAYING);
    RTSP_INFO("session client=%s PLAY → PLAYING (session=%s)",
              client_ip_.c_str(), session_id_.c_str());

    // RTP-Info 的 seq 和 rtptime 是首包的预测值；客户端用来同步 seq 起点。
    // 真实首包的 seq 从 rtp_state_.seq 起，但 PLAY 时还没发包，seq=0；
    // rtptime 同理，先报 0 即可。
    std::ostringstream os;
    os << "RTSP/1.0 200 OK\r\n"
       << "CSeq: " << req.cseq << "\r\n"
       << "Date: " << httpDate() << "\r\n"
       << "Session: " << session_id_ << "\r\n"
       << "Range: npt=0.000-\r\n"
       << "RTP-Info: url=" << req.uri << "/trackID=0;seq=0;rtptime=0\r\n"
       << "\r\n";
    sendResponse(os.str());
}

// =============================================================================
// RtspSession::handleTeardown
// =============================================================================
void RtspSession::handleTeardown(const Request &req)
{
    RTSP_INFO("session client=%s TEARDOWN", client_ip_.c_str());
    state_.store(State::INIT);

    std::ostringstream os;
    os << "RTSP/1.0 200 OK\r\n"
       << "CSeq: " << req.cseq << "\r\n"
       << "Date: " << httpDate() << "\r\n"
       << "Session: " << session_id_ << "\r\n"
       << "\r\n";
    sendResponse(os.str());
}

// =============================================================================
// RtspSession::handleGetParameter
// =============================================================================
/*
 * 客户端（特别是 VLC）会用 GET_PARAMETER 当 keepalive，每 ~60 秒发一次。
 * 不返 200 OK 会被客户端当成连接死了。
 */
void RtspSession::handleGetParameter(const Request &req)
{
    std::ostringstream os;
    os << "RTSP/1.0 200 OK\r\n"
       << "CSeq: " << req.cseq << "\r\n"
       << "Date: " << httpDate() << "\r\n"
       << "Session: " << session_id_ << "\r\n"
       << "\r\n";
    sendResponse(os.str());
}

// =============================================================================
// RtspSession::sendEncodedFrame - output 线程通过 RtspServer 来调
// =============================================================================
void RtspSession::sendEncodedFrame(const uint8_t *data, int size, uint32_t ts_90k)
{
    if (state_.load() != State::PLAYING || udp_fd_ < 0)
        return;

    int fd = udp_fd_;
    const ::sockaddr_in &dest = client_rtp_addr_;
    Rtp::SendFn send = [fd, &dest](const uint8_t *pkt, int len) {
        ssize_t sent = ::sendto(fd, pkt, len, 0,
                                (const ::sockaddr *)&dest, sizeof(dest));
        // EAGAIN/EWOULDBLOCK: 内核 sndbuf 满，丢包；这是预期 — 慢客户端隔离手段。
        (void)sent;  // 静默丢包；如需调试可恢复日志
    };

    Rtp::packetizeFrame(data, size, ts_90k, rtp_state_, send);
}

// =============================================================================
// RtspServer - 顶层服务器
// =============================================================================

RtspServer::RtspServer()
    : width_(0)
    , height_(0)
    , fps_(30)
    , port_(DEFAULT_PORT)
    , listen_fd_(-1)
    , running_(false)
{
}

RtspServer::~RtspServer()
{
    stop();
}

// =============================================================================
// RtspServer::start - bind + listen + 启动 accept 线程
// =============================================================================
/*
 * 【移植时额外修改】原版无参数 start(), 端口来自构造函数;
 * 这里改为 start(port, mount, width, height, fps) 一次性传入推流参数。
 */
int RtspServer::start(uint16_t port, const std::string &mount,
                      int width, int height, int fps)
{
    if (running_.load())
        return 0;

    port_ = port;
    width_ = width;
    height_ = height;
    fps_ = (fps > 0) ? fps : 30;

    // mount 只用于日志显示, 把 "/live" 规整成 "live" 方便拼 URL
    std::string path = mount;
    while (!path.empty() && path[0] == '/')
        path.erase(0, 1);
    if (path.empty())
        path = "live";
    mount_ = path;

    listen_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
    if (listen_fd_ < 0) {
        RTSP_ERROR("RTSP server: socket() 失败: %s", strerror(errno));
        return -1;
    }

    // SO_REUSEADDR：允许立即重用 TIME_WAIT 中的端口（重启服务方便）
    int yes = 1;
    ::setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));

    ::sockaddr_in addr{};
    addr.sin_family      = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port        = htons(port_);

    if (::bind(listen_fd_, (::sockaddr *)&addr, sizeof(addr)) < 0) {
        RTSP_ERROR("RTSP server: bind 端口 %u 失败: %s", port_, strerror(errno));
        ::close(listen_fd_);
        listen_fd_ = -1;
        return -1;
    }

    if (::listen(listen_fd_, 8) < 0) {
        RTSP_ERROR("RTSP server: listen 失败: %s", strerror(errno));
        ::close(listen_fd_);
        listen_fd_ = -1;
        return -1;
    }

    running_.store(true);
    accept_thread_ = std::thread(&RtspServer::acceptLoop, this);

    RTSP_INFO("RTSP server 已启动，监听 0.0.0.0:%u (%dx%d@%d, rtsp://<board-ip>:%u/%s)",
              port_, width_, height_, fps_, port_, mount_.c_str());
    return 0;
}

// =============================================================================
// RtspServer::stop - 优雅退出
// =============================================================================
void RtspServer::stop()
{
    if (!running_.exchange(false))
        return;

    RTSP_INFO("RTSP server 正在停止...");

    // 1. 唤醒 accept 线程
    if (listen_fd_ >= 0) {
        ::shutdown(listen_fd_, SHUT_RDWR);
    }
    if (accept_thread_.joinable())
        accept_thread_.join();
    if (listen_fd_ >= 0) {
        ::close(listen_fd_);
        listen_fd_ = -1;
    }

    // 2. 通知所有 session 退出
    std::vector<std::shared_ptr<RtspSession>> snapshot;
    {
        std::lock_guard<std::mutex> lk(sessions_mutex_);
        snapshot = std::move(sessions_);
    }
    for (auto &sess : snapshot) {
        sess->stop();  // 不阻塞；shutdown control_fd 让 recv 返回
    }
    // snapshot 析构 → 每个 shared_ptr 引用计数 -1。
    // 真正的 session 析构发生在 control 线程释放 self 后；
    // 此时 ~RtspSession 在 control 线程内运行，自动 detach 自己的 thread。
    snapshot.clear();

    RTSP_INFO("RTSP server 已停止");
}

// =============================================================================
// RtspServer::acceptLoop - accept 线程主体
// =============================================================================
void RtspServer::acceptLoop()
{
    RTSP_INFO("RTSP accept 线程已启动");
    while (running_.load()) {
        ::sockaddr_in peer{};
        socklen_t peer_len = sizeof(peer);
        int fd = ::accept(listen_fd_, (::sockaddr *)&peer, &peer_len);
        if (fd < 0) {
            if (errno == EINTR)
                continue;
            // shutdown 触发的 accept 失败走这里
            if (running_.load()) {
                RTSP_WARN("RTSP accept 失败: %s", strerror(errno));
            }
            break;
        }

        // 关掉 Nagle，让 RTSP 响应 (短包) 立即发出
        int yes = 1;
        ::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &yes, sizeof(yes));

        char ip_buf[INET_ADDRSTRLEN] = {0};
        ::inet_ntop(AF_INET, &peer.sin_addr, ip_buf, sizeof(ip_buf));
        std::string client_ip(ip_buf);

        RTSP_INFO("RTSP 新连接来自 %s:%u (fd=%d)",
                  client_ip.c_str(), ntohs(peer.sin_port), fd);

        // 创建 session 并加入列表，然后启动它的 control 线程
        // 【移植时额外修改】原版传 encoder_, 这里传 idr_cb_ 与 fps_
        auto sess = std::make_shared<RtspSession>(fd, client_ip, idr_cb_, fps_);
        {
            std::lock_guard<std::mutex> lk(sessions_mutex_);
            reapFinishedLocked();
            sessions_.push_back(sess);
        }
        sess->start();
    }
    RTSP_INFO("RTSP accept 线程已退出");
}

// =============================================================================
// RtspServer::reapFinishedLocked - 顺手清理已结束的 session
// =============================================================================
void RtspServer::reapFinishedLocked()
{
    sessions_.erase(
        std::remove_if(sessions_.begin(), sessions_.end(),
            [](const std::shared_ptr<RtspSession> &s) { return s->finished(); }),
        sessions_.end());
}

// =============================================================================
// RtspServer::broadcast_frame - 编码器回调，分发给所有 PLAYING 客户端
// =============================================================================
/*
 * 【移植时额外修改】原版名 broadcastPacket(uint8_t*, int, int64_t pts, bool),
 * 这里改名并接受 const 缓冲; pts 单位明确为微秒。
 */
void RtspServer::broadcast_frame(const uint8_t *data, int size, int64_t pts_us, bool keyframe)
{
    if (!data || size <= 0)
        return;
    (void)keyframe;  // 暂未使用（保留参数，方便以后统计关键帧）

    // 1. 锁内只 copy vector<shared_ptr>，立即释放
    std::vector<std::shared_ptr<RtspSession>> snapshot;
    {
        std::lock_guard<std::mutex> lk(sessions_mutex_);
        reapFinishedLocked();
        snapshot = sessions_;  // shared_ptr 复制，廉价
    }

    if (snapshot.empty())
        return;  // 没有客户端，直接丢弃这帧编码输出

    // 2. 锁外发包；每 session 独立 fd，无需用户层锁
    uint32_t ts_90k = (uint32_t)(pts_us * 9 / 100);
    for (auto &sess : snapshot) {
        if (sess->isPlaying()) {
            sess->sendEncodedFrame(data, size, ts_90k);
        }
    }
}

// =============================================================================
// RtspServer::has_client - 是否有 PLAYING 客户端
// =============================================================================
/* 【移植时额外修改】新增: 对应原 gstreamer 版 rtsp->has_client() 的用途 */
bool RtspServer::has_client()
{
    std::lock_guard<std::mutex> lk(sessions_mutex_);
    for (auto &s : sessions_) {
        if (s->isPlaying())
            return true;
    }
    return false;
}

// =============================================================================
// RtspServer::session_count - 当前 PLAYING 客户端数
// =============================================================================
int RtspServer::session_count()
{
    std::lock_guard<std::mutex> lk(sessions_mutex_);
    int n = 0;
    for (auto &s : sessions_) {
        if (s->isPlaying())
            n++;
    }
    return n;
}

}  /* namespace Rtsp */
