#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif

#include "mavlink_link.hpp"

#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace acfly {

namespace {

constexpr double kPi = 3.14159265358979323846;

std::atomic<bool> g_ctrl_c_triggered{false};

BOOL WINAPI console_ctrl_handler(DWORD ctrl_type) {
    if (ctrl_type == CTRL_C_EVENT || ctrl_type == CTRL_BREAK_EVENT) {
        g_ctrl_c_triggered.store(true);
        return TRUE;
    }
    return FALSE;
}

std::string to_lower_ascii(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {
        if (c >= 'A' && c <= 'Z') {
            return static_cast<char>(c - 'A' + 'a');
        }
        return static_cast<char>(c);
    });
    return s;
}

bool starts_with(const std::string& s, const std::string& prefix) {
    return s.size() >= prefix.size() && s.compare(0, prefix.size(), prefix) == 0;
}

void parse_host_port(const std::string& spec, std::string& host, uint16_t& port) {
    const auto pos = spec.rfind(':');
    if (pos == std::string::npos || pos == 0 || pos + 1 >= spec.size()) {
        throw std::invalid_argument("无效的连接地址格式（期望 host:port）: " + spec);
    }
    host = spec.substr(0, pos);
    const int p = std::stoi(spec.substr(pos + 1));
    if (p <= 0 || p > 65535) {
        throw std::invalid_argument("无效的端口号: " + spec);
    }
    port = static_cast<uint16_t>(p);
}

std::runtime_error winsock_error(const char* what) {
    return std::runtime_error(std::string(what) + " (Winsock " + std::to_string(WSAGetLastError()) + ")");
}

bool msg_matches(uint32_t msgid, std::initializer_list<uint32_t> msgids) {
    if (msgids.size() == 0) {
        return true;
    }
    for (uint32_t target : msgids) {
        if (msgid == target) {
            return true;
        }
    }
    return false;
}

}  // namespace

void install_ctrl_c_handler() {
    g_ctrl_c_triggered.store(false);
    SetConsoleCtrlHandler(console_ctrl_handler, TRUE);
}

void check_interrupt() {
    if (g_ctrl_c_triggered.exchange(false)) {
        throw KeyboardInterrupt();
    }
}

void clear_interrupt() {
    g_ctrl_c_triggered.store(false);
}

void interruptible_sleep(double seconds) {
    if (seconds <= 0.0) {
        check_interrupt();
        return;
    }
    const double deadline = now_sec() + seconds;
    while (true) {
        check_interrupt();
        const double remaining = deadline - now_sec();
        if (remaining <= 0.0) {
            break;
        }
        const double slice = std::min(remaining, 0.05);
        std::this_thread::sleep_for(std::chrono::duration<double>(slice));
    }
}

void init_console_utf8() {
    SetConsoleOutputCP(CP_UTF8);
    SetConsoleCP(CP_UTF8);
}

double now_sec() {
    using Clock = std::chrono::steady_clock;
    static const auto kStart = Clock::now();
    return std::chrono::duration<double>(Clock::now() - kStart).count();
}

double degrees(double rad) {
    return rad * (180.0 / kPi);
}

double radians(double deg) {
    return deg * (kPi / 180.0);
}

std::string format_str(const char* fmt, ...) {
    va_list args;
    va_start(args, fmt);
    va_list args_copy;
    va_copy(args_copy, args);
    const int size = std::vsnprintf(nullptr, 0, fmt, args);
    va_end(args);
    if (size < 0) {
        va_end(args_copy);
        return {};
    }
    std::string out(static_cast<size_t>(size), '\0');
    std::vsnprintf(out.data(), out.size() + 1, fmt, args_copy);
    va_end(args_copy);
    return out;
}

struct MavlinkConnection::Impl {
    enum class TransportType {
        TcpClient,
        UdpIn,
        UdpOut,
        Serial
    };

    std::string connect_str;
    int baud = 115200;
    uint8_t source_system = 255;
    uint8_t source_component = 190;
    bool autoreconnect = true;

    TransportType transport = TransportType::TcpClient;
    std::string host;
    uint16_t port = 0;
    std::string serial_port;

    bool wsa_initialized = false;
    SOCKET sock = INVALID_SOCKET;
    sockaddr_storage udp_peer{};
    int udp_peer_len = 0;
    bool has_udp_peer = false;
    HANDLE serial_handle = INVALID_HANDLE_VALUE;

    std::atomic<bool> closed{false};
    std::mutex tx_mutex;

    mavlink_message_t rx_msg{};
    mavlink_message_t frame_msg{};
    mavlink_status_t rx_status{};
    mavlink_status_t frame_status{};
    mavlink_status_t tx_status{};
    std::deque<mavlink_message_t> rx_queue;

    Impl(const std::string& conn, int b, int sysid, int compid, bool auto_reconn)
        : connect_str(conn),
          baud(b),
          source_system(static_cast<uint8_t>(sysid)),
          source_component(static_cast<uint8_t>(compid)),
          autoreconnect(auto_reconn) {
        parse_connect_string();
        if (transport != TransportType::Serial) {
            WSADATA data{};
            if (WSAStartup(MAKEWORD(2, 2), &data) != 0) {
                throw std::runtime_error("WSAStartup 初始化失败");
            }
            wsa_initialized = true;
        }
        open_transport();
    }

    ~Impl() {
        close_transport();
        if (wsa_initialized) {
            WSACleanup();
            wsa_initialized = false;
        }
    }

    void parse_connect_string() {
        const std::string lower = to_lower_ascii(connect_str);
        if (starts_with(lower, "tcp:")) {
            transport = TransportType::TcpClient;
            parse_host_port(connect_str.substr(4), host, port);
        } else if (starts_with(lower, "udpin:")) {
            transport = TransportType::UdpIn;
            parse_host_port(connect_str.substr(6), host, port);
        } else if (starts_with(lower, "udpout:")) {
            transport = TransportType::UdpOut;
            parse_host_port(connect_str.substr(7), host, port);
        } else if (starts_with(lower, "udp:")) {
            transport = TransportType::UdpOut;
            parse_host_port(connect_str.substr(4), host, port);
        } else {
            transport = TransportType::Serial;
            serial_port = connect_str;
            if (!starts_with(serial_port, R"(\\.\)")) {
                serial_port = R"(\\.\)" + serial_port;
            }
        }
    }

    void open_transport() {
        if (transport == TransportType::TcpClient) {
            open_tcp(5000);
        } else if (transport == TransportType::UdpIn) {
            open_udp_in();
        } else if (transport == TransportType::UdpOut) {
            open_udp_out();
        } else {
            open_serial();
        }
    }

    void close_transport() {
        closed.store(true);
        std::lock_guard<std::mutex> lock(tx_mutex);
        if (sock != INVALID_SOCKET) {
            closesocket(sock);
            sock = INVALID_SOCKET;
        }
        if (serial_handle != INVALID_HANDLE_VALUE) {
            CloseHandle(serial_handle);
            serial_handle = INVALID_HANDLE_VALUE;
        }
    }

    void open_tcp(int timeout_ms) {
        addrinfo hints{};
        hints.ai_family = AF_UNSPEC;
        hints.ai_socktype = SOCK_STREAM;
        hints.ai_protocol = IPPROTO_TCP;
        addrinfo* addresses = nullptr;
        const int rc = getaddrinfo(host.c_str(), std::to_string(port).c_str(), &hints, &addresses);
        if (rc != 0) {
            throw std::runtime_error("地址解析失败: " + host + ":" + std::to_string(port));
        }

        int last_error = 0;
        SOCKET connected = INVALID_SOCKET;
        for (addrinfo* p = addresses; p != nullptr; p = p->ai_next) {
            SOCKET s = socket(p->ai_family, p->ai_socktype, p->ai_protocol);
            if (s == INVALID_SOCKET) {
                last_error = WSAGetLastError();
                continue;
            }
            u_long nonblocking = 1;
            if (ioctlsocket(s, FIONBIO, &nonblocking) != 0) {
                last_error = WSAGetLastError();
                closesocket(s);
                continue;
            }
            int result = ::connect(s, p->ai_addr, static_cast<int>(p->ai_addrlen));
            if (result == SOCKET_ERROR) {
                last_error = WSAGetLastError();
            }
            if (result == SOCKET_ERROR && last_error == WSAEWOULDBLOCK) {
                fd_set writes;
                fd_set errors;
                FD_ZERO(&writes);
                FD_ZERO(&errors);
                FD_SET(s, &writes);
                FD_SET(s, &errors);
                timeval tv{timeout_ms / 1000, (timeout_ms % 1000) * 1000};
                result = select(0, nullptr, &writes, &errors, &tv);
                int sock_err = 0;
                int len = sizeof(sock_err);
                if (result > 0 && FD_ISSET(s, &writes) &&
                    getsockopt(s, SOL_SOCKET, SO_ERROR, reinterpret_cast<char*>(&sock_err), &len) == 0 &&
                    sock_err == 0) {
                    result = 0;
                } else {
                    last_error = (sock_err != 0) ? sock_err : (result == 0 ? WSAETIMEDOUT : WSAGetLastError());
                    result = SOCKET_ERROR;
                }
            }
            if (result == 0) {
                nonblocking = 0;
                if (ioctlsocket(s, FIONBIO, &nonblocking) == 0) {
                    connected = s;
                    break;
                }
                last_error = WSAGetLastError();
            }
            closesocket(s);
        }
        freeaddrinfo(addresses);

        if (connected == INVALID_SOCKET) {
            throw std::runtime_error(
                "TCP 连接失败或超时: " + host + ":" + std::to_string(port) +
                " (Winsock " + std::to_string(last_error) + ")");
        }

        const int nodelay = 1;
        setsockopt(connected, IPPROTO_TCP, TCP_NODELAY, reinterpret_cast<const char*>(&nodelay), sizeof(nodelay));
        const DWORD send_timeout = 1000;
        setsockopt(connected, SOL_SOCKET, SO_SNDTIMEO, reinterpret_cast<const char*>(&send_timeout), sizeof(send_timeout));
        sock = connected;
    }

    void open_udp_in() {
        addrinfo hints{};
        hints.ai_family = AF_INET;
        hints.ai_socktype = SOCK_DGRAM;
        hints.ai_protocol = IPPROTO_UDP;
        hints.ai_flags = AI_PASSIVE;
        addrinfo* addresses = nullptr;
        const char* bind_host = (host.empty() || host == "0.0.0.0") ? nullptr : host.c_str();
        const int rc = getaddrinfo(bind_host, std::to_string(port).c_str(), &hints, &addresses);
        if (rc != 0) {
            throw std::runtime_error("UDP 本地地址解析失败: " + host + ":" + std::to_string(port));
        }

        SOCKET s = socket(addresses->ai_family, addresses->ai_socktype, addresses->ai_protocol);
        if (s == INVALID_SOCKET) {
            freeaddrinfo(addresses);
            throw winsock_error("创建 UDP 套接字失败");
        }
        const int reuse = 1;
        setsockopt(s, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&reuse), sizeof(reuse));
        if (::bind(s, addresses->ai_addr, static_cast<int>(addresses->ai_addrlen)) == SOCKET_ERROR) {
            const int err = WSAGetLastError();
            closesocket(s);
            freeaddrinfo(addresses);
            throw std::runtime_error(
                "UDP 绑定端口失败: " + host + ":" + std::to_string(port) +
                " (Winsock " + std::to_string(err) + ")");
        }
        freeaddrinfo(addresses);
        sock = s;
    }

    void open_udp_out() {
        addrinfo hints{};
        hints.ai_family = AF_INET;
        hints.ai_socktype = SOCK_DGRAM;
        hints.ai_protocol = IPPROTO_UDP;
        addrinfo* addresses = nullptr;
        const int rc = getaddrinfo(host.c_str(), std::to_string(port).c_str(), &hints, &addresses);
        if (rc != 0) {
            throw std::runtime_error("UDP 目标地址解析失败: " + host + ":" + std::to_string(port));
        }

        SOCKET s = socket(addresses->ai_family, addresses->ai_socktype, addresses->ai_protocol);
        if (s == INVALID_SOCKET) {
            freeaddrinfo(addresses);
            throw winsock_error("创建 UDP 套接字失败");
        }
        std::memcpy(&udp_peer, addresses->ai_addr, addresses->ai_addrlen);
        udp_peer_len = static_cast<int>(addresses->ai_addrlen);
        has_udp_peer = true;
        freeaddrinfo(addresses);
        sock = s;
    }

    void open_serial() {
        HANDLE h = CreateFileA(
            serial_port.c_str(),
            GENERIC_READ | GENERIC_WRITE,
            0,
            nullptr,
            OPEN_EXISTING,
            FILE_ATTRIBUTE_NORMAL,
            nullptr);
        if (h == INVALID_HANDLE_VALUE) {
            throw std::runtime_error(
                "无法打开串口 " + connect_str + " (Win32 Error " + std::to_string(GetLastError()) + ")");
        }

        DCB dcb{};
        dcb.DCBlength = sizeof(dcb);
        if (!GetCommState(h, &dcb)) {
            CloseHandle(h);
            throw std::runtime_error("读取串口配置 GetCommState 失败");
        }
        dcb.BaudRate = static_cast<DWORD>(baud);
        dcb.ByteSize = 8;
        dcb.Parity = NOPARITY;
        dcb.StopBits = ONESTOPBIT;
        dcb.fBinary = TRUE;
        dcb.fDtrControl = DTR_CONTROL_ENABLE;
        dcb.fRtsControl = RTS_CONTROL_ENABLE;
        dcb.fOutxCtsFlow = FALSE;
        dcb.fOutxDsrFlow = FALSE;
        dcb.fOutX = FALSE;
        dcb.fInX = FALSE;
        if (!SetCommState(h, &dcb)) {
            CloseHandle(h);
            throw std::runtime_error("设置串口参数 SetCommState 失败");
        }

        COMMTIMEOUTS timeouts{};
        timeouts.ReadIntervalTimeout = 10;
        timeouts.ReadTotalTimeoutMultiplier = 0;
        timeouts.ReadTotalTimeoutConstant = 20;
        timeouts.WriteTotalTimeoutMultiplier = 0;
        timeouts.WriteTotalTimeoutConstant = 1000;
        if (!SetCommTimeouts(h, &timeouts)) {
            CloseHandle(h);
            throw std::runtime_error("设置串口超时 SetCommTimeouts 失败");
        }

        PurgeComm(h, PURGE_RXCLEAR | PURGE_TXCLEAR);
        serial_handle = h;
    }

    bool try_reconnect_tcp() {
        if (!autoreconnect || transport != TransportType::TcpClient || closed.load()) {
            return false;
        }
        std::lock_guard<std::mutex> lock(tx_mutex);
        if (closed.load()) {
            return false;
        }
        if (sock != INVALID_SOCKET) {
            closesocket(sock);
            sock = INVALID_SOCKET;
        }
        try {
            open_tcp(1000);
            return true;
        } catch (...) {
            return false;
        }
    }

    void write_bytes(const uint8_t* data, size_t size) {
        if (closed.load()) {
            return;
        }
        if (transport == TransportType::TcpClient) {
            if (sock == INVALID_SOCKET) {
                throw std::runtime_error("TCP 套接字未连接");
            }
            const char* ptr = reinterpret_cast<const char*>(data);
            int remaining = static_cast<int>(size);
            while (remaining > 0) {
                const int sent = ::send(sock, ptr, remaining, 0);
                if (sent <= 0) {
                    throw winsock_error("TCP 发送失败");
                }
                ptr += sent;
                remaining -= sent;
            }
        } else if (transport == TransportType::UdpIn || transport == TransportType::UdpOut) {
            if (sock == INVALID_SOCKET || !has_udp_peer) {
                return;
            }
            const int sent = ::sendto(
                sock,
                reinterpret_cast<const char*>(data),
                static_cast<int>(size),
                0,
                reinterpret_cast<const sockaddr*>(&udp_peer),
                udp_peer_len);
            if (sent == SOCKET_ERROR) {
                throw winsock_error("UDP 发送失败");
            }
        } else {
            if (serial_handle == INVALID_HANDLE_VALUE) {
                throw std::runtime_error("串口未打开");
            }
            DWORD written = 0;
            if (!WriteFile(serial_handle, data, static_cast<DWORD>(size), &written, nullptr)) {
                throw std::runtime_error("串口写入失败 (Win32 Error " + std::to_string(GetLastError()) + ")");
            }
        }
    }

    // 读取一批原始字节并喂给 MAVLink 2.0 解析器，将完整消息放入 rx_queue
    int read_and_parse(int timeout_ms) {
        if (closed.load()) {
            return 0;
        }
        uint8_t buf[4096];
        int n = 0;

        if (transport == TransportType::TcpClient) {
            if (sock == INVALID_SOCKET) {
                if (!try_reconnect_tcp()) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(std::min(timeout_ms, 50)));
                    return 0;
                }
            }
            fd_set reads;
            FD_ZERO(&reads);
            FD_SET(sock, &reads);
            timeval tv{timeout_ms / 1000, (timeout_ms % 1000) * 1000};
            const int ready = select(0, &reads, nullptr, nullptr, &tv);
            if (ready <= 0) {
                return 0;
            }
            n = ::recv(sock, reinterpret_cast<char*>(buf), sizeof(buf), 0);
            if (n <= 0) {
                try_reconnect_tcp();
                return 0;
            }
        } else if (transport == TransportType::UdpIn || transport == TransportType::UdpOut) {
            if (sock == INVALID_SOCKET) {
                return 0;
            }
            fd_set reads;
            FD_ZERO(&reads);
            FD_SET(sock, &reads);
            timeval tv{timeout_ms / 1000, (timeout_ms % 1000) * 1000};
            const int ready = select(0, &reads, nullptr, nullptr, &tv);
            if (ready <= 0) {
                return 0;
            }
            sockaddr_storage from{};
            int from_len = sizeof(from);
            n = ::recvfrom(
                sock,
                reinterpret_cast<char*>(buf),
                sizeof(buf),
                0,
                reinterpret_cast<sockaddr*>(&from),
                &from_len);
            if (n <= 0) {
                return 0;
            }
            if (transport == TransportType::UdpIn) {
                std::lock_guard<std::mutex> lock(tx_mutex);
                udp_peer = from;
                udp_peer_len = from_len;
                has_udp_peer = true;
            }
        } else {
            if (serial_handle == INVALID_HANDLE_VALUE) {
                return 0;
            }
            COMMTIMEOUTS timeouts{};
            timeouts.ReadIntervalTimeout = 5;
            timeouts.ReadTotalTimeoutMultiplier = 0;
            timeouts.ReadTotalTimeoutConstant = static_cast<DWORD>(std::max(1, std::min(timeout_ms, 50)));
            timeouts.WriteTotalTimeoutMultiplier = 0;
            timeouts.WriteTotalTimeoutConstant = 1000;
            SetCommTimeouts(serial_handle, &timeouts);

            DWORD bytes_read = 0;
            if (!ReadFile(serial_handle, buf, sizeof(buf), &bytes_read, nullptr) || bytes_read == 0) {
                return 0;
            }
            n = static_cast<int>(bytes_read);
        }

        int decoded = 0;
        for (int i = 0; i < n; ++i) {
            if (mavlink_frame_char_buffer(
                    &rx_msg,
                    &rx_status,
                    buf[i],
                    &frame_msg,
                    &frame_status) == MAVLINK_FRAMING_OK) {
                rx_queue.push_back(frame_msg);
                ++decoded;
            }
        }
        return decoded;
    }
};

MavlinkConnection::MavlinkConnection(
    const std::string& connect_str,
    int baud,
    int source_system,
    int source_component,
    bool autoreconnect)
    : impl_(std::make_unique<Impl>(connect_str, baud, source_system, source_component, autoreconnect)) {}

MavlinkConnection::~MavlinkConnection() {
    close();
}

void MavlinkConnection::close() {
    if (impl_) {
        impl_->close_transport();
    }
}

std::optional<mavlink_message_t> MavlinkConnection::wait_heartbeat(double timeout) {
    const double deadline = now_sec() + timeout;
    while (now_sec() < deadline) {
        check_interrupt();
        const double remaining = std::max(0.005, deadline - now_sec());
        auto msg = recv_match({MAVLINK_MSG_ID_HEARTBEAT}, true, remaining);
        if (!msg.has_value()) {
            continue;
        }
        // 忽略本机回环或非飞控（MAV_AUTOPILOT_INVALID）广播心跳
        if (msg->sysid == impl_->source_system && msg->compid == impl_->source_component) {
            continue;
        }
        mavlink_heartbeat_t hb{};
        mavlink_msg_heartbeat_decode(&(*msg), &hb);
        if (hb.autopilot == MAV_AUTOPILOT_INVALID) {
            continue;
        }
        this->target_system = msg->sysid;
        this->target_component = msg->compid;
        return msg;
    }
    return std::nullopt;
}

std::optional<mavlink_message_t> MavlinkConnection::recv_match(
    std::initializer_list<uint32_t> msgids,
    bool blocking,
    double timeout) {
    const double deadline = now_sec() + (blocking ? std::max(0.0, timeout) : 0.0);

    while (true) {
        check_interrupt();

        // 1. 优先从已解析缓冲队列中取出匹配消息
        while (!impl_->rx_queue.empty()) {
            mavlink_message_t m = impl_->rx_queue.front();
            impl_->rx_queue.pop_front();
            if (msg_matches(m.msgid, msgids)) {
                return m;
            }
        }

        // 2. 若队列已空，检查是否超时
        const double remaining = deadline - now_sec();
        if (!blocking || remaining <= 0.0) {
            if (!blocking) {
                impl_->read_and_parse(0);
                while (!impl_->rx_queue.empty()) {
                    mavlink_message_t m = impl_->rx_queue.front();
                    impl_->rx_queue.pop_front();
                    if (msg_matches(m.msgid, msgids)) {
                        return m;
                    }
                }
            }
            return std::nullopt;
        }

        // 3. 分片阻塞读取（每片最多 50 ms，确保 Ctrl+C 能快速中断等待）
        const int wait_ms = static_cast<int>(std::ceil(std::min(remaining, 0.05) * 1000.0));
        impl_->read_and_parse(std::max(1, wait_ms));
    }
}

void MavlinkConnection::send_message(const mavlink_message_t& msg) {
    uint8_t data[MAVLINK_MAX_PACKET_LEN];
    const uint16_t len = mavlink_msg_to_send_buffer(data, &msg);
    impl_->write_bytes(data, len);
}

void MavlinkConnection::heartbeat_send(
    uint8_t type,
    uint8_t autopilot,
    uint8_t base_mode,
    uint32_t custom_mode,
    uint8_t system_status) {
    std::lock_guard<std::mutex> lock(impl_->tx_mutex);
    if (impl_->closed.load()) {
        return;
    }
    mavlink_message_t msg{};
    mavlink_msg_heartbeat_pack_status(
        impl_->source_system,
        impl_->source_component,
        &impl_->tx_status,
        &msg,
        type,
        autopilot,
        base_mode,
        custom_mode,
        system_status);
    send_message(msg);
}

void MavlinkConnection::command_long_send(
    uint8_t tgt_sys,
    uint8_t tgt_comp,
    uint16_t command,
    uint8_t confirmation,
    float param1,
    float param2,
    float param3,
    float param4,
    float param5,
    float param6,
    float param7) {
    std::lock_guard<std::mutex> lock(impl_->tx_mutex);
    if (impl_->closed.load()) {
        return;
    }
    mavlink_message_t msg{};
    mavlink_msg_command_long_pack_status(
        impl_->source_system,
        impl_->source_component,
        &impl_->tx_status,
        &msg,
        tgt_sys,
        tgt_comp,
        command,
        confirmation,
        param1,
        param2,
        param3,
        param4,
        param5,
        param6,
        param7);
    send_message(msg);
}

void MavlinkConnection::set_position_target_local_ned_send(
    uint32_t time_boot_ms,
    uint8_t tgt_sys,
    uint8_t tgt_comp,
    uint8_t coordinate_frame,
    uint16_t type_mask,
    float x,
    float y,
    float z,
    float vx,
    float vy,
    float vz,
    float afx,
    float afy,
    float afz,
    float yaw,
    float yaw_rate) {
    std::lock_guard<std::mutex> lock(impl_->tx_mutex);
    if (impl_->closed.load()) {
        return;
    }
    mavlink_message_t msg{};
    mavlink_msg_set_position_target_local_ned_pack_status(
        impl_->source_system,
        impl_->source_component,
        &impl_->tx_status,
        &msg,
        time_boot_ms,
        tgt_sys,
        tgt_comp,
        coordinate_frame,
        type_mask,
        x,
        y,
        z,
        vx,
        vy,
        vz,
        afx,
        afy,
        afz,
        yaw,
        yaw_rate);
    send_message(msg);
}

}  // namespace acfly
