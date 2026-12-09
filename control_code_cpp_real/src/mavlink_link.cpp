#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#include <io.h>
#else
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#ifndef _DEFAULT_SOURCE
#define _DEFAULT_SOURCE
#endif
#include <arpa/inet.h>
#include <cerrno>
#include <csignal>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <signal.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <termios.h>
#include <unistd.h>
#endif

#include "mavlink_link.hpp"

#include <algorithm>
#include <atomic>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <deque>
#include <filesystem>
#include <iostream>
#include <limits>
#include <mutex>
#include <utility>
#include <string>
#include <thread>
#include <vector>

namespace acfly {

namespace {

constexpr double kPi = 3.14159265358979323846;

#ifdef _WIN32
std::atomic<bool> g_ctrl_c_triggered{false};

BOOL WINAPI console_ctrl_handler(DWORD ctrl_type) {
    if (ctrl_type == CTRL_C_EVENT || ctrl_type == CTRL_BREAK_EVENT) {
        g_ctrl_c_triggered.store(true);
        return TRUE;
    }
    return FALSE;
}
#else
volatile sig_atomic_t g_ctrl_c_triggered = 0;

void posix_signal_handler(int /*signum*/) {
    g_ctrl_c_triggered = 1;
}

speed_t baud_to_speed_t(int baud) {
    switch (baud) {
        case 9600:
            return B9600;
        case 19200:
            return B19200;
        case 38400:
            return B38400;
        case 57600:
            return B57600;
        case 115200:
            return B115200;
        case 230400:
            return B230400;
#ifdef B460800
        case 460800:
            return B460800;
#endif
#ifdef B500000
        case 500000:
            return B500000;
#endif
#ifdef B576000
        case 576000:
            return B576000;
#endif
#ifdef B921600
        case 921600:
            return B921600;
#endif
#ifdef B1000000
        case 1000000:
            return B1000000;
#endif
#ifdef B1152000
        case 1152000:
            return B1152000;
#endif
#ifdef B1500000
        case 1500000:
            return B1500000;
#endif
#ifdef B2000000
        case 2000000:
            return B2000000;
#endif
        default:
            throw std::invalid_argument(
                "不支持的 Linux 串口波特率: " + std::to_string(baud) +
                "（常用值：115200 / 460800 / 576000 / 921600）");
    }
}

std::runtime_error errno_error(const std::string& what, int err) {
    return std::runtime_error(what + " (errno=" + std::to_string(err) + ": " + std::strerror(err) + ")");
}
#endif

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

#ifdef _WIN32
std::runtime_error winsock_error(const char* what) {
    return std::runtime_error(std::string(what) + " (Winsock " + std::to_string(WSAGetLastError()) + ")");
}
#endif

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
#ifdef _WIN32
    g_ctrl_c_triggered.store(false);
    SetConsoleCtrlHandler(console_ctrl_handler, TRUE);
#else
    g_ctrl_c_triggered = 0;
    std::signal(SIGPIPE, SIG_IGN);
    struct sigaction sa{};
    sa.sa_handler = posix_signal_handler;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = 0;  // 不设置 SA_RESTART，确保 poll/read 立即响应 Ctrl+C
    sigaction(SIGINT, &sa, nullptr);
    sigaction(SIGTERM, &sa, nullptr);
#endif
}

void check_interrupt() {
#ifdef _WIN32
    if (g_ctrl_c_triggered.exchange(false)) {
        throw KeyboardInterrupt();
    }
#else
    if (g_ctrl_c_triggered != 0) {
        g_ctrl_c_triggered = 0;
        throw KeyboardInterrupt();
    }
#endif
}

void clear_interrupt() {
#ifdef _WIN32
    g_ctrl_c_triggered.store(false);
#else
    g_ctrl_c_triggered = 0;
#endif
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
#ifdef _WIN32
    SetConsoleOutputCP(CP_UTF8);
    SetConsoleCP(CP_UTF8);
    // 尝试开启 Windows 终端 ANSI 转义色支持（老旧终端不支持时静默忽略）
    HANDLE h_out = GetStdHandle(STD_OUTPUT_HANDLE);
    if (h_out != INVALID_HANDLE_VALUE) {
        DWORD mode = 0;
        if (GetConsoleMode(h_out, &mode)) {
            SetConsoleMode(h_out, mode | ENABLE_VIRTUAL_TERMINAL_PROCESSING);
        }
    }
#endif
}

double now_sec() {
    using Clock = std::chrono::steady_clock;
    static const auto kStart = Clock::now();
    return std::chrono::duration<double>(Clock::now() - kStart).count();
}

std::string current_timestamp_compact() {
    const std::time_t now = std::time(nullptr);
    std::tm tm_buf{};
#ifdef _WIN32
    localtime_s(&tm_buf, &now);
#else
    localtime_r(&now, &tm_buf);
#endif
    char buf[32];
    std::strftime(buf, sizeof(buf), "%Y%m%d_%H%M%S", &tm_buf);
    return std::string(buf);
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

namespace {
std::mutex& console_log_mutex() {
    static std::mutex m;
    return m;
}

bool stream_supports_color(bool is_stderr) {
#ifdef _WIN32
    return _isatty(_fileno(is_stderr ? stderr : stdout)) != 0;
#else
    return ::isatty(is_stderr ? STDERR_FILENO : STDOUT_FILENO) != 0;
#endif
}

std::string current_hms_ms() {
    using Clock = std::chrono::system_clock;
    const auto now = Clock::now();
    const auto ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count() % 1000;
    const std::time_t tt = Clock::to_time_t(now);
    std::tm tm_buf{};
#ifdef _WIN32
    localtime_s(&tm_buf, &tt);
#else
    localtime_r(&tt, &tm_buf);
#endif
    return format_str(
        "%02d:%02d:%02d.%03d",
        tm_buf.tm_hour,
        tm_buf.tm_min,
        tm_buf.tm_sec,
        static_cast<int>(ms < 0 ? 0 : ms));
}
}  // namespace

void log_msg(LogLevel level, const std::string& message) {
    const std::string ts = current_hms_ms();
    const bool is_err = (level == LogLevel::Error);
    const bool color = stream_supports_color(is_err);

    const char* tag = "INFO";
    const char* ansi = "";
    switch (level) {
        case LogLevel::Info:
            tag = "INFO";
            ansi = "\033[36m";
            break;
        case LogLevel::Stage:
            tag = "STAGE";
            ansi = "\033[1;36m";
            break;
        case LogLevel::State:
            tag = "STATE";
            ansi = "\033[2m";
            break;
        case LogLevel::Ok:
            tag = "OK";
            ansi = "\033[1;32m";
            break;
        case LogLevel::Warn:
            tag = "WARN";
            ansi = "\033[1;33m";
            break;
        case LogLevel::Error:
            tag = "ERROR";
            ansi = "\033[1;31m";
            break;
    }

    std::lock_guard<std::mutex> lk(console_log_mutex());
    std::ostream& os = is_err ? std::cerr : std::cout;
    if (level == LogLevel::Stage) {
        os << "\n";
    }
    if (color) {
        if (level == LogLevel::State) {
            os << "\033[2m[" << ts << "] [" << tag << "] " << message << "\033[0m" << std::endl;
        } else {
            os << "\033[2m[" << ts << "]\033[0m " << ansi << "[" << tag << "]\033[0m " << message << std::endl;
        }
    } else {
        os << "[" << ts << "] [" << tag << "] " << message << std::endl;
    }
}

struct MavlinkConnection::Impl {
    enum class TransportType {
        TcpClient,
        UdpIn,
        UdpOut,
        Serial
    };

    std::string connect_str;
    int baud = kDefaultRealBaud;
    uint8_t source_system = 255;
    uint8_t source_component = 190;
    bool autoreconnect = true;

    TransportType transport = TransportType::Serial;
    std::string host;
    uint16_t port = 0;
    std::string serial_port;

#ifdef _WIN32
    bool wsa_initialized = false;
    SOCKET sock = INVALID_SOCKET;
    sockaddr_storage udp_peer{};
    int udp_peer_len = 0;
    bool has_udp_peer = false;
    HANDLE serial_handle = INVALID_HANDLE_VALUE;
#else
    int sock = -1;
    sockaddr_storage udp_peer{};
    socklen_t udp_peer_len = 0;
    bool has_udp_peer = false;
    int serial_fd = -1;
#endif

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
#ifdef _WIN32
        if (transport != TransportType::Serial) {
            WSADATA data{};
            if (WSAStartup(MAKEWORD(2, 2), &data) != 0) {
                throw std::runtime_error("WSAStartup 初始化失败");
            }
            wsa_initialized = true;
        }
#endif
        open_transport();
    }

    ~Impl() {
        close_transport();
#ifdef _WIN32
        if (wsa_initialized) {
            WSACleanup();
            wsa_initialized = false;
        }
#endif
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
#ifdef _WIN32
            if (!starts_with(serial_port, R"(\\.\)")) {
                serial_port = R"(\\.\)" + serial_port;
            }
#endif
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
#ifdef _WIN32
        if (sock != INVALID_SOCKET) {
            closesocket(sock);
            sock = INVALID_SOCKET;
        }
        if (serial_handle != INVALID_HANDLE_VALUE) {
            CloseHandle(serial_handle);
            serial_handle = INVALID_HANDLE_VALUE;
        }
#else
        if (sock >= 0) {
            ::close(sock);
            sock = -1;
        }
        if (serial_fd >= 0) {
            ::close(serial_fd);
            serial_fd = -1;
        }
#endif
    }

#ifdef _WIN32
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
        timeouts.ReadIntervalTimeout = MAXDWORD;
        timeouts.ReadTotalTimeoutMultiplier = 0;
        timeouts.ReadTotalTimeoutConstant = 10;
        timeouts.WriteTotalTimeoutMultiplier = 0;
        timeouts.WriteTotalTimeoutConstant = 500;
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
            DWORD bytes_read = 0;
            if (!ReadFile(serial_handle, buf, sizeof(buf), &bytes_read, nullptr) || bytes_read == 0) {
                if (timeout_ms > 0) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(std::min(timeout_ms, 10)));
                }
                return 0;
            }
            n = static_cast<int>(bytes_read);
        }

        return feed_parser(buf, n);
    }

#else  // ===================== Linux / POSIX 实现（RK3566 实机主力路径） =====================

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
        int connected = -1;
        for (addrinfo* p = addresses; p != nullptr; p = p->ai_next) {
            int s = ::socket(p->ai_family, p->ai_socktype, p->ai_protocol);
            if (s < 0) {
                last_error = errno;
                continue;
            }
            const int flags = ::fcntl(s, F_GETFL, 0);
            if (flags < 0 || ::fcntl(s, F_SETFL, flags | O_NONBLOCK) < 0) {
                last_error = errno;
                ::close(s);
                continue;
            }

            int result = ::connect(s, p->ai_addr, p->ai_addrlen);
            if (result < 0) {
                last_error = errno;
            }
            if (result < 0 && last_error == EINPROGRESS) {
                pollfd pfd{};
                pfd.fd = s;
                pfd.events = POLLOUT;
                const int prc = ::poll(&pfd, 1, timeout_ms);
                int sock_err = 0;
                socklen_t len = sizeof(sock_err);
                if (prc > 0 && (pfd.revents & POLLOUT) &&
                    ::getsockopt(s, SOL_SOCKET, SO_ERROR, &sock_err, &len) == 0 &&
                    sock_err == 0) {
                    result = 0;
                } else {
                    last_error = (sock_err != 0) ? sock_err : (prc == 0 ? ETIMEDOUT : errno);
                    result = -1;
                }
            }
            if (result == 0) {
                connected = s;
                break;
            }
            ::close(s);
        }
        freeaddrinfo(addresses);

        if (connected < 0) {
            throw errno_error("TCP 连接失败或超时: " + host + ":" + std::to_string(port), last_error);
        }

        const int nodelay = 1;
        ::setsockopt(connected, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));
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

        int s = ::socket(addresses->ai_family, addresses->ai_socktype, addresses->ai_protocol);
        if (s < 0) {
            const int err = errno;
            freeaddrinfo(addresses);
            throw errno_error("创建 UDP 套接字失败", err);
        }
        const int reuse = 1;
        ::setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
        if (::bind(s, addresses->ai_addr, addresses->ai_addrlen) < 0) {
            const int err = errno;
            ::close(s);
            freeaddrinfo(addresses);
            throw errno_error("UDP 绑定端口失败: " + host + ":" + std::to_string(port), err);
        }
        const int flags = ::fcntl(s, F_GETFL, 0);
        if (flags >= 0) {
            ::fcntl(s, F_SETFL, flags | O_NONBLOCK);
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

        int s = ::socket(addresses->ai_family, addresses->ai_socktype, addresses->ai_protocol);
        if (s < 0) {
            const int err = errno;
            freeaddrinfo(addresses);
            throw errno_error("创建 UDP 套接字失败", err);
        }
        const int flags = ::fcntl(s, F_GETFL, 0);
        if (flags >= 0) {
            ::fcntl(s, F_SETFL, flags | O_NONBLOCK);
        }
        std::memcpy(&udp_peer, addresses->ai_addr, addresses->ai_addrlen);
        udp_peer_len = addresses->ai_addrlen;
        has_udp_peer = true;
        freeaddrinfo(addresses);
        sock = s;
    }

    void open_serial() {
        const speed_t spd = baud_to_speed_t(baud);

        // O_NOCTTY: 避免串口成为控制终端；O_NONBLOCK: 配合 poll() 实现安全的收发并发
        int fd = ::open(serial_port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (fd < 0) {
            const int err = errno;
            throw errno_error(
                "无法打开 Linux 串口 " + serial_port +
                "（请检查设备是否存在、用户是否在 dialout 组或串口是否被占用）",
                err);
        }

        // 申请独占访问，防止第二个程序或后台进程同时读写飞控串口
        ::ioctl(fd, TIOCEXCL);

        struct termios tty{};
        if (::tcgetattr(fd, &tty) != 0) {
            const int err = errno;
            ::close(fd);
            throw errno_error("读取串口 termios 属性失败: " + serial_port, err);
        }

        // 设为原始二进制模式（关闭回显、行缓冲、软件流控、回车换行转换）
        ::cfmakeraw(&tty);
        tty.c_cflag |= (CLOCAL | CREAD);
        tty.c_cflag &= ~CSIZE;
        tty.c_cflag |= CS8;
        tty.c_cflag &= ~(PARENB | PARODD);
        tty.c_cflag &= ~CSTOPB;
#ifdef CRTSCTS
        tty.c_cflag &= ~CRTSCTS;
#endif
        tty.c_iflag &= ~(IXON | IXOFF | IXANY);
        tty.c_cc[VMIN] = 0;
        tty.c_cc[VTIME] = 0;

        if (::cfsetispeed(&tty, spd) != 0 || ::cfsetospeed(&tty, spd) != 0) {
            const int err = errno;
            ::close(fd);
            throw errno_error("设置串口波特率失败 (" + std::to_string(baud) + ")", err);
        }

        if (::tcsetattr(fd, TCSANOW, &tty) != 0) {
            const int err = errno;
            ::close(fd);
            throw errno_error("写入串口 termios 配置失败: " + serial_port, err);
        }

        // 清空串口残留缓存，避免解析到启动前的半截历史帧
        ::tcflush(fd, TCIOFLUSH);
        serial_fd = fd;
    }

    bool try_reconnect_tcp() {
        if (!autoreconnect || transport != TransportType::TcpClient || closed.load()) {
            return false;
        }
        std::lock_guard<std::mutex> lock(tx_mutex);
        if (closed.load()) {
            return false;
        }
        if (sock >= 0) {
            ::close(sock);
            sock = -1;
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
            if (sock < 0) {
                throw std::runtime_error("TCP 套接字未连接");
            }
            const uint8_t* ptr = data;
            size_t remaining = size;
            while (remaining > 0) {
                const ssize_t sent = ::send(sock, ptr, remaining, MSG_NOSIGNAL);
                if (sent > 0) {
                    ptr += sent;
                    remaining -= static_cast<size_t>(sent);
                } else if (sent < 0 && (errno == EINTR)) {
                    continue;
                } else if (sent < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
                    pollfd pfd{sock, POLLOUT, 0};
                    const int prc = ::poll(&pfd, 1, 200);
                    if (prc <= 0) {
                        throw std::runtime_error("TCP 发送超时");
                    }
                } else {
                    throw errno_error("TCP 发送失败", errno);
                }
            }
        } else if (transport == TransportType::UdpIn || transport == TransportType::UdpOut) {
            if (sock < 0 || !has_udp_peer) {
                return;
            }
            const ssize_t sent = ::sendto(
                sock,
                data,
                size,
                MSG_NOSIGNAL,
                reinterpret_cast<const sockaddr*>(&udp_peer),
                udp_peer_len);
            if (sent < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
                throw errno_error("UDP 发送失败", errno);
            }
        } else {
            if (serial_fd < 0) {
                throw std::runtime_error("串口未打开");
            }
            const uint8_t* ptr = data;
            size_t remaining = size;
            while (remaining > 0) {
                const ssize_t written = ::write(serial_fd, ptr, remaining);
                if (written > 0) {
                    ptr += written;
                    remaining -= static_cast<size_t>(written);
                } else if (written < 0 && errno == EINTR) {
                    continue;
                } else if (written < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
                    pollfd pfd{serial_fd, POLLOUT, 0};
                    const int prc = ::poll(&pfd, 1, 200);
                    if (prc <= 0) {
                        throw std::runtime_error("串口发送超时: " + serial_port);
                    }
                } else {
                    throw errno_error("串口写入失败: " + serial_port, errno);
                }
            }
        }
    }

    int read_and_parse(int timeout_ms) {
        if (closed.load()) {
            return 0;
        }
        uint8_t buf[4096];
        ssize_t n = 0;

        if (transport == TransportType::TcpClient) {
            if (sock < 0) {
                if (!try_reconnect_tcp()) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(std::min(timeout_ms, 50)));
                    return 0;
                }
            }
            pollfd pfd{sock, POLLIN, 0};
            const int ready = ::poll(&pfd, 1, timeout_ms);
            if (ready <= 0) {
                return 0;
            }
            n = ::recv(sock, buf, sizeof(buf), 0);
            if (n <= 0) {
                if (n < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)) {
                    return 0;
                }
                try_reconnect_tcp();
                return 0;
            }
        } else if (transport == TransportType::UdpIn || transport == TransportType::UdpOut) {
            if (sock < 0) {
                return 0;
            }
            pollfd pfd{sock, POLLIN, 0};
            const int ready = ::poll(&pfd, 1, timeout_ms);
            if (ready <= 0) {
                return 0;
            }
            sockaddr_storage from{};
            socklen_t from_len = sizeof(from);
            n = ::recvfrom(
                sock,
                buf,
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
            if (serial_fd < 0) {
                return 0;
            }
            pollfd pfd{serial_fd, POLLIN, 0};
            const int ready = ::poll(&pfd, 1, timeout_ms);
            if (ready <= 0) {
                return 0;
            }
            n = ::read(serial_fd, buf, sizeof(buf));
            if (n <= 0) {
                return 0;
            }
        }

        return feed_parser(buf, static_cast<int>(n));
    }
#endif

    int feed_parser(const uint8_t* buf, int n) {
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

        // 3. 分片阻塞读取（每片最多 50 ms，确保 Ctrl+C / SIGTERM 能快速中断等待）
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

// ==================== AcflyMavlinkController 飞控遥测、指令与日志实现 ====================

AcflyMavlinkController::AcflyMavlinkController(
    const std::string& connect_str_in,
    int baud_in,
    RealFlightConfig cfg,
    int sysid,
    int compid)
    : connect_str(connect_str_in),
      baud(baud_in),
      config(std::move(cfg)),
      source_system(sysid),
      source_component(compid) {}

AcflyMavlinkController::~AcflyMavlinkController() {
    close();
}

bool AcflyMavlinkController::is_offboard_mode() const {
    if (config.offboard_custom_mode_exact != 0) {
        return custom_mode == config.offboard_custom_mode_exact;
    }
    return extract_main_mode(custom_mode) == config.offboard_main_mode;
}

bool AcflyMavlinkController::is_auto_land_mode() const {
    // 同时兼容标准 PX4/ACFly custom_mode 编码与 ACFly 私有扩展消息 SYS_STATUS_ACFLY.mode_code
    if (extract_main_mode(custom_mode) == ACFLY_MAIN_MODE_AUTO &&
        extract_sub_mode(custom_mode) == ACFLY_SUB_MODE_AUTO_LAND) {
        return true;
    }
    if (has_acfly_sys_status &&
        (acfly_mode_code == MODE_CODE_AUTO_LAND || acfly_mode_code == MODE_CODE_FORCE_LAND)) {
        return true;
    }
    return false;
}

bool AcflyMavlinkController::is_pilot_takeover_mode(double since_sec) const {
    const int mm = extract_main_mode(custom_mode);
    if (mm == ACFLY_MAIN_MODE_MANUAL || mm == ACFLY_MAIN_MODE_ALTCTL || mm == ACFLY_MAIN_MODE_POSCTL) {
        return true;
    }
    // 仅采信 since_sec 之后更新的 ACFly 扩展状态，防止历史 RC_TAKEOVER 残留导致误判
    if (has_acfly_sys_status &&
        last_acfly_sys_status_sec >= since_sec &&
        acfly_mode_code == MODE_CODE_MANUAL_FLIGHT &&
        acfly_mode_code_reason == MODE_CODE_REASON_RC_TAKEOVER) {
        return true;
    }
    return false;
}

std::optional<double> AcflyMavlinkController::relative_alt_m() const {
    if (!has_local_pos) {
        return std::nullopt;
    }
    return home_locked ? (home_z - pos_z) : (-pos_z);
}

double AcflyMavlinkController::horizontal_dist_from_home() const {
    if (!home_locked || !has_local_pos) {
        return 0.0;
    }
    return std::hypot(pos_x - home_x, pos_y - home_y);
}

void AcflyMavlinkController::start_csv_log(const std::string& mission_tag) {
    if (!config.enable_log) {
        return;
    }
    try {
        std::filesystem::create_directories(config.log_dir);
        const std::string filename =
            config.log_dir + "/" + mission_tag + "_" + acfly::current_timestamp_compact() + ".csv";
        _log_file.open(filename, std::ios::out | std::ios::trunc);
        if (_log_file.is_open()) {
            _log_path = filename;
            _log_start_sec = acfly::now_sec();
            _log_last_flush_sec = _log_start_sec;
            _log_file << "t_sec,phase,armed,custom_mode_hex,x,y,z,rel_alt,vx,vy,vz,yaw_deg,"
                         "tgt_x,tgt_y,tgt_z,tgt_yaw_deg,bat_v,statustext\n";
            _log_file.flush();
            acfly::log_info("日志文件: " + _log_path);
        }
    } catch (const std::exception& exc) {
        acfly::log_warn(std::string("无法创建日志文件 (不影响飞行): ") + exc.what());
    }
}

void AcflyMavlinkController::log_row(
    const std::string& phase,
    std::optional<double> tgt_x,
    std::optional<double> tgt_y,
    std::optional<double> tgt_z,
    std::optional<double> tgt_yaw_rad) {
    if (!_log_file.is_open()) {
        return;
    }
    const double now = acfly::now_sec();
    const double rel_alt = relative_alt_m().value_or(std::numeric_limits<double>::quiet_NaN());
    const double yaw_deg = yaw_rad.has_value() ? acfly::degrees(*yaw_rad) : std::numeric_limits<double>::quiet_NaN();
    const double bat_v = battery_voltage_v.value_or(std::numeric_limits<double>::quiet_NaN());

    auto fmt_opt = [](std::optional<double> v) -> std::string {
        return v.has_value() ? acfly::format_str("%.4f", *v) : "";
    };

    std::string safe_text = _pending_log_statustext;
    _pending_log_statustext.clear();
    std::replace(safe_text.begin(), safe_text.end(), ',', ';');
    std::replace(safe_text.begin(), safe_text.end(), '\n', ' ');
    std::replace(safe_text.begin(), safe_text.end(), '\r', ' ');

    const std::string tgt_yaw_str =
        tgt_yaw_rad.has_value() ? acfly::format_str("%.2f", acfly::degrees(*tgt_yaw_rad)) : "";

    _log_file << acfly::format_str(
                     "%.3f,%s,%d,0x%X,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.2f,%s,%s,%s,%s,%.2f,%s\n",
                     now - _log_start_sec,
                     phase.c_str(),
                     armed ? 1 : 0,
                     custom_mode,
                     pos_x,
                     pos_y,
                     pos_z,
                     rel_alt,
                     vx_mps,
                     vy_mps,
                     vz_mps,
                     yaw_deg,
                     fmt_opt(tgt_x).c_str(),
                     fmt_opt(tgt_y).c_str(),
                     fmt_opt(tgt_z).c_str(),
                     tgt_yaw_str.c_str(),
                     bat_v,
                     safe_text.c_str());

    if (now - _log_last_flush_sec >= 1.0) {
        _log_file.flush();
        _log_last_flush_sec = now;
    }
}

void AcflyMavlinkController::connect(double timeout) {
    using acfly::MavlinkConnection;
    using acfly::TimeoutError;
    using acfly::format_str;

    acfly::log_info(format_str("连接飞控 %s @ %d，等待心跳 (超时 %.0fs)...", connect_str.c_str(), baud, timeout));

    master = std::make_unique<MavlinkConnection>(
        connect_str,
        baud,
        source_system,
        source_component,
        true);

    {
        std::lock_guard<std::mutex> lk(_stop_mutex);
        _stop_event.store(false);
    }
    _hb_thread = std::thread(&AcflyMavlinkController::_heartbeat_loop, this);

    auto msg = master->wait_heartbeat(timeout);
    if (!msg.has_value()) {
        throw TimeoutError(
            format_str("在 %.0f 秒内未收到飞控心跳包！\n", timeout) +
            "请检查：\n"
            "  1) RK3566 UART0 与 ACFly 飞控串口 TX/RX 是否交叉连接且 GND 共地；\n"
            "  2) ACFly 地面站中该串口是否已配置为 MAVLink 2.0 且波特率与 " + std::to_string(baud) + " 一致；\n"
            "  3) " + connect_str + " 权限是否正常且未被其它进程占用。");
    }

    target_system = master->target_system ? master->target_system : 1;
    target_component = master->target_component ? master->target_component : 1;
    _update_from_heartbeat(*msg);

    // 先读取 0.8s 遥测，如未收到位置/姿态流则尝试请求 20Hz 消息流
    poll_telemetry(0.8);
    ensure_telemetry_streams();

    acfly::log_ok(
        format_str(
            "飞控已连接 (SYS=%d, 模式=0x%X, %s)",
            target_system,
            custom_mode,
            armed ? "已解锁" : "未解锁"));
}

void AcflyMavlinkController::close() {
    {
        std::lock_guard<std::mutex> lk(_stop_mutex);
        _stop_event.store(true);
    }
    _stop_cv.notify_all();

    if (_hb_thread.joinable()) {
        _hb_thread.join();
    }

    if (master != nullptr) {
        try {
            master->close();
        } catch (...) {
        }
        master.reset();
    }

    if (_log_file.is_open()) {
        _log_file.flush();
        _log_file.close();
    }
}

void AcflyMavlinkController::ensure_telemetry_streams() {
    if (master == nullptr) {
        return;
    }
    if (local_pos_count == 0) {
        acfly::log_info("未收到位置流 LOCAL_POSITION_NED，请求 20Hz 下发");
        send_command_long(
            MAV_CMD_SET_MESSAGE_INTERVAL,
            static_cast<double>(MAVLINK_MSG_ID_LOCAL_POSITION_NED),
            50000.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            false,
            0.5,
            "SET_MSG_INTERVAL(LOCAL_POSITION_NED)");
    }
    if (attitude_count == 0) {
        acfly::log_info("未收到姿态流 ATTITUDE，请求 20Hz 下发");
        send_command_long(
            MAV_CMD_SET_MESSAGE_INTERVAL,
            static_cast<double>(MAVLINK_MSG_ID_ATTITUDE),
            50000.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            false,
            0.5,
            "SET_MSG_INTERVAL(ATTITUDE)");
    }
}

void AcflyMavlinkController::poll_telemetry(double duration) {
    using acfly::check_interrupt;
    using acfly::now_sec;

    if (master == nullptr) {
        return;
    }
    const double deadline = now_sec() + duration;
    while (now_sec() < deadline) {
        check_interrupt();
        auto msg = master->recv_match(
            {
                MAVLINK_MSG_ID_HEARTBEAT,
                MAVLINK_MSG_ID_SYS_STATUS,
                MAVLINK_MSG_ID_ATTITUDE,
                MAVLINK_MSG_ID_LOCAL_POSITION_NED,
                MAVLINK_MSG_ID_SYS_STATUS_ACFLY,
                MAVLINK_MSG_ID_STATUSTEXT,
            },
            true,
            std::max(0.005, deadline - now_sec()));
        if (!msg.has_value()) {
            break;
        }
        _handle_telemetry_message(*msg);
    }
}

std::optional<int> AcflyMavlinkController::send_command_long(
    int command,
    double p1,
    double p2,
    double p3,
    double p4,
    double p5,
    double p6,
    double p7,
    bool wait_ack,
    double ack_timeout,
    const std::string& label) {
    using acfly::check_interrupt;
    using acfly::format_str;
    using acfly::now_sec;

    assert(master != nullptr);
    const std::string tag = label.empty() ? format_str("CMD(%d)", command) : label;

    master->command_long_send(
        static_cast<uint8_t>(target_system),
        static_cast<uint8_t>(target_component),
        static_cast<uint16_t>(command),
        0,
        static_cast<float>(p1),
        static_cast<float>(p2),
        static_cast<float>(p3),
        static_cast<float>(p4),
        static_cast<float>(p5),
        static_cast<float>(p6),
        static_cast<float>(p7));

    if (!wait_ack) {
        return std::nullopt;
    }

    const double deadline = now_sec() + ack_timeout;
    while (now_sec() < deadline) {
        check_interrupt();
        auto msg = master->recv_match(
            {
                MAVLINK_MSG_ID_COMMAND_ACK,
                MAVLINK_MSG_ID_HEARTBEAT,
                MAVLINK_MSG_ID_SYS_STATUS,
                MAVLINK_MSG_ID_ATTITUDE,
                MAVLINK_MSG_ID_LOCAL_POSITION_NED,
                MAVLINK_MSG_ID_SYS_STATUS_ACFLY,
                MAVLINK_MSG_ID_STATUSTEXT,
            },
            true,
            std::max(0.02, deadline - now_sec()));
        if (!msg.has_value()) {
            continue;
        }
        if (msg->msgid == MAVLINK_MSG_ID_COMMAND_ACK) {
            mavlink_command_ack_t ack{};
            mavlink_msg_command_ack_decode(&(*msg), &ack);
            if (static_cast<int>(ack.command) == command) {
                const int result_code = static_cast<int>(ack.result);
                auto it = MAV_RESULT_TEXT.find(result_code);
                const std::string res_str =
                    (it != MAV_RESULT_TEXT.end()) ? it->second : format_str("CODE=%d", result_code);
                acfly::log_info(format_str("指令回执 %s -> %s", tag.c_str(), res_str.c_str()));
                return result_code;
            }
        } else {
            _handle_telemetry_message(*msg);
        }
    }

    acfly::log_warn(format_str("指令 %s 等待回执超时 (%.1fs)", tag.c_str(), ack_timeout));
    return std::nullopt;
}

void AcflyMavlinkController::send_local_position_ned(double x, double y, double z) {
    assert(master != nullptr);
    master->set_position_target_local_ned_send(
        _time_boot_ms(),
        static_cast<uint8_t>(target_system),
        static_cast<uint8_t>(target_component),
        MAV_FRAME_LOCAL_NED,
        TYPE_MASK_POS_ONLY,
        static_cast<float>(x),
        static_cast<float>(y),
        static_cast<float>(z),
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        0.0f);
}

void AcflyMavlinkController::send_local_position_ned_yawrate(
    double x,
    double y,
    double z,
    double yaw_rate_radps) {
    assert(master != nullptr);
    master->set_position_target_local_ned_send(
        _time_boot_ms(),
        static_cast<uint8_t>(target_system),
        static_cast<uint8_t>(target_component),
        MAV_FRAME_LOCAL_NED,
        TYPE_MASK_POS_YAWRATE,
        static_cast<float>(x),
        static_cast<float>(y),
        static_cast<float>(z),
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        static_cast<float>(yaw_rate_radps));
}

void AcflyMavlinkController::send_local_velxy_posz_ned(double vx, double vy, double z_ned, double vz_ned) {
    assert(master != nullptr);
    master->set_position_target_local_ned_send(
        _time_boot_ms(),
        static_cast<uint8_t>(target_system),
        static_cast<uint8_t>(target_component),
        MAV_FRAME_LOCAL_NED,
        TYPE_MASK_VELXY_POSZ,
        0.0f,
        0.0f,
        static_cast<float>(z_ned),
        static_cast<float>(vx),
        static_cast<float>(vy),
        static_cast<float>(vz_ned),
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        0.0f);
}

void AcflyMavlinkController::send_local_velocity_ned_lock_yaw(double vx, double vy, double vz) {
    assert(master != nullptr);
    master->set_position_target_local_ned_send(
        _time_boot_ms(),
        static_cast<uint8_t>(target_system),
        static_cast<uint8_t>(target_component),
        MAV_FRAME_LOCAL_NED,
        TYPE_MASK_VEL_ONLY,
        0.0f,
        0.0f,
        0.0f,
        static_cast<float>(vx),
        static_cast<float>(vy),
        static_cast<float>(vz),
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        0.0f);
}

std::optional<int> AcflyMavlinkController::set_custom_mode(
    int main_mode,
    int sub_mode,
    bool wait_ack,
    double ack_timeout,
    const std::string& label) {
    return send_command_long(
        MAV_CMD_DO_SET_MODE,
        static_cast<double>(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED),
        static_cast<double>(main_mode),
        static_cast<double>(sub_mode),
        0.0,
        0.0,
        0.0,
        0.0,
        wait_ack,
        ack_timeout,
        label.empty() ? acfly::format_str("DO_SET_MODE(m=%d,s=%d)", main_mode, sub_mode) : label);
}

std::optional<int> AcflyMavlinkController::set_auto_land_mode(bool wait_ack) {
    return set_custom_mode(
        ACFLY_MAIN_MODE_AUTO,
        ACFLY_SUB_MODE_AUTO_LAND,
        wait_ack,
        3.0,
        "SET_MODE(AUTO.LAND)");
}

std::optional<int> AcflyMavlinkController::send_arm_command(bool arm, bool force, bool wait_ack) {
    return send_command_long(
        MAV_CMD_COMPONENT_ARM_DISARM,
        arm ? 1.0 : 0.0,
        force ? 21196.0 : 0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        wait_ack,
        3.0,
        arm ? "ARM" : "DISARM");
}

std::optional<int> AcflyMavlinkController::send_nav_takeoff_command(double altitude_m, bool wait_ack) {
    return send_command_long(
        MAV_CMD_NAV_TAKEOFF,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        altitude_m,
        wait_ack,
        3.0,
        acfly::format_str("NAV_TAKEOFF(%.2fm)", altitude_m));
}

std::optional<int> AcflyMavlinkController::send_nav_land_command(bool wait_ack) {
    return send_command_long(
        MAV_CMD_NAV_LAND,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        wait_ack,
        3.0,
        "NAV_LAND");
}

uint32_t AcflyMavlinkController::_time_boot_ms() const {
    const double dt = std::max(0.0, acfly::now_sec() - _boot_ref_sec);
    return static_cast<uint32_t>(dt * 1000.0);
}

void AcflyMavlinkController::_heartbeat_loop() {
    // 后台线程以 1Hz 持续向飞控发送机载计算机心跳，防止触发飞控伴随电脑通信超时保护
    while (!_stop_event.load()) {
        if (master != nullptr) {
            try {
                master->heartbeat_send(
                    MAV_TYPE_ONBOARD_CONTROLLER,
                    MAV_AUTOPILOT_INVALID,
                    0,
                    0,
                    MAV_STATE_ACTIVE);
            } catch (...) {
                // 单次链路波动时忽略异常，等待下一周期重试
            }
        }
        std::unique_lock<std::mutex> lk(_stop_mutex);
        _stop_cv.wait_for(lk, std::chrono::milliseconds(1000), [this]() {
            return _stop_event.load();
        });
    }
}

void AcflyMavlinkController::_update_from_heartbeat(const mavlink_message_t& msg) {
    mavlink_heartbeat_t hb{};
    mavlink_msg_heartbeat_decode(&msg, &hb);
    std::lock_guard<std::mutex> lk(_lock);
    base_mode = static_cast<int>(hb.base_mode);
    custom_mode = hb.custom_mode;
    armed = (hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
    last_heartbeat_sec = acfly::now_sec();
    ++heartbeat_count;
}

void AcflyMavlinkController::_handle_telemetry_message(const mavlink_message_t& msg) {
    if (msg.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
        if (static_cast<int>(msg.sysid) == target_system) {
            _update_from_heartbeat(msg);
        }
    } else if (msg.msgid == MAVLINK_MSG_ID_LOCAL_POSITION_NED) {
        mavlink_local_position_ned_t p{};
        mavlink_msg_local_position_ned_decode(&msg, &p);
        // 丢弃含 NaN/Inf 的非法定位帧，避免污染控制闭环与跳变检测
        if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
            std::isfinite(p.vx) && std::isfinite(p.vy) && std::isfinite(p.vz)) {
            std::lock_guard<std::mutex> lk(_lock);
            pos_x = static_cast<double>(p.x);
            pos_y = static_cast<double>(p.y);
            pos_z = static_cast<double>(p.z);
            vx_mps = static_cast<double>(p.vx);
            vy_mps = static_cast<double>(p.vy);
            vz_mps = -static_cast<double>(p.vz);  // NED 下 p.vz 向下为正，取反统一为向上为正
            has_local_pos = true;
            last_local_pos_sec = acfly::now_sec();
            ++local_pos_count;
        }
    } else if (msg.msgid == MAVLINK_MSG_ID_ATTITUDE) {
        mavlink_attitude_t att{};
        mavlink_msg_attitude_decode(&msg, &att);
        if (std::isfinite(att.roll) && std::isfinite(att.pitch) && std::isfinite(att.yaw)) {
            std::lock_guard<std::mutex> lk(_lock);
            roll_rad = static_cast<double>(att.roll);
            pitch_rad = static_cast<double>(att.pitch);
            yaw_rad = static_cast<double>(att.yaw);
            has_attitude = true;
            last_attitude_sec = acfly::now_sec();
            ++attitude_count;
        }
    } else if (msg.msgid == MAVLINK_MSG_ID_SYS_STATUS) {
        mavlink_sys_status_t st{};
        mavlink_msg_sys_status_decode(&msg, &st);
        std::lock_guard<std::mutex> lk(_lock);
        if (st.voltage_battery != UINT16_MAX && st.voltage_battery > 0) {
            battery_voltage_v = static_cast<double>(st.voltage_battery) / 1000.0;
        }
        if (st.battery_remaining >= 0) {
            battery_remaining_pct = static_cast<int>(st.battery_remaining);
        }
    } else if (msg.msgid == MAVLINK_MSG_ID_SYS_STATUS_ACFLY) {
        mavlink_sys_status_acfly_t ast{};
        mavlink_msg_sys_status_acfly_decode(&msg, &ast);
        std::lock_guard<std::mutex> lk(_lock);
        has_acfly_sys_status = true;
        acfly_mode_code = ast.mode_code;
        acfly_mode_code_reason = ast.mode_code_reason;
        acfly_pos_aflags = ast.pos_aflags;
        acfly_pos_cflags = ast.pos_cflags;
        last_acfly_sys_status_sec = acfly::now_sec();
        if (!battery_voltage_v.has_value() && ast.adc_voltage[0] > 0) {
            battery_voltage_v = static_cast<double>(ast.adc_voltage[0]) / 10.0;
        }
    } else if (msg.msgid == MAVLINK_MSG_ID_STATUSTEXT) {
        const std::string text = acfly::decode_statustext(msg);
        if (!text.empty()) {
            last_statustext = text;
            _pending_log_statustext = text;
            acfly::log_info("[飞控] " + text);
        }
    }
}
