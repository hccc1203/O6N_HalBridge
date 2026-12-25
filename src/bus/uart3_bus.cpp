#include "bus/uart3_bus.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <fcntl.h>
#include <numeric>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <thread>
#include <unistd.h>

namespace o6n {
namespace {
using namespace std::chrono_literals;
constexpr auto transaction_timeout = 50ms;

Bytes packet(std::uint8_t id, std::uint8_t instruction, const Bytes& params) {
    Bytes frame(params.size() + 6);
    frame[0] = frame[1] = 255;
    frame[2] = id;
    frame[3] = std::uint8_t(params.size() + 2);
    frame[4] = instruction;
    std::copy(params.begin(), params.end(), frame.begin() + 5);
    frame.back() = std::uint8_t(~std::accumulate(frame.begin() + 2, frame.end() - 1, 0));
    return frame;
}

bool wait_fd(int fd, short events, Clock::time_point deadline) {
    for (;;) {
        auto left = std::chrono::ceil<Period>(deadline - Clock::now());
        if (left.count() <= 0) return false;
        pollfd p{fd, events, 0};
        int rc = ::poll(&p, 1, int(left.count()));
        if (rc < 0 && errno == EINTR) continue;
        return rc > 0 && (p.revents & events) && !(p.revents & (POLLERR | POLLHUP | POLLNVAL));
    }
}

bool send_frame(int fd, const Bytes& frame, Clock::time_point deadline) {
    if (::tcflush(fd, TCIFLUSH) < 0) return false;
    std::size_t sent = 0;
    while (sent < frame.size() && wait_fd(fd, POLLOUT, deadline)) {
        auto n = ::write(fd, frame.data() + sent, frame.size() - sent);
        if (n < 0 && (errno == EINTR || errno == EAGAIN)) continue;
        if (n <= 0) return false;
        sent += std::size_t(n);
    }
    return sent == frame.size();
}
} // namespace

bool UART3Bus::open() noexcept {
    if (fd_ >= 0) return true;
    fd_ = ::open(path_.c_str(), O_RDWR | O_NOCTTY | O_CLOEXEC | O_NONBLOCK);
    if (fd_ < 0) return false;
    termios t{};
    if (::tcgetattr(fd_, &t) == 0) {
        ::cfmakeraw(&t);
        t.c_cflag &= ~(CRTSCTS | CSTOPB);
        t.c_cflag |= CLOCAL | CREAD;
        if (::cfsetspeed(&t, B1000000) == 0 && ::tcsetattr(fd_, TCSANOW, &t) == 0) return true;
    }
    close();
    return false;
}

void UART3Bus::close() noexcept {
    if (fd_ >= 0) ::close(fd_);
    fd_ = -1;
}

bool UART3Bus::read_registers(std::uint8_t id, std::uint8_t address, std::uint8_t count, Bytes& out) {
    if (fd_ < 0 || id > 253 || count == 0 || count > 250 || address + count > 256) return false;
    const auto deadline = Clock::now() + transaction_timeout;
    const auto request = packet(id, 2, {address, count});
    if (!send_frame(fd_, request, deadline)) return false;
    Bytes buffer;
    while (wait_fd(fd_, POLLIN, deadline)) {
        std::uint8_t chunk[128];
        auto n = ::read(fd_, chunk, sizeof chunk);
        if (n < 0 && (errno == EAGAIN || errno == EINTR)) continue;
        if (n <= 0) return false;
        buffer.insert(buffer.end(), chunk, chunk + n);
        while (buffer.size() >= 4) {
            int length = buffer[3];
            if (buffer[0] != 255 || buffer[1] != 255 || buffer[2] != id ||
                (length != 4 && length != 2 && length != count + 2)) {
                buffer.erase(buffer.begin());
                continue;
            }
            if (buffer.size() < std::size_t(4 + length)) break;
            auto end = buffer.begin() + 4 + length;
            if ((std::accumulate(buffer.begin() + 2, end, 0) & 255) != 255) {
                buffer.erase(buffer.begin());
                continue;
            }
            // 单线适配器有时会把刚发的请求原样送回来。
            if (!std::equal(buffer.begin(), end, request.begin(), request.end())) {
                if (buffer[4]) return false;
                if (length == count + 2) {
                    out.assign(buffer.begin() + 5, end - 1);
                    return true;
                }
            }
            buffer.erase(buffer.begin(), end);
        }
    }
    return false;
}

bool UART3Bus::sync_write(std::uint8_t address, std::uint8_t width, const std::vector<Entry>& entries) {
    if (fd_ < 0 || !width || address + width > 256 || entries.empty() ||
        entries.size() > 251u / (width + 1u)) return false;
    Bytes params{address, width};
    std::array<bool, 254> seen{};
    for (const auto& entry : entries) {
        if (entry.id >= seen.size() || seen[entry.id] || entry.data.size() != width) return false;
        seen[entry.id] = true;
        params.push_back(entry.id);
        params.insert(params.end(), entry.data.begin(), entry.data.end());
    }
    auto frame = packet(254, 0x83, params);
    auto deadline = Clock::now() + transaction_timeout;
    if (!send_frame(fd_, frame, deadline)) return false;
    // 广播没有回复。等驱动队列排空，再给 UART FIFO 留出一帧的发送时间。
    while (Clock::now() < deadline) {
        int queued = 0;
        if (::ioctl(fd_, TIOCOUTQ, &queued) < 0) return false;
        if (queued == 0) {
            auto finish = Clock::now() + 10us * static_cast<int>(frame.size());
            if (finish > deadline) return false;
            std::this_thread::sleep_until(finish);
            return true;
        }
        std::this_thread::sleep_for(100us);
    }
    return false;
}
} // namespace o6n
