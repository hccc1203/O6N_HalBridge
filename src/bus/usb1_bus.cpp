#include "bus/usb1_bus.hpp"
#include <algorithm>
#include <array>
#include <cerrno>
#include <fcntl.h>
#include <poll.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

namespace o6n {
bool USB1_Bus::open() noexcept {
    if (fd_ >= 0) return true;
    fd_ = ::open(path_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0) return false;
    termios tty{};
    if (flock(fd_, LOCK_EX | LOCK_NB) < 0 || tcgetattr(fd_, &tty) < 0) {
        close();
        return false;
    }
    cfmakeraw(&tty);
    tty.c_cflag |= CLOCAL | CREAD;
    tty.c_cflag &= ~(CSTOPB | CRTSCTS);
    int dtr = TIOCM_DTR;
    if (cfsetspeed(&tty, B115200) < 0 || tcsetattr(fd_, TCSANOW, &tty) < 0 ||
        (ioctl(fd_, TIOCMBIS, &dtr) < 0 && errno != ENOTTY) || tcflush(fd_, TCIOFLUSH) < 0) {
        close();
        return false;
    }
    return true;
}

void USB1_Bus::close() noexcept {
    if (fd_ >= 0) ::close(fd_);
    fd_ = -1;
}

bool USB1_Bus::exchange(std::string_view command, std::string_view expected, Period timeout) noexcept {
    Reply buffer{};
    int length = request(command, buffer, timeout);
    return length >= 0 && std::string_view(buffer.data(), length) == expected;
}

int USB1_Bus::request(std::string_view command, Reply& buffer, Period timeout) noexcept {
    if (fd_ < 0 || command.empty() || command.size() >= buffer.size() ||
        command.find_first_of("\r\n\0", 0, 3) != command.npos) return -1;
    std::copy(command.begin(), command.end(), buffer.begin());
    buffer[command.size()] = '\n';
    auto deadline = Clock::now() + timeout;
    std::size_t sent = 0, received = 0;
    while (Clock::now() < deadline) {
        bool writing = sent < command.size() + 1;
        pollfd pfd{fd_, static_cast<short>(writing ? POLLOUT : POLLIN), 0};
        auto remaining = std::chrono::ceil<Period>(deadline - Clock::now()).count();
        if (remaining <= 0) break;
        int rc = poll(&pfd, 1, static_cast<int>(remaining));
        if (rc < 0 && errno == EINTR) continue;
        if (rc <= 0 || (pfd.revents & (POLLHUP | POLLERR | POLLNVAL))) break;
        ssize_t n = writing ? ::write(fd_, buffer.data() + sent, command.size() + 1 - sent)
                            : ::read(fd_, buffer.data() + received, 1);
        if (n < 0 && (errno == EINTR || errno == EAGAIN)) continue;
        if (n <= 0) break;
        if (writing) {
            sent += static_cast<std::size_t>(n);
        } else if (buffer[received] == '\n') {
            return static_cast<int>(received);
        } else if (++received == buffer.size()) {
            break;
        }
    }
    // 超时后回复可能晚到，不能让下一条指令误认成自己的确认。
    close();
    return -1;
}
}
