// Server side of a one-line-command UNIX socket (used by rayneod and rayneo-screen).
// Each client connects, sends one line, gets the reply text and is disconnected.
#pragma once

#include <cctype>
#include <cerrno>
#include <cstring>
#include <functional>
#include <string>
#include <vector>

#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

namespace rayneo {

inline std::vector<std::string> splitWords(const std::string& line)
{
    std::vector<std::string> words;
    size_t i = 0;
    while (i < line.size()) {
        while (i < line.size() && std::isspace(static_cast<unsigned char>(line[i])))
            i++;
        size_t j = i;
        while (j < line.size() && !std::isspace(static_cast<unsigned char>(line[j])))
            j++;
        if (j > i)
            words.push_back(line.substr(i, j - i));
        i = j;
    }
    return words;
}

class ControlServer {
public:
    // Fails if another live process already serves `path`; removes a stale socket file.
    bool open(const std::string& path, std::string& error)
    {
        sockaddr_un addr{};
        addr.sun_family = AF_UNIX;
        if (path.size() >= sizeof addr.sun_path) {
            error = "socket path too long: " + path;
            return false;
        }
        std::strcpy(addr.sun_path, path.c_str());

        int probe = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
        const bool alive = connect(probe, reinterpret_cast<sockaddr*>(&addr), sizeof addr) == 0;
        ::close(probe);
        if (alive) {
            error = "already running (" + path + ")";
            return false;
        }
        ::unlink(path.c_str());

        fd_ = socket(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        const mode_t old = umask(0177); // owner only
        const bool ok = bind(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof addr) == 0 && listen(fd_, 8) == 0;
        umask(old);
        if (!ok) {
            error = "cannot listen on " + path + ": " + std::strerror(errno);
            ::close(fd_);
            fd_ = -1;
            return false;
        }
        path_ = path;
        return true;
    }

    int fd() const { return fd_; }

    // Accepts one pending client (if any), reads its command line and replies.
    void serveOne(const std::function<std::string(const std::string&)>& handler)
    {
        int c = accept4(fd_, nullptr, nullptr, SOCK_CLOEXEC);
        if (c < 0)
            return;
        // Short timeouts: a stuck client must not stall the IMU or render loop.
        timeval tv{0, 100000};
        setsockopt(c, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
        setsockopt(c, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv);
        std::string line;
        char ch;
        while (line.size() < 256 && ::read(c, &ch, 1) == 1 && ch != '\n')
            line += ch;
        std::string reply = handler(line);
        if (reply.empty() || reply.back() != '\n')
            reply += '\n';
        (void)!::send(c, reply.data(), reply.size(), MSG_NOSIGNAL);
        ::close(c);
    }

    void close()
    {
        if (fd_ >= 0) {
            ::close(fd_);
            ::unlink(path_.c_str());
        }
        fd_ = -1;
    }

    ~ControlServer() { close(); }

private:
    int fd_ = -1;
    std::string path_;
};

} // namespace rayneo
