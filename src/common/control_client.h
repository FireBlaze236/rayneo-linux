// Client side of rayneod's control socket: one command line in, the reply text out.
#pragma once

#include <cstdio>
#include <string>

#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include "common/pose_shm.h"

namespace rayneo {

// Sends one command to rayneod (default) or another control socket such as
// screenSocketPath(). Returns false if nothing listens there; a reply starting with
// "error" means the command was refused.
inline bool sendControl(const std::string& line, std::string* reply = nullptr,
                        const std::string& path = controlSocketPath())
{
    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    std::snprintf(addr.sun_path, sizeof addr.sun_path, "%s", path.c_str());
    int fd = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (fd < 0)
        return false;
    if (connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof addr) != 0) {
        close(fd);
        return false;
    }
    const std::string msg = line + "\n";
    bool ok = write(fd, msg.data(), msg.size()) == static_cast<ssize_t>(msg.size());
    std::string out;
    char buf[512];
    ssize_t n;
    while (ok && (n = read(fd, buf, sizeof buf)) > 0)
        out.append(buf, static_cast<size_t>(n));
    close(fd);
    if (reply)
        *reply = out;
    return ok;
}

} // namespace rayneo
