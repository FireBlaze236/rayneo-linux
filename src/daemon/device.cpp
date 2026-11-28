#include "daemon/device.h"

#include <cerrno>
#include <cstdio>
#include <filesystem>
#include <fstream>

#include <fcntl.h>
#include <unistd.h>

namespace rayneo {

std::optional<std::string> Device::find()
{
    namespace fs = std::filesystem;
    std::error_code ec;
    for (const auto& entry : fs::directory_iterator("/sys/class/hidraw", ec)) {
        std::ifstream uevent(entry.path() / "device" / "uevent");
        std::string line;
        while (std::getline(uevent, line)) {
            // HID_ID=<bus>:<vendor>:<product>, e.g. HID_ID=0003:00001BBB:0000AF50
            if (line.rfind("HID_ID=", 0) != 0)
                continue;
            unsigned bus = 0, vid = 0, pid = 0;
            if (std::sscanf(line.c_str() + 7, "%x:%x:%x", &bus, &vid, &pid) == 3 &&
                vid == kVendorId && pid == kProductId)
                return "/dev/" + entry.path().filename().string();
        }
    }
    return std::nullopt;
}

bool Device::open(const std::string& path)
{
    close();
    fd_ = ::open(path.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0)
        return false;
    path_ = path;
    return true;
}

void Device::close()
{
    if (fd_ >= 0)
        ::close(fd_);
    fd_ = -1;
}

bool Device::send(Command command, uint8_t value)
{
    const auto id = static_cast<uint8_t>(command);
    if (!isAllowedCommand(id)) {
        std::fprintf(stderr, "refusing to send command 0x%02x: not on the allowlist\n", id);
        return false;
    }
    if (fd_ < 0)
        return false;
    // hidraw wants the report id first; this device has no numbered reports, so it's 0.
    uint8_t buf[1 + kFrameSize] = {};
    buf[1] = kMagicHostToGlasses;
    buf[2] = id;
    buf[3] = value;
    for (int attempt = 0; attempt < 3; attempt++) {
        ssize_t n = ::write(fd_, buf, sizeof buf);
        if (n == static_cast<ssize_t>(sizeof buf))
            return true;
        if (n < 0 && (errno == EAGAIN || errno == EINTR)) {
            usleep(2000);
            continue;
        }
        break;
    }
    return false;
}

Device::ReadResult Device::read(uint8_t (&frame)[kFrameSize], size_t& length)
{
    if (fd_ < 0)
        return ReadResult::Disconnected;
    ssize_t n = ::read(fd_, frame, kFrameSize);
    if (n > 0) {
        length = static_cast<size_t>(n);
        return ReadResult::Frame;
    }
    if (n < 0 && (errno == EAGAIN || errno == EINTR))
        return ReadResult::Empty;
    return ReadResult::Disconnected;
}

} // namespace rayneo
