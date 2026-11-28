#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include "common/protocol.h"

namespace rayneo {

// The glasses' IMU / control interface, opened through the kernel's hidraw node (the
// usbhid driver stays bound; nothing is detached).
class Device {
public:
    // /dev/hidrawN of the first connected RayNeo glasses, if any.
    static std::optional<std::string> find();

    bool open(const std::string& path);
    void close();
    bool isOpen() const { return fd_ >= 0; }
    int fd() const { return fd_; }
    const std::string& path() const { return path_; }

    // Sends one command. Anything outside the allowlist in protocol.h is refused.
    bool send(Command command, uint8_t value = 0);

    enum class ReadResult { Frame, Empty, Disconnected };
    ReadResult read(uint8_t (&frame)[kFrameSize], size_t& length);

    ~Device() { close(); }

private:
    int fd_ = -1;
    std::string path_;
};

} // namespace rayneo
