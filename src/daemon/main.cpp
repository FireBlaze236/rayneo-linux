// rayneod: user-space driver for RayNeo Air glasses.
//
// Finds the glasses (and keeps looking after unplug), switches the IMU stream on, fuses it
// into a head orientation and publishes that through shared memory (common/pose_shm.h).
// A UNIX socket takes one-line commands (see handleCommand) from rayneoctl.
#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <csignal>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <string>
#include <vector>

#include <poll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

#include "common/control_server.h"
#include "common/pose_shm.h"
#include "common/protocol.h"
#include "daemon/device.h"
#include "daemon/fusion.h"

using namespace rayneo;

namespace {

volatile std::sig_atomic_t g_stop = 0;
bool g_verbose = false;

uint64_t nowNs()
{
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ull + static_cast<uint64_t>(ts.tv_nsec);
}

void logf(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
void logf(const char* fmt, ...)
{
    std::fprintf(stderr, "[%10.3f] ", static_cast<double>(nowNs()) * 1e-9);
    va_list ap;
    va_start(ap, fmt);
    std::vfprintf(stderr, fmt, ap);
    va_end(ap);
    std::fputc('\n', stderr);
}

constexpr float kDegToRad = 0.017453292519943295f;
constexpr uint64_t kSecond = 1000000000ull;

class Daemon {
public:
    bool start()
    {
        if (!pose_.open()) {
            logf("cannot create %s: %s", posePath().c_str(), std::strerror(errno));
            return false;
        }
        std::string err;
        if (!control_.open(controlSocketPath(), err)) {
            logf("rayneod: %s", err.c_str());
            return false;
        }
        return true;
    }

    void run()
    {
        while (!g_stop) {
            const uint64_t now = nowNs();
            housekeeping(now);

            std::vector<pollfd> fds;
            fds.push_back({control_.fd(), POLLIN, 0});
            if (dev_.isOpen())
                fds.push_back({dev_.fd(), POLLIN, 0});
            if (poll(fds.data(), fds.size(), 200) < 0 && errno != EINTR) {
                logf("poll: %s", std::strerror(errno));
                break;
            }
            if (fds[0].revents & POLLIN)
                control_.serveOne([this](const std::string& line) { return handleCommand(line); });
            if (fds.size() > 1 && fds[1].revents) {
                if (fds[1].revents & (POLLERR | POLLHUP | POLLNVAL))
                    disconnect("device went away");
                else
                    readDevice();
            }
        }
        shutdown();
    }

private:
    // ---- device lifecycle ----

    void housekeeping(uint64_t now)
    {
        if (!dev_.isOpen()) {
            if (now - lastScanNs_ >= kSecond) {
                lastScanNs_ = now;
                connect();
            }
            return;
        }
        // The glasses stop streaming when they sleep or after some USB hiccups: re-arm.
        if (now - lastImuNs_ > kSecond && now - lastImuOnNs_ > 2 * kSecond) {
            if (g_verbose || lastImuNs_ != 0)
                logf("no IMU data for %.1f s, sending IMU on", (now - lastImuNs_) / 1e9);
            dev_.send(Command::ImuOn);
            lastImuOnNs_ = now;
            streaming_ = false;
        }
        if (now - rateWindowNs_ >= kSecond) {
            imuRate_ = rateCount_ * 1e9f / static_cast<float>(now - rateWindowNs_);
            rateCount_ = 0;
            rateWindowNs_ = now;
        }
        if (!streaming_)
            publish(now); // keep the flags fresh while no samples arrive
    }

    void connect()
    {
        auto path = Device::find();
        if (!path)
            return;
        if (!dev_.open(*path)) {
            if (!warnedOpen_)
                logf("found glasses at %s but cannot open it: %s (is udev/70-rayneo-air.rules installed?)",
                     path->c_str(), std::strerror(errno));
            warnedOpen_ = true;
            return;
        }
        warnedOpen_ = false;
        logf("glasses connected at %s", path->c_str());
        fusion_.reset();
        haveTick_ = false;
        streaming_ = false;
        lastImuNs_ = 0;
        rateWindowNs_ = nowNs();
        rateCount_ = 0;
        // Start from a known state: stream off, ask who it is, stream on.
        dev_.send(Command::ImuOff);
        dev_.send(Command::DeviceInfo);
        dev_.send(Command::ImuOn);
        lastImuOnNs_ = nowNs();
        publish(nowNs());
    }

    void disconnect(const char* why)
    {
        if (!dev_.isOpen())
            return;
        logf("glasses disconnected (%s)", why);
        dev_.close();
        haveInfo_ = false;
        streaming_ = false;
        imuRate_ = 0;
        publish(nowNs());
    }

    void readDevice()
    {
        uint8_t frame[kFrameSize];
        size_t len = 0;
        for (int i = 0; i < 64; i++) {
            switch (dev_.read(frame, len)) {
            case Device::ReadResult::Empty:
                return;
            case Device::ReadResult::Disconnected:
                disconnect("read failed");
                return;
            case Device::ReadResult::Frame:
                handleFrame(frame, len);
                break;
            }
        }
    }

    void handleFrame(const uint8_t* b, size_t len)
    {
        if (len < 2 || b[0] != kMagicGlassesToHost)
            return;
        if (b[1] == kTypeImu) {
            ImuSample s{};
            if (parseImu(b, len, s))
                handleImu(s);
        } else if (b[1] == kTypeAck && len >= 9) {
            handleAck(b, len);
        } else if (g_verbose) {
            logf("unknown frame type 0x%02x", b[1]);
        }
    }

    void handleImu(const ImuSample& s)
    {
        const uint64_t now = nowNs();
        lastImuNs_ = now;
        rateCount_++;
        sampleCount_++;
        if (!streaming_) {
            streaming_ = true;
            logf("IMU streaming");
        }
        float dt = 0.0f;
        if (haveTick_)
            dt = static_cast<float>(s.tick - lastTick_) * 1e-4f; // u32 wraparound is fine
        lastTick_ = s.tick;
        haveTick_ = true;
        temperature_ = s.temperature;

        const glm::vec3 gyro = sensorToHead(s.gyroDps) * kDegToRad;
        accel_ = sensorToHead(s.acc);
        const bool wasCalibrated = fusion_.biasCalibrated();
        fusion_.update(gyro, accel_, dt);
        if (!wasCalibrated && fusion_.biasCalibrated()) {
            const glm::vec3 b = fusion_.bias() / kDegToRad;
            logf("gyro bias calibrated: %.3f %.3f %.3f deg/s", b.x, b.y, b.z);
        }
        publish(now);
    }

    void handleAck(const uint8_t* b, size_t len)
    {
        const uint8_t value = b[8];
        if (value == 0x00) {
            if (parseDeviceInfo(b, len, info_)) {
                haveInfo_ = true;
                sideBySide_ = info_.sideBySide != 0;
                logf("device: board 0x%02x, firmware %s, %u Hz, brightness %u/%u, %s mode",
                     info_.boardId, info_.firmwareDate.c_str(), info_.glassesFps, info_.luminance,
                     info_.maxLuminance, sideBySide_ ? "3D" : "2D");
            }
            return;
        }
        switch (value) {
        case kNotifySleep:
            logf("glasses went to sleep");
            streaming_ = false;
            break;
        case kNotifyWake:
            logf("glasses woke up");
            dev_.send(Command::ImuOn);
            lastImuOnNs_ = nowNs();
            break;
        case static_cast<uint8_t>(Command::Display3D):
        case static_cast<uint8_t>(Command::Display2D):
        case static_cast<uint8_t>(Command::LuminanceUp):
        case static_cast<uint8_t>(Command::LuminanceDown):
            dev_.send(Command::DeviceInfo); // refresh mode / brightness
            break;
        case static_cast<uint8_t>(Command::ImuOn):
        case static_cast<uint8_t>(Command::ImuOff):
            // Also sent unprompted when the glasses switch the stream themselves.
            logf("ack/notify: IMU %s", value == static_cast<uint8_t>(Command::ImuOn) ? "on" : "off");
            break;
        default:
            // Buttons on the glasses and anything else we don't know yet.
            logf("notify 0x%02x", value);
            dev_.send(Command::DeviceInfo);
            break;
        }
    }

    void publish(uint64_t now)
    {
        PoseData d{};
        d.flags = (dev_.isOpen() ? kPoseDeviceConnected : 0) |
                  (streaming_ && fusion_.initialized() ? kPoseImuStreaming : 0) |
                  (fusion_.biasCalibrated() ? kPoseBiasCalibrated : 0) |
                  (sideBySide_ ? kPoseSideBySide : 0);
        d.sampleCount = sampleCount_;
        d.timestampNs = streaming_ ? lastImuNs_ : now;
        const glm::quat rel = fusion_.relative(), world = fusion_.world();
        const float qr[4] = {rel.x, rel.y, rel.z, rel.w}, qw[4] = {world.x, world.y, world.z, world.w};
        std::memcpy(d.qRelative, qr, sizeof qr);
        std::memcpy(d.qWorld, qw, sizeof qw);
        const glm::vec3 w = fusion_.angularVelocity();
        d.angularVelocity[0] = w.x;
        d.angularVelocity[1] = w.y;
        d.angularVelocity[2] = w.z;
        d.acceleration[0] = accel_.x;
        d.acceleration[1] = accel_.y;
        d.acceleration[2] = accel_.z;
        d.imuRateHz = imuRate_;
        d.temperatureC = temperature_;
        d.recenterCount = recenterCount_;
        pose_.write(d);
    }

    // ---- control socket ----

    std::string handleCommand(const std::string& line)
    {
        const std::vector<std::string> args = splitWords(line);
        if (args.empty())
            return "error: empty command";
        const std::string& cmd = args[0];
        const std::string arg = args.size() > 1 ? args[1] : "";

        if (cmd == "status")
            return status();
        if (cmd == "recenter") {
            fusion_.recenter();
            recenterCount_++;
            publish(nowNs());
            return "ok";
        }
        if (!dev_.isOpen())
            return "error: glasses not connected";
        if (cmd == "info") {
            dev_.send(Command::DeviceInfo);
            return "ok";
        }
        if (cmd == "sbs" && (arg == "on" || arg == "off")) {
            return dev_.send(arg == "on" ? Command::Display3D : Command::Display2D) ? "ok" : "error: send failed";
        }
        if (cmd == "brightness" && (arg == "up" || arg == "down")) {
            return dev_.send(arg == "up" ? Command::LuminanceUp : Command::LuminanceDown) ? "ok" : "error: send failed";
        }
        return "error: unknown command '" + line + "'";
    }

    std::string status()
    {
        char buf[1024];
        std::string out;
        auto add = [&](const char* fmt, auto... v) {
            std::snprintf(buf, sizeof buf, fmt, v...);
            out += buf;
        };
        add("connected: %s\n", dev_.isOpen() ? dev_.path().c_str() : "no");
        add("imu: %s, %.0f Hz, %u samples\n", streaming_ ? "streaming" : "idle", imuRate_, sampleCount_);
        const glm::vec3 b = fusion_.bias() / kDegToRad;
        add("gyro bias: %s (%.3f %.3f %.3f deg/s)\n", fusion_.biasCalibrated() ? "calibrated" : "not yet",
            b.x, b.y, b.z);
        const glm::vec3 ypr = yawPitchRoll(fusion_.relative()) / kDegToRad;
        add("pose: yaw %.1f pitch %.1f roll %.1f deg\n", ypr.x, ypr.y, ypr.z);
        const glm::vec3 w = yawPitchRoll(fusion_.world()) / kDegToRad;
        add("gravity tilt: pitch %.1f roll %.1f deg (fused world pitch %.1f roll %.1f)\n",
            std::atan2(-accel_.z, std::hypot(accel_.x, accel_.y)) / kDegToRad,
            std::atan2(accel_.x, accel_.y) / kDegToRad, w.y, w.z);
        add("accel: %.2f %.2f %.2f m/s^2 (head frame: x right, y up, z back)\n", accel_.x, accel_.y, accel_.z);
        add("temperature: %.1f C\n", temperature_);
        if (haveInfo_) {
            add("firmware: %s, board 0x%02x\n", info_.firmwareDate.c_str(), info_.boardId);
            add("display: %u Hz, %s mode, brightness %u/%u, volume %u/%u\n", info_.glassesFps,
                info_.sideBySide ? "3D side-by-side" : "2D", info_.luminance, info_.maxLuminance,
                info_.volume, info_.maxVolume);
        }
        return out;
    }

    void shutdown()
    {
        if (dev_.isOpen()) {
            dev_.send(Command::ImuOff);
            dev_.close();
        }
        control_.close();
        pose_.close();
        logf("stopped");
    }

    Device dev_;
    Fusion fusion_;
    PoseWriter pose_;
    DeviceInfo info_;
    bool haveInfo_ = false;
    bool sideBySide_ = false;
    bool streaming_ = false;
    bool warnedOpen_ = false;
    ControlServer control_;
    uint64_t lastScanNs_ = 0, lastImuNs_ = 0, lastImuOnNs_ = 0, rateWindowNs_ = 0;
    uint32_t lastTick_ = 0, sampleCount_ = 0, rateCount_ = 0, recenterCount_ = 0;
    bool haveTick_ = false;
    float imuRate_ = 0, temperature_ = 0;
    glm::vec3 accel_{0};
};

void onSignal(int) { g_stop = 1; }

} // namespace

int main(int argc, char** argv)
{
    for (int i = 1; i < argc; i++) {
        if (!std::strcmp(argv[i], "-v") || !std::strcmp(argv[i], "--verbose")) {
            g_verbose = true;
        } else {
            std::fprintf(stderr, "usage: %s [-v|--verbose]\n", argv[0]);
            return 2;
        }
    }
    setvbuf(stderr, nullptr, _IOLBF, 0);
    struct sigaction sa {};
    sa.sa_handler = onSignal;
    sigaction(SIGINT, &sa, nullptr);
    sigaction(SIGTERM, &sa, nullptr);
    signal(SIGPIPE, SIG_IGN);

    Daemon d;
    if (!d.start())
        return 1;
    logf("rayneod running, waiting for glasses");
    d.run();
    return 0;
}
