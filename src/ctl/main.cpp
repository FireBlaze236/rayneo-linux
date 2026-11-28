// rayneoctl: talks to rayneod.
//
//   rayneoctl status              connection, IMU rate, bias, pose, device info
//   rayneoctl recenter            make the current view direction "straight ahead"
//   rayneoctl sbs on|off          3D side-by-side / 2D display mode
//   rayneoctl brightness up|down
//   rayneoctl info                re-read device info from the glasses
//   rayneoctl watch               live pose from shared memory (Ctrl+C to stop)
//   rayneoctl screen <command>    control rayneo-screen: zoom in|out|reset, follow, hide, status
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <string>


#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include "common/control_client.h"
#include "common/pose_shm.h"

using namespace rayneo;

namespace {

volatile std::sig_atomic_t g_stop = 0;

int usage()
{
    std::fprintf(stderr,
                 "usage: rayneoctl status | recenter | sbs on|off | brightness up|down | info | watch\n"
                 "       rayneoctl screen zoom in|out|reset | move ... | depth ... | lock ... | roll left|right|reset\n"
                 "                        | face [all|selected] | recenter selected\n"
                 "                        | follow [on|off] | hide [on|off] | add | remove | reset | status | quit\n");
    return 2;
}

int sendCommand(const std::string& line)
{
    std::string reply;
    if (!sendControl(line, &reply)) {
        std::fprintf(stderr, "rayneod is not running (%s)\n", controlSocketPath().c_str());
        return 1;
    }
    std::fputs(reply.c_str(), stdout);
    return reply.rfind("error", 0) == 0 ? 1 : 0;
}

glm::vec3 yawPitchRoll(const glm::quat& q)
{
    const glm::vec3 f = q * glm::vec3(0, 0, -1);
    const float yaw = std::atan2(-f.x, -f.z);
    const float pitch = std::asin(glm::clamp(f.y, -1.0f, 1.0f));
    const glm::quat yp = glm::angleAxis(yaw, glm::vec3(0, 1, 0)) * glm::angleAxis(pitch, glm::vec3(1, 0, 0));
    const glm::quat r = glm::conjugate(yp) * q;
    return glm::degrees(glm::vec3(yaw, pitch, std::remainder(2.0f * std::atan2(r.z, r.w), 2.0f * float(M_PI))));
}

int watch()
{
    signal(SIGINT, [](int) { g_stop = 1; });
    PoseReader reader;
    uint32_t lastCount = 0;
    int stale = 0;
    while (!g_stop) {
        PoseData d{};
        if (!reader.open() || !reader.read(d)) {
            std::printf("\rwaiting for rayneod...                                                   ");
        } else {
            // rayneod recreates the block when it restarts: reopen if samples stop.
            stale = (d.sampleCount == lastCount) ? stale + 1 : 0;
            lastCount = d.sampleCount;
            if (stale > 20)
                reader.close();
            const glm::quat q(d.qRelative[3], d.qRelative[0], d.qRelative[1], d.qRelative[2]);
            const glm::vec3 ypr = yawPitchRoll(q);
            const glm::vec3 w = glm::degrees(glm::vec3(d.angularVelocity[0], d.angularVelocity[1], d.angularVelocity[2]));
            std::printf("\r%s%s yaw %7.1f  pitch %6.1f  roll %6.1f deg | w %7.1f %7.1f %7.1f deg/s | %3.0f Hz %s  ",
                        d.flags & kPoseDeviceConnected ? "" : "[no glasses] ",
                        d.flags & kPoseImuStreaming ? "" : "[idle] ", ypr.x, ypr.y, ypr.z, w.x, w.y, w.z,
                        d.imuRateHz, d.flags & kPoseBiasCalibrated ? "" : "(bias: keep still)");
        }
        std::fflush(stdout);
        timespec ts{0, 50000000};
        nanosleep(&ts, nullptr);
    }
    std::printf("\n");
    return 0;
}

} // namespace

int main(int argc, char** argv)
{
    if (argc < 2)
        return usage();
    const std::string cmd = argv[1];
    if (cmd == "watch")
        return watch();
    if (cmd == "status" || cmd == "recenter" || cmd == "info")
        return argc == 2 ? sendCommand(cmd) : usage();
    if ((cmd == "sbs" || cmd == "brightness") && argc == 3)
        return sendCommand(cmd + " " + argv[2]);
    if (cmd == "screen" && argc >= 3) {
        std::string line;
        for (int i = 2; i < argc; i++)
            line += (i > 2 ? " " : "") + std::string(argv[i]);
        std::string reply;
        if (!sendControl(line, &reply, screenSocketPath())) {
            std::fprintf(stderr, "rayneo-screen is not running\n");
            return 1;
        }
        std::fputs(reply.c_str(), stdout);
        return reply.rfind("error", 0) == 0 ? 1 : 0;
    }
    return usage();
}
