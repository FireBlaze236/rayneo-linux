// fusion-replay: runs a recording from tools/record.py through the same axis mapping and
// orientation filter as rayneod and prints the pose over time.
//
//   fusion-replay recording.csv [interval_seconds] [recenter_at_seconds]
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>

#include "daemon/fusion.h"

using namespace rayneo;

int main(int argc, char** argv)
{
    if (argc < 2) {
        std::fprintf(stderr, "usage: %s recording.csv [interval_seconds] [recenter_at_seconds]\n", argv[0]);
        return 2;
    }
    const double interval = argc > 2 ? std::atof(argv[2]) : 0.5;
    double recenterAt = argc > 3 ? std::atof(argv[3]) : -1.0;
    std::ifstream in(argv[1]);
    std::string line;
    std::getline(in, line); // header
    Fusion fusion;
    bool haveTick = false;
    uint32_t lastTick = 0;
    double nextPrint = 0;
    bool reportedBias = false;
    std::printf("    t   yaw(left+) pitch(up+) roll(left-ear-down+)\n");
    while (std::getline(in, line)) {
        std::stringstream ss(line);
        double t;
        unsigned long tick;
        float acc[3], gyro[3];
        char c;
        if (!(ss >> t >> c >> tick >> c >> acc[0] >> c >> acc[1] >> c >> acc[2] >> c >> gyro[0] >> c >>
              gyro[1] >> c >> gyro[2]))
            continue;
        const float dt = haveTick ? static_cast<float>(static_cast<uint32_t>(tick) - lastTick) * 1e-4f : 0.0f;
        lastTick = static_cast<uint32_t>(tick);
        haveTick = true;
        fusion.update(sensorToHead(gyro) * 0.017453292519943295f, sensorToHead(acc), dt);
        if (recenterAt >= 0 && t >= recenterAt) {
            fusion.recenter();
            std::printf("%5.1f  recenter\n", t);
            recenterAt = -1;
        }
        if (fusion.biasCalibrated() && !reportedBias) {
            reportedBias = true;
            const glm::vec3 b = glm::degrees(fusion.bias());
            std::printf("%5.1f  gyro bias calibrated %.3f %.3f %.3f deg/s\n", t, b.x, b.y, b.z);
        }
        if (t >= nextPrint) {
            nextPrint = t + interval;
            const glm::vec3 ypr = glm::degrees(yawPitchRoll(fusion.relative()));
            std::printf("%5.1f %8.1f %9.1f %9.1f\n", t, ypr.x, ypr.y, ypr.z);
        }
    }
    return 0;
}
