// 6-axis orientation filter for the glasses' IMU (the magnetometer reports invalid data on
// the Air 4s, so yaw is held by gyro bias tracking rather than a compass).
//
// Mahony complementary filter: the gyro is integrated, the accelerometer pulls the
// estimate back to true vertical (only while it measures close to 1 g, i.e. the head isn't
// accelerating). Gyro bias is learned whenever the glasses are held still, which is what
// keeps yaw from creeping.
#pragma once

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

namespace rayneo {

// IMU axes -> head frame (X right, Y up, Z back). Measured on a worn Air 4s with
// tools/record.py: turning left is +Y, looking up is +X, left ear down is +Z and gravity
// reads on +Y, so the IMU already uses the head frame. (Other RayNeo models are reported
// with X forward, Y left, Z up; if one turns up with that layout, map it here.)
inline glm::vec3 sensorToHead(const float v[3]) { return {v[0], v[1], v[2]}; }

struct FusionSettings {
    float kpStartup = 5.0f;           // tilt correction gain for the first seconds
    float kp = 0.6f;                  // tilt correction gain afterwards
    float startupSeconds = 2.0f;
    float accelTolerance = 0.15f;     // fraction of g at which tilt correction fades out
    float stillGyroStdDps = 0.5f;     // per-axis std over a window to count as still
    float stillAccelStd = 0.15f;      // m/s^2
    float biasMaxStepDps = 0.5f;      // larger window means look like slow head motion, not bias
    float biasFirstMaxDps = 3.0f;     // accepted for the first bias estimate
    float biasAlpha = 0.1f;           // EMA weight per still window after the first
    int windowSamples = 250;          // 0.5 s at 500 Hz
};

class Fusion {
public:
    explicit Fusion(FusionSettings s = {}) : s_(s) {}

    void reset();

    // gyro in rad/s and accel in m/s^2, both already in the head frame (X right, Y up, Z back).
    void update(const glm::vec3& gyroRad, const glm::vec3& accel, float dt);

    bool initialized() const { return initialized_; }
    bool biasCalibrated() const { return biasCalibrated_; }
    glm::vec3 bias() const { return bias_; }
    glm::vec3 angularVelocity() const { return omega_; }

    glm::quat world() const { return q_; }
    glm::quat relative() const { return glm::conjugate(ref_) * q_; }

    // Makes the current view direction the display frame: keeps its yaw and pitch, drops roll.
    void recenter();

private:
    void trackBias(const glm::vec3& gyroRad, const glm::vec3& accel);

    FusionSettings s_;
    bool initialized_ = false;
    bool biasCalibrated_ = false;
    float elapsed_ = 0.0f;
    glm::quat q_{1, 0, 0, 0};
    glm::quat ref_{1, 0, 0, 0};
    glm::vec3 bias_{0};
    glm::vec3 omega_{0};

    // still-window accumulators
    int n_ = 0;
    glm::dvec3 gSum_{0}, gSq_{0};
    double aSum_ = 0, aSq_ = 0;
};

// Yaw (left +), pitch (up +), roll (left ear down +) in radians, for display.
glm::vec3 yawPitchRoll(const glm::quat& q);

} // namespace rayneo
