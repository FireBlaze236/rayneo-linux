#include "daemon/fusion.h"

#include <algorithm>
#include <cmath>

#define GLM_ENABLE_EXPERIMENTAL
#include <glm/gtx/quaternion.hpp> // glm::rotation

namespace rayneo {

namespace {

constexpr float kG = 9.80665f;
constexpr float kDegToRad = 0.017453292519943295f;
const glm::vec3 kUp{0, 1, 0};
const glm::vec3 kForward{0, 0, -1};

glm::quat expMap(const glm::vec3& halfAngleAxis)
{
    float theta = glm::length(halfAngleAxis);
    if (theta < 1e-9f)
        return glm::normalize(glm::quat(1, halfAngleAxis.x, halfAngleAxis.y, halfAngleAxis.z));
    glm::vec3 v = halfAngleAxis * (std::sin(theta) / theta);
    return glm::quat(std::cos(theta), v.x, v.y, v.z);
}

} // namespace

void Fusion::reset()
{
    initialized_ = false;
    elapsed_ = 0;
    q_ = ref_ = glm::quat(1, 0, 0, 0);
    omega_ = glm::vec3(0);
    n_ = 0;
    gSum_ = gSq_ = glm::dvec3(0);
    aSum_ = aSq_ = 0;
    // The learned bias is kept: it belongs to the sensor, not to this session.
}

void Fusion::update(const glm::vec3& gyroRad, const glm::vec3& accel, float dt)
{
    trackBias(gyroRad, accel);

    const float aLen = glm::length(accel);
    if (!initialized_) {
        if (aLen < 0.5f * kG)
            return;
        // Shortest rotation taking the measured "up" onto world up: level, facing forward.
        q_ = glm::rotation(accel / aLen, kUp);
        initialized_ = true;
        recenter();
        return;
    }
    if (dt <= 0.0f || dt > 0.05f)
        return; // gap in the stream; keep the last estimate

    glm::vec3 omega = gyroRad - bias_;
    omega_ = omega;

    elapsed_ += dt;
    const float kp = elapsed_ < s_.startupSeconds ? s_.kpStartup : s_.kp;
    const float weight = std::clamp(1.0f - std::abs(aLen - kG) / (s_.accelTolerance * kG), 0.0f, 1.0f);
    if (weight > 0.0f) {
        glm::vec3 measuredUp = accel / aLen;
        glm::vec3 estimatedUp = glm::conjugate(q_) * kUp; // world up seen from the head
        omega += (kp * weight) * glm::cross(measuredUp, estimatedUp);
    }

    q_ = glm::normalize(q_ * expMap(0.5f * dt * omega));
}

void Fusion::trackBias(const glm::vec3& g, const glm::vec3& a)
{
    gSum_ += glm::dvec3(g);
    gSq_ += glm::dvec3(g) * glm::dvec3(g);
    const double aLen = glm::length(a);
    aSum_ += aLen;
    aSq_ += aLen * aLen;
    if (++n_ < s_.windowSamples)
        return;

    const double n = n_;
    const glm::dvec3 mean = gSum_ / n;
    const glm::dvec3 var = glm::max(gSq_ / n - mean * mean, glm::dvec3(0));
    const double aMean = aSum_ / n;
    const double aStd = std::sqrt(std::max(aSq_ / n - aMean * aMean, 0.0));
    n_ = 0;
    gSum_ = gSq_ = glm::dvec3(0);
    aSum_ = aSq_ = 0;

    const double stillStd = s_.stillGyroStdDps * kDegToRad;
    const bool still = std::sqrt(var.x) < stillStd && std::sqrt(var.y) < stillStd &&
                       std::sqrt(var.z) < stillStd && aStd < s_.stillAccelStd &&
                       std::abs(aMean - kG) < 0.1 * kG;
    if (!still)
        return;

    const glm::vec3 m(mean);
    if (!biasCalibrated_) {
        if (glm::length(m) < s_.biasFirstMaxDps * kDegToRad) {
            bias_ = m;
            biasCalibrated_ = true;
        }
        return;
    }
    if (glm::length(m - bias_) < s_.biasMaxStepDps * kDegToRad)
        bias_ += s_.biasAlpha * (m - bias_);
}

void Fusion::recenter()
{
    const glm::vec3 ypr = yawPitchRoll(q_);
    ref_ = glm::angleAxis(ypr.x, kUp) * glm::angleAxis(ypr.y, glm::vec3(1, 0, 0));
}

glm::vec3 yawPitchRoll(const glm::quat& q)
{
    const glm::vec3 f = q * kForward;
    const float yaw = std::atan2(-f.x, -f.z);
    const float pitch = std::asin(std::clamp(f.y, -1.0f, 1.0f));
    const glm::quat yp = glm::angleAxis(yaw, kUp) * glm::angleAxis(pitch, glm::vec3(1, 0, 0));
    const glm::quat r = glm::conjugate(yp) * q; // what's left is a rotation about Z
    const float roll = 2.0f * std::atan2(r.z, r.w);
    return {yaw, pitch, std::remainder(roll, 2.0f * static_cast<float>(M_PI))};
}

} // namespace rayneo
