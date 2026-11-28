// RayNeo Air glasses USB HID protocol (TCL / T&A Mobile, USB 1bbb:af50).
//
// Every report is 64 bytes, no report ids.
//   host -> glasses : 66 <command> <value> <payload...>
//   glasses -> host : 99 <type> <length u16> ...   type 0x65 = IMU sample, 0xC8 = ack / info / notify
//
// Command and frame layouts come from the RayNeo SDK headers (XRDeviceState.h, XRPacket.h)
// as published in github.com/verncat/RayNeo-Air-3S-Pro-OpenVR, and were checked against an Air 4s.
#pragma once

#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>

static_assert(std::endian::native == std::endian::little, "frames are little endian");

namespace rayneo {

constexpr uint16_t kVendorId = 0x1BBB;
constexpr uint16_t kProductId = 0xAF50;
constexpr size_t kFrameSize = 64;

constexpr uint8_t kMagicHostToGlasses = 0x66;
constexpr uint8_t kMagicGlassesToHost = 0x99;
constexpr uint8_t kTypeImu = 0x65;
constexpr uint8_t kTypeAck = 0xC8;

// The only commands this driver ever sends. All of them are runtime state the glasses
// also change from their own buttons, and all are undone by the opposite command or a
// replug. Commands that flash firmware or persist settings (0x66 reboot to bootloader,
// 0x1D/0x1F parameter reset/save, 0x3C/0x3F IMU calibration and gyro bias, 0x0D luma
// save, 0x73 panel colour) are deliberately absent, and isAllowedCommand() rejects them.
enum class Command : uint8_t {
    DeviceInfo = 0x00,
    ImuOn = 0x01,
    ImuOff = 0x02,
    Display3D = 0x06,   // side-by-side 3D: each eye shows one half of the input
    Display2D = 0x07,
    LuminanceUp = 0x55,
    LuminanceDown = 0x56,
};

constexpr bool isAllowedCommand(uint8_t c)
{
    switch (c) {
    case 0x00: case 0x01: case 0x02: case 0x06: case 0x07: case 0x55: case 0x56:
        return true;
    default:
        return false;
    }
}

// Byte 8 of an ack frame: 0x00 for the device info reply, the command id for a command
// ack, or one of these for unsolicited notifications.
constexpr uint8_t kNotifySleep = 0x41;
constexpr uint8_t kNotifyWake = 0x42;

inline float readF32(const uint8_t* b, size_t off)
{
    float f;
    std::memcpy(&f, b + off, 4);
    return f;
}

inline uint32_t readU32(const uint8_t* b, size_t off)
{
    uint32_t v;
    std::memcpy(&v, b + off, 4);
    return v;
}

// Raw IMU axes; see sensorToHead() in daemon/fusion.h for how they map to the head.
struct ImuSample {
    float acc[3];       // m/s^2 (specific force: reads +9.81 on the up axis at rest)
    float gyroDps[3];   // deg/s
    float temperature;  // deg C
    uint32_t tick;      // device clock, 100 us units
    float psensor;      // proximity sensor
    float lsensor;      // light sensor
};

inline bool parseImu(const uint8_t* b, size_t n, ImuSample& s)
{
    if (n < 56 || b[0] != kMagicGlassesToHost || b[1] != kTypeImu)
        return false;
    for (int i = 0; i < 3; i++) {
        s.acc[i] = readF32(b, 4 + 4 * i);
        s.gyroDps[i] = readF32(b, 16 + 4 * i);
    }
    s.temperature = readF32(b, 28);
    s.tick = readU32(b, 40);
    s.psensor = readF32(b, 44);
    s.lsensor = readF32(b, 48);
    return true;
}

// XrHidDeviceInfo from the SDK headers.
struct DeviceInfo {
    std::string cpuId;
    std::string firmwareDate;
    uint8_t boardId = 0;
    uint8_t sensorOn = 0;
    uint8_t glassesFps = 0;
    uint8_t luminance = 0;
    uint8_t maxLuminance = 0;
    uint8_t volume = 0;
    uint8_t maxVolume = 0;
    uint8_t sideBySide = 0;
    uint8_t audioMode = 0;
    uint8_t dpStatus = 0;
};

inline bool parseDeviceInfo(const uint8_t* b, size_t n, DeviceInfo& info)
{
    if (n < kFrameSize || b[0] != kMagicGlassesToHost || b[1] != kTypeAck || b[8] != 0x00)
        return false;
    static const char* hex = "0123456789abcdef";
    info.cpuId.clear();
    for (int i = 9; i < 21; i++) {
        info.cpuId += hex[b[i] >> 4];
        info.cpuId += hex[b[i] & 15];
    }
    const char* date = reinterpret_cast<const char*>(b + 24);
    info.firmwareDate.assign(date, strnlen(date, 12));
    info.boardId = b[21];
    info.sensorOn = b[22];
    info.glassesFps = b[40];
    info.luminance = b[41];
    info.volume = b[42];
    info.sideBySide = b[43];
    info.audioMode = b[45];
    info.dpStatus = b[46];
    info.maxLuminance = b[60];
    info.maxVolume = b[61];
    return true;
}

} // namespace rayneo
