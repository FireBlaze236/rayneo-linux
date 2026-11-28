// Head pose shared memory, written by rayneod at the IMU rate and read by any number of
// clients (rayneo-screen, rayneoctl watch). A seqlock keeps readers lock-free: the writer
// makes `seq` odd while it updates the block; readers retry if `seq` was odd or changed.
//
// Axes (all quaternions and vectors): X right, Y up, Z backwards (OpenGL / OpenXR camera).
// qWorld:    head -> world, world Y is true up, world yaw is arbitrary.
// qRelative: head -> display frame, the frame set by the last recenter (yaw and pitch of
//            where you looked, roll kept level with gravity). Identity = looking at the
//            recentered direction.
#pragma once

#include <atomic>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <string>

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

namespace rayneo {

constexpr uint32_t kPoseMagic = 0x53504e52; // "RNPS"
constexpr uint32_t kPoseVersion = 1;

// PoseData::flags
constexpr uint32_t kPoseDeviceConnected = 1u << 0;
constexpr uint32_t kPoseImuStreaming = 1u << 1;
constexpr uint32_t kPoseBiasCalibrated = 1u << 2;
constexpr uint32_t kPoseSideBySide = 1u << 3;

struct PoseData {
    uint32_t flags;
    uint32_t sampleCount;
    uint64_t timestampNs;     // CLOCK_MONOTONIC host time the sample was received
    float qRelative[4];       // x y z w
    float qWorld[4];          // x y z w
    float angularVelocity[3]; // rad/s, head frame, bias corrected
    float acceleration[3];    // m/s^2, head frame
    float imuRateHz;
    float temperatureC;
    uint32_t recenterCount;   // increments on every recenter
    uint32_t reserved[9];
};

struct PoseBlock {
    uint32_t magic;
    uint32_t version;
    std::atomic<uint32_t> seq;
    uint32_t pad;
    PoseData data;
};

static_assert(std::atomic<uint32_t>::is_always_lock_free);

inline std::string runtimeDir()
{
    if (const char* d = std::getenv("XDG_RUNTIME_DIR"); d && *d)
        return d;
    return "/run/user/" + std::to_string(getuid());
}

inline std::string posePath() { return runtimeDir() + "/rayneo-pose"; }
inline std::string controlSocketPath() { return runtimeDir() + "/rayneo.sock"; }        // rayneod
inline std::string screenSocketPath() { return runtimeDir() + "/rayneo-screen.sock"; }  // rayneo-screen

class PoseWriter {
public:
    bool open()
    {
        const std::string path = posePath();
        int fd = ::open(path.c_str(), O_RDWR | O_CREAT | O_CLOEXEC, 0600);
        if (fd < 0)
            return false;
        if (ftruncate(fd, sizeof(PoseBlock)) != 0) {
            ::close(fd);
            return false;
        }
        void* p = mmap(nullptr, sizeof(PoseBlock), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        ::close(fd);
        if (p == MAP_FAILED)
            return false;
        block_ = static_cast<PoseBlock*>(p);
        block_->seq.store(0, std::memory_order_relaxed);
        std::memset(&block_->data, 0, sizeof(PoseData));
        block_->version = kPoseVersion;
        std::atomic_thread_fence(std::memory_order_release);
        block_->magic = kPoseMagic;
        return true;
    }

    void write(const PoseData& d)
    {
        if (!block_)
            return;
        uint32_t s = block_->seq.load(std::memory_order_relaxed);
        block_->seq.store(s + 1, std::memory_order_relaxed);
        std::atomic_thread_fence(std::memory_order_release);
        std::memcpy(&block_->data, &d, sizeof(PoseData));
        block_->seq.store(s + 2, std::memory_order_release);
    }

    void close()
    {
        if (block_) {
            munmap(block_, sizeof(PoseBlock));
            block_ = nullptr;
            ::unlink(posePath().c_str());
        }
    }

    ~PoseWriter() { close(); }

private:
    PoseBlock* block_ = nullptr;
};

class PoseReader {
public:
    bool open()
    {
        if (block_)
            return true;
        int fd = ::open(posePath().c_str(), O_RDONLY | O_CLOEXEC);
        if (fd < 0)
            return false;
        struct stat st {};
        if (fstat(fd, &st) != 0 || st.st_size < static_cast<off_t>(sizeof(PoseBlock))) {
            ::close(fd);
            return false;
        }
        void* p = mmap(nullptr, sizeof(PoseBlock), PROT_READ, MAP_SHARED, fd, 0);
        ::close(fd);
        if (p == MAP_FAILED)
            return false;
        block_ = static_cast<PoseBlock*>(p);
        if (block_->magic != kPoseMagic || block_->version != kPoseVersion) {
            close();
            return false;
        }
        return true;
    }

    // Returns false if no consistent snapshot could be taken (writer gone or busy).
    bool read(PoseData& out) const
    {
        if (!block_)
            return false;
        for (int attempt = 0; attempt < 64; attempt++) {
            uint32_t s1 = block_->seq.load(std::memory_order_acquire);
            if (s1 & 1u)
                continue;
            std::memcpy(&out, &block_->data, sizeof(PoseData));
            std::atomic_thread_fence(std::memory_order_acquire);
            if (block_->seq.load(std::memory_order_relaxed) == s1)
                return true;
        }
        return false;
    }

    void close()
    {
        if (block_) {
            munmap(block_, sizeof(PoseBlock));
            block_ = nullptr;
        }
    }

    ~PoseReader() { close(); }

private:
    PoseBlock* block_ = nullptr;
};

} // namespace rayneo
