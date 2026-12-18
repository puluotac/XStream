#pragma once

#include <atomic>
#include <mutex>

namespace ct
{
// Within the workstation process, give CT reconstruction precedence over
// optional GPU fusion. The fusion worker yields at a batch boundary.
struct GpuWorkPriority
{
    std::atomic_uint foregroundRequests{0};
    std::mutex device;
};

inline GpuWorkPriority &gpuWorkPriority()
{
    static GpuWorkPriority priority;
    return priority;
}

class ForegroundGpuWork
{
public:
    ForegroundGpuWork()
    {
        auto &priority=gpuWorkPriority();
        ++priority.foregroundRequests;
        try {
            priority.device.lock();
        } catch (...) {
            --priority.foregroundRequests;
            throw;
        }
    }
    ~ForegroundGpuWork()
    {
        auto &priority=gpuWorkPriority();
        priority.device.unlock();
        --priority.foregroundRequests;
    }
    ForegroundGpuWork(const ForegroundGpuWork &)=delete;
    ForegroundGpuWork &operator=(const ForegroundGpuWork &)=delete;
};
} // namespace ct
