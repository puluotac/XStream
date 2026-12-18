#pragma once
#include "core/stitch/MosaicPipeline.h"
#include <memory>

namespace ct::mosaic
{
// Owned by the compute thread. All batches in an output block accumulate on
// the same CUDA stream, in the same order as the CPU path.
class GpuFuser
{
public:
    GpuFuser(const FusionJob &job,const Fuser &cpu,int rows);
    ~GpuFuser();
    void begin(int rows);
    void accumulate(const Fuser::Batch &batch,const std::atomic_bool &stop);
    cv::Mat finish();
    QJsonObject stats() const;
private:
    struct State;
    std::unique_ptr<State> gpu_;
};
} // namespace ct::mosaic
