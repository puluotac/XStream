#pragma once

#include <cuda_runtime_api.h>
#include <cstddef>
#include <cstdint>

namespace ct
{

void launchOfflineFbpBackprojection(const float* sinoSpatial, const float2* geom,
    int angleCount, int detectorWidth, int volW, int zChunkHeight, float corShift, float* outVolume,
    cudaStream_t stream);

void launchConvertFloatVolumeToUint16(const float* src, uint16_t* dst,
    size_t voxelCount, float vmin, float vmax, cudaStream_t stream);

} // namespace ct
