#pragma once

#include <cuda_runtime_api.h>
#include <cstddef>
#include <cstdint>

namespace ct
{

// [z, angle, detector] -> [z, sector, detector]. The first count % sectors
// sectors contain one extra angle. Correction uses the same unpadded layout.
void launchRingProfileMeans(const float* sino, float* means, int zCount, int angleCount,
    int width, int first, int count, int sectors, cudaStream_t stream);
void launchSubtractRingBias(float* sino, const float* bias, int zCount, int angleCount,
    int width, int first, int count, cudaStream_t stream);

void launchOfflineFbpBackprojection(const float* sinoSpatial, const float2* geom,
    int angleCount, int detectorWidth, int volW, int zChunkHeight, float corShift, float* outVolume,
    cudaStream_t stream);

void launchConvertFloatVolumeToUint16(const float* src, uint16_t* dst,
    size_t voxelCount, float vmin, float vmax, cudaStream_t stream);

} // namespace ct
