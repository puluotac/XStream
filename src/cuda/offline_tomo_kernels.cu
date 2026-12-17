#include "cuda/offline_tomo_kernels.h"

#include <cuda_runtime.h>

#include <cmath>
#include <cstdint>

namespace
{

__global__ void ringProfileMeansKernel(const float* __restrict__ sino, float* __restrict__ means,
    int angleCount, int width, int first, int count, int sectors)
{
    const int x = blockIdx.x * blockDim.x + threadIdx.x;
    if (x >= width) return;
    const int sector = blockIdx.y;
    const int z = blockIdx.z;
    const int extra = count % sectors;
    const int start = first + sector * (count / sectors) + min(sector, extra);
    const int length = count / sectors + (sector < extra);
    const float* in = sino + (static_cast<size_t>(z) * angleCount + start) * width + x;
    // With Paganin the residual bias can be < 1e-4 on top of a much larger DC.
    double sum = 0.0;
    for (int a = 0; a < length; ++a)
        sum += in[static_cast<size_t>(a) * width];
    means[(static_cast<size_t>(z) * sectors + sector) * width + x] = static_cast<float>(sum / length);
}

__global__ void subtractRingBiasKernel(float* __restrict__ sino, const float* __restrict__ bias,
    int angleCount, int width, int first, int count)
{
    const int x = blockIdx.x * blockDim.x + threadIdx.x;
    if (x >= width) return;
    const size_t z = blockIdx.z;
    const float delta = bias[z * width + x];
    for (int a = blockIdx.y; a < count; a += gridDim.y)
        sino[(z * angleCount + first + a) * width + x] -= delta;
}

__global__ void offlineFbpBackprojectionKernel(
    const float* __restrict__ sino,
    const float2* __restrict__ geom,
    int angleCount,
    int detectorWidth,
    int volW,
    int zChunkHeight,
    float corShift,
    float* __restrict__ vol)
{
    const int x = blockIdx.x * blockDim.x + threadIdx.x;
    const int y = blockIdx.y * blockDim.y + threadIdx.y;
    const int z = blockIdx.z * blockDim.z + threadIdx.z;
    if (x >= volW || y >= volW || z >= zChunkHeight)
    {
        return;
    }

    const float cx = static_cast<float>(x) - static_cast<float>(volW - 1) * 0.5f;
    const float cy = static_cast<float>(y) - static_cast<float>(volW - 1) * 0.5f;
    const float detOffset = static_cast<float>(detectorWidth - 1) * 0.5f;
    const float* sinoZ = sino + static_cast<size_t>(z) * angleCount * detectorWidth;

    float sum = 0.0f;
    for (int a = 0; a < angleCount; ++a)
    {
        const float2 g = geom[a];
        // Keep the sine term first, as in the previous raster convention.
        // Exchanging operands changes FMA rounding near a detector boundary.
        const float u = cy * g.y + cx * g.x + corShift + detOffset;
        const int u0 = static_cast<int>(floorf(u));
        if (u0 >= 0 && u0 < detectorWidth - 1)
        {
            const float* row = sinoZ + static_cast<size_t>(a) * detectorWidth;
            sum += row[u0] + (u - static_cast<float>(u0)) * (row[u0 + 1] - row[u0]);
        }
    }

    vol[(static_cast<size_t>(z) * volW + y) * volW + x] = sum;
}

__global__ void convertFloatVolumeToUint16Kernel(
    const float* __restrict__ src,
    uint16_t* __restrict__ dst,
    size_t voxelCount,
    float vmin,
    float invRange)
{
    const size_t index = static_cast<size_t>(blockIdx.x) * blockDim.x + threadIdx.x;
    if (index >= voxelCount)
    {
        return;
    }

    const float value = src[index];
    if (!isfinite(value) || value <= vmin)
    {
        dst[index] = 0;
        return;
    }
    const float normalized = (value - vmin) * invRange;
    if (normalized >= 1.0f)
    {
        dst[index] = 65535;
        return;
    }
    dst[index] = static_cast<uint16_t>(normalized * 65535.0f + 0.5f);
}

} // namespace

namespace ct
{

void launchRingProfileMeans(const float* sino, float* means, int zCount, int angleCount,
    int width, int first, int count, int sectors, cudaStream_t stream)
{
    const dim3 grid((width + 127) / 128, sectors, zCount);
    ringProfileMeansKernel<<<grid, 128, 0, stream>>>(sino, means, angleCount, width, first, count, sectors);
}

void launchSubtractRingBias(float* sino, const float* bias, int zCount, int angleCount,
    int width, int first, int count, cudaStream_t stream)
{
    const dim3 grid((width + 255) / 256, count < 4096 ? count : 4096, zCount);
    subtractRingBiasKernel<<<grid, 256, 0, stream>>>(sino, bias, angleCount, width, first, count);
}

void launchOfflineFbpBackprojection(const float* sinoSpatial, const float2* geom,
    int angleCount, int detectorWidth, int volW, int zChunkHeight, float corShift, float* outVolume,
    cudaStream_t stream)
{
    const dim3 block(16, 8, 2);
    const dim3 grid((volW + block.x - 1) / block.x,
        (volW + block.y - 1) / block.y,
        (zChunkHeight + block.z - 1) / block.z);
    offlineFbpBackprojectionKernel<<<grid, block, 0, stream>>>(
        sinoSpatial, geom, angleCount, detectorWidth, volW, zChunkHeight, corShift, outVolume);
}

void launchConvertFloatVolumeToUint16(const float* src, uint16_t* dst,
    size_t voxelCount, float vmin, float vmax, cudaStream_t stream)
{
    const int block = 256;
    const float range = fmaxf(vmax - vmin, 1.0e-6f);
    const float invRange = 1.0f / range;
    const dim3 grid(static_cast<unsigned int>((voxelCount + block - 1) / block));
    convertFloatVolumeToUint16Kernel<<<grid, block, 0, stream>>>(src, dst, voxelCount, vmin, invRange);
}

} // namespace ct
