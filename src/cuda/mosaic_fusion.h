#pragma once

#include <cuda_runtime_api.h>

namespace ct::cuda_mosaic
{
// POD passed by value. Source pointers refer to immutable slices in the device
// LRU and are valid until this tile's kernel has completed on the same stream.
constexpr int maxPlanes = 128;
struct Tile {
    const float *planes[maxPlanes];
    const float *mask;
    double m[9], center[3], coefficient[6];
    double axial, radiusSquared, fraction;
    int x,y,columns,rows,width,height,first,last,stride;
    bool volume,correct;
};
cudaError_t accumulate(const Tile &tile,float *sum,float *weights,int *error,cudaStream_t stream);
cudaError_t normalize(float *sum,const float *weights,int length,cudaStream_t stream);
} // namespace ct::cuda_mosaic
