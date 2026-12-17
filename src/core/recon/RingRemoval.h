#pragma once

#include "core/config/AppConfig.h"

#include <cuda_runtime_api.h>
#include <cstddef>
#include <vector>

namespace ct::ring
{
// Eight angular sectors with at least four measurements each.
inline constexpr int sectors = 8;
inline constexpr int minimumAngles = 4 * sectors;

struct Range
{
    int first; // zero-based logical projection in the sinogram
    int count;
    int flatGroup; // -1 for an acquisition without flat correction

    bool eligible() const { return count >= minimumAngles; }
};

// The list is populated by the same code that actually applies each flat.
std::vector<Range> flatRanges(const std::vector<int>& flatByAngle);

// Operates on the current [z,angle,x] log sinograms in place, before detector
// extension. Scratch is borrowed from the later FBP stage (sizes in floats).
void correct(const StripeConfig& config, const std::vector<Range>& ranges,
    float corShift, float* sinograms, int zCount, int angleCount, int width,
    float* scratch, size_t scratchSize, cudaStream_t stream);
} // namespace ct::ring
