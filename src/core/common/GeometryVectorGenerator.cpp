#include "core/common/GeometryVectorGenerator.h"

#include "core/common/SliceGeometry.h"

namespace ct
{

std::vector<double> GeometryVectorGenerator::createParallel3dVectors(const GeometryConfig& geometry)
{
    std::vector<double> vectors(static_cast<size_t>(geometry.totalAngles) * 12, 0.0);

    for (int i = 0; i < geometry.totalAngles; ++i)
    {
        const auto [ux, uy] = sliceGeometry::detectorDirection(i, geometry.totalAngles, geometry.angleOffsetDeg);
        const double rx = uy;
        const double ry = -ux;

        const size_t base = static_cast<size_t>(i) * 12;
        vectors[base + 0] = rx;
        vectors[base + 1] = ry;
        vectors[base + 2] = 0.0;
        vectors[base + 3] = static_cast<double>(geometry.corShift) * ux;
        vectors[base + 4] = static_cast<double>(geometry.corShift) * uy;
        vectors[base + 5] = 0.0;
        vectors[base + 6] = ux;
        vectors[base + 7] = uy;
        vectors[base + 8] = 0.0;
        vectors[base + 9] = 0.0;
        vectors[base + 10] = 0.0;
        vectors[base + 11] = 1.0;
    }

    return vectors;
}

} // namespace ct
