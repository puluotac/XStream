#pragma once

#include <cmath>

namespace ct::sliceGeometry
{
// Stored only on actual reconstruction outputs. Pre-versioned OfflineFBP
// slices had a different orientation and must not be mixed with these.
inline constexpr char coordinateSystem[] = "BL16U2_X0_X90_DETECTOR_ROW_V1";

// Columns increase to the right, rows downwards, and slice numbers follow
// detector rows. Both FBP paths use the detector U axis, not the ray axis.
struct DetectorDirection
{
    double x, y;
};

inline constexpr double pi = 3.14159265358979323846;

inline DetectorDirection detectorDirectionAtRadians(double angle)
{
    return {std::cos(angle), std::sin(angle)};
}

inline DetectorDirection detectorDirectionAtDegrees(double degrees)
{
    return detectorDirectionAtRadians(degrees * pi / 180.0);
}

inline DetectorDirection detectorDirection(int index, int count, double offsetDeg)
{
    return detectorDirectionAtRadians(index * (pi / count) + offsetDeg * pi / 180.0);
}

// BL16U2: +X0 at R=0 and +X90 at R=90 move a feature right. +Z moves
// it up. A tile's origin moves oppositely to a feature inside the tile.
inline constexpr int x0Placement = -1;
inline constexpr int x90Placement = -1;
inline constexpr int zPlacement = +1;
} // namespace ct::sliceGeometry
