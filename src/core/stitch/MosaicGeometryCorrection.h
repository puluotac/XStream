#pragma once

#include <opencv2/core.hpp>
#include <algorithm>
#include <cmath>

namespace ct::mosaic
{
// A common correction in the local reconstructed coordinates of every tile.
// XY magnification varies with detector row and radius. Z has a bounded
// quadratic row correction and radial curvature. Coefficients are in pixels.
struct GeometryCorrection
{
    cv::Vec<double, 6> coefficients{};
    double xyRadius = 1.;
    double zRadius = 1.;

    bool active() const { return cv::norm(coefficients) > 0.; }

    cv::Matx<double, 3, 6> jacobian(cv::Vec3d point) const
    {
        const double x = point[0] / xyRadius;
        const double y = point[1] / xyRadius;
        const double z = point[2] / zRadius;
        const double r2 = x * x + y * y;
        return {x*z, x*z*z, 0., 0., x*r2, 0.,
                y*z, y*z*z, 0., 0., y*r2, 0.,
                0., 0., z*z, r2, 0., z*r2};
    }

    cv::Vec3d offset(cv::Vec3d point) const
    {
        const double x = point[0] / xyRadius;
        const double y = point[1] / xyRadius;
        const double z = point[2] / zRadius;
        const double r2 = x * x + y * y;
        const auto &a = coefficients;
        const double xy = (a[0] + a[1] * z) * z + a[4] * r2;
        return {x * xy, y * xy, a[2] * z * z + (a[3] + a[5] * z) * r2};
    }

    cv::Vec3d apply(cv::Vec3d point) const { return point + offset(point); }

    cv::Vec3d inverse(cv::Vec3d corrected) const
    {
        // The derivative bounds below keep this a contraction throughout the
        // trusted cylinder. Four steps leave a negligible subpixel residual.
        auto point = corrected;
        for (int i = 0; i < 4; ++i) point = corrected - offset(point);
        return point;
    }

    double xyScaleChange(double radius) const
    {
        const double r = radius / xyRadius;
        return (std::abs(coefficients[0]) + std::abs(coefficients[1])
                + std::abs(coefficients[4]) * r * r) / xyRadius;
    }

    double zDisplacement(double radius) const
    {
        const double r = radius / xyRadius;
        return std::abs(coefficients[2]) +
            (std::abs(coefficients[3]) + std::abs(coefficients[5])) * r * r;
    }

    cv::Vec2d zOffsetRange(double low, double high, double radius) const
    {
        // low/high are in centered output coordinates after the affine
        // inverse. Allow for the full axial correction when bounding local Z.
        const auto &a = coefficients;
        const double bound = zDisplacement(radius) + .01;
        const double z0 = std::clamp((low - bound) / zRadius, -1.01, 1.01);
        const double z1 = std::clamp((high + bound) / zRadius, -1.01, 1.01);
        const double squareMin = z0 * z1 <= 0. ? 0. : std::min(z0*z0, z1*z1);
        const double squareMax = std::max(z0*z0, z1*z1);
        const double r2 = std::pow(radius / xyRadius, 2.);
        return {std::min(a[2]*squareMin, a[2]*squareMax)
                    + r2 * std::min({0., a[3]+a[5]*z0, a[3]+a[5]*z1}) - .01,
                std::max(a[2]*squareMin, a[2]*squareMax)
                    + r2 * std::max({0., a[3]+a[5]*z0, a[3]+a[5]*z1}) + .01};
    }

    bool plausible() const
    {
        const auto &a = coefficients;
        const double xyGradient =
            (std::abs(a[0]) + std::abs(a[1]) + 4.*std::abs(a[4])) / xyRadius
             + (std::abs(a[0]) + 2.*std::abs(a[1])) / zRadius;
        const double zGradient = (2.*std::abs(a[2]) + std::abs(a[5])) / zRadius
            + 3.*(std::abs(a[3]) + std::abs(a[5])) / xyRadius;
        return xyScaleChange(xyRadius) <= .012 && zDisplacement(xyRadius) <= .012*zRadius
            && xyGradient <= .05 && zGradient <= .05;
    }
};
} // namespace ct::mosaic
