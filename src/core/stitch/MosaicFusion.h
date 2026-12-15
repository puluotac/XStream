#pragma once

#include "core/stitch/MosaicRegistration.h"
#include <list>
#include <map>

namespace ct::mosaic
{
struct Placement
{
    cv::Vec3d center;
    cv::Matx33d linear, inverse;
    // Conservative half widths of the transformed cylinder support.
    cv::Vec3d extent;
};

Placement placement(const DiskTile &tile, const Correction &correction,
                    int width, int height, bool volumetric, const GeometryCorrection &geometry = {});
cv::Vec2d axialRange(const Placement &pose, int height, double radius,
                     const GeometryCorrection &geometry);

class Fuser
{
public:
    struct ReadStats
    {
        qint64 slices = 0;
        qint64 cacheHits = 0;
        qint64 parallelReads = 0;
        qint64 nanoseconds = 0;
    };

    Fuser(int width, int height, double radius, double feather, double overlap,
          const std::atomic_bool &stop, const GeometryCorrection &geometry = {});
    void accumulate(const QVector<DiskTile> &tiles, const QVector<Placement> &placements,
                    const cv::Vec3d &outputOrigin, int rowStart, int planeIndex,
                    cv::Mat &sum, cv::Mat &weights);
    void normalize(cv::Mat &sum, const cv::Mat &weights) const;
    ReadStats readStats() const { return readStats_; }

private:
    using SliceKey = std::pair<int, int>;
    struct CachedSlice { SliceKey key; cv::Mat plane; bool prefetched; };
    struct Slab
    {
        int tileIndex;
        int first = 0, last = -1;
        cv::Rect roi;
        cv::Vec3d center;
        double relativeZ = 0, localZ = 0;
        bool volume = false;
    };

    Slab sourceSlab(int tileIndex, const Placement &pose, const cv::Vec3d &outputOrigin,
                    int rowStart, int planeIndex, cv::Size outputSize) const;
    void prefetch(const QVector<DiskTile> &tiles, const std::vector<Slab> &batch);
    void evictOldest();
    void cache(SliceKey key, cv::Mat plane, bool prefetched);
    cv::Mat slice(const DiskTile &tile, int tileIndex, int planeIndex);
    void addPlane(const Placement &pose, cv::Vec3d center, const cv::Rect &roi, double z,
                  const cv::Mat &plane, cv::Mat &sum, cv::Mat &weights) const;
    void addVolume(const DiskTile &tile, const Placement &pose, const Slab &slab,
                   cv::Mat &sum, cv::Mat &weights);
    float axialWeight(double z) const;

    int width_,height_;
    double halfWidth_,halfHeight_,axialFeather_,radius_;
    cv::Mat mask_;
    const std::atomic_bool &stop_;
    GeometryCorrection geometry_;
    std::list<CachedSlice> recent_;
    std::map<SliceKey,std::list<CachedSlice>::iterator> cache_;
    size_t cacheLimit_;
    ReadStats readStats_;
};
} // namespace ct::mosaic
