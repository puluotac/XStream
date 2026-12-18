#pragma once

#include "core/stitch/MosaicRegistration.h"
#include <list>
#include <map>
#include <memory>
#include <QThreadPool>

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
        qint64 reusedBuffers = 0;
        qint64 peakPlanes = 0;
    };

    Fuser(int width, int height, double radius, double feather, double overlap,
          const std::atomic_bool &stop, const GeometryCorrection &geometry = {},
          size_t cacheBytes = size_t(2)<<30, int readerCount = 4);
    void accumulate(const QVector<DiskTile> &tiles, const QVector<Placement> &placements,
                    const cv::Vec3d &outputOrigin, int rowStart, int planeIndex,
                    cv::Mat &sum, cv::Mat &weights);
    void normalize(cv::Mat &sum, const cv::Mat &weights) const;
    ReadStats readStats() const { return readStats_; } // After the reader joins.
    const cv::Mat &mask() const { return mask_; }
    double axialFeather() const { return axialFeather_; }
    // Only the reader mutates the LRU. A queued slab retains its own immutable
    // references, including when a subsequent read evicts one of its planes.
    struct Slab
    {
        int tileIndex;
        int first = 0, last = -1;
        cv::Rect roi;
        cv::Vec3d center;
        double relativeZ = 0, localZ = 0;
        bool volume = false;
        std::vector<std::shared_ptr<const cv::Mat>> planes;
    };
    using Batch = std::vector<Slab>;
    using Consumer = std::function<void(Batch, bool)>;
    void prepare(const QVector<DiskTile> &tiles, const QVector<Placement> &placements,
                 const cv::Vec3d &origin, int rowStart, int planeIndex, cv::Size size,
                 size_t batchPlanes, const Consumer &consume);
    void blend(const QVector<Placement> &placements, const Batch &batch,
               cv::Mat &sum, cv::Mat &weights) const;
    // Replay one unpublished block after a mid-block device failure. This
    // reader is independent of the producer's cache and holds one slab.
    qint64 replay(const QVector<DiskTile> &tiles,const QVector<Placement> &placements,
                  const cv::Vec3d &origin,int rowStart,int planeIndex,
                  cv::Mat &sum,cv::Mat &weights) const;
    void trim(size_t bytes);

private:
    using SliceKey = std::pair<int, int>;
    struct CachedSlice { SliceKey key; std::shared_ptr<cv::Mat> plane; bool prefetched; };
    Slab sourceSlab(int tileIndex, const Placement &pose, const cv::Vec3d &outputOrigin,
                    int rowStart, int planeIndex, cv::Size outputSize) const;
    void prefetch(const QVector<DiskTile> &tiles, const std::vector<Slab> &batch);
    cv::Mat evictOldest();
    void cache(SliceKey key, cv::Mat plane, bool prefetched);
    std::shared_ptr<const cv::Mat> slice(const DiskTile &tile, int tileIndex, int planeIndex);
    void addPlane(const Placement &pose, cv::Vec3d center, const cv::Rect &roi, double z,
                  const cv::Mat &plane, cv::Mat &sum, cv::Mat &weights) const;
    void addVolume(const Placement &pose, const Slab &slab, cv::Mat &sum, cv::Mat &weights) const;
    float axialWeight(double z) const;

    int width_,height_;
    double halfWidth_,halfHeight_,axialFeather_,radius_;
    cv::Mat mask_;
    const std::atomic_bool &stop_;
    GeometryCorrection geometry_;
    std::list<CachedSlice> recent_;
    std::map<SliceKey,std::list<CachedSlice>::iterator> cache_;
    size_t cacheLimit_;
    QThreadPool readers_;
    ReadStats readStats_;
};
} // namespace ct::mosaic
