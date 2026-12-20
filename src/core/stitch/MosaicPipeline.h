#pragma once
#include "core/stitch/MosaicFusion.h"

namespace ct::mosaic
{
// Performance options do not change the acquisition manifest or the geometric
// model. UI jobs use adaptive limits. CLI overrides are for reproducible tests.
bool validTuningOption(const QString &key,const QJsonValue &value);

struct FusionJob {
    const QVector<DiskTile> &tiles;
    const QVector<Placement> &placements;
    int width, height, outWidth, outHeight, first, count;
    cv::Vec3d origin;
    double radius, feather, overlap;
    GeometryCorrection geometry;
    QString output;
    QJsonObject options;
    QVector<int> pending; // Local zero-based output indices. Empty means the entire interval.
};

// Save and progress callbacks run on the caller's thread, in Z order, after
// committing the complete TIFF. Reader and resampler never mutate the report.
void fuseToDisk(const FusionJob &job,const std::atomic_bool &stop,const MosaicLog &log,
                QJsonObject &report,const std::function<void(int)> &checkpoint);
} // namespace ct::mosaic
