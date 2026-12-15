#pragma once
#include "core/stitch/MosaicGeometryCorrection.h"

#include "core/stitch/Mosaic.h"
#include <QStringList>

namespace ct::mosaic
{
struct DiskTile
{
    QString directory;
    QStringList files;
    cv::Vec3d origin;
    int ix = 0, iy = 0, iz = 0;
};

struct Correction
{
    // Add this translation to the measured centre, then rotate the
    // centre-relative pixel vector. Positive angles turn right on screen.
    cv::Point2d translation{};
    double radians = 0;
    double zShift = 0;
    // Center-relative transform used for a volume fit. For a planar fit
    // the existing translation/radians representation is retained.
    cv::Matx33d linear = cv::Matx33d::eye();
};

struct Registration
{
    QVector<Correction> corrections;
    QJsonObject report;
    QString warning;
    bool volumetric = false;
    GeometryCorrection geometry;
};

Registration registerTiles(const QVector<DiskTile> &tiles, int width, double radius,
                           const std::atomic_bool &stop, const MosaicLog &log);
Registration registerVolumes(const QVector<DiskTile> &tiles, int width, double radius,
                             const QString &model, const std::atomic_bool &stop, const MosaicLog &log);
} // namespace ct::mosaic
