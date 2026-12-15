#pragma once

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
};

struct Registration
{
    QVector<Correction> corrections;
    QJsonObject report;
    QString warning;
};

Registration registerTiles(const QVector<DiskTile> &tiles, int width, double radius,
                           const std::atomic_bool &stop, const MosaicLog &log);
} // namespace ct::mosaic
