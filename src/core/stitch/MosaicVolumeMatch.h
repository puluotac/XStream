#pragma once

#include "core/stitch/MosaicGraph.h"
#include <QJsonArray>

namespace ct::mosaic::volume
{
using Vec = cv::Vec3d;
using Mat = cv::Matx33d;
constexpr double minNcc = .16;

struct Tie
{
    Vec a, b; // Pixel coordinates relative to the two volume centers.
    double score;
    int sample;
};

struct Edge
{
    int i=0, j=0;
    QString axis;
    std::vector<Tie> points;
    QJsonArray planes;
    int candidates=0;
    QString rejected;
};

void match(Edge &edge, const DiskTile &a, const DiskTile &b, int width,
           double radius, const std::atomic_bool &stop,const Matching &opts);
} // namespace ct::mosaic::volume
