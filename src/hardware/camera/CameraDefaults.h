#pragma once

#include "core/acq/OrcaReadout.h"
#include <algorithm>
#include <QDir>
#include <QStandardPaths>
#include <QString>

namespace ct::camera
{
// BL13HB C13440-20CU at 1x1 binning. Reject any different sensor at open.
constexpr int extent = orca::extent;
constexpr int step = 4;
constexpr int maxOffset = extent - step;

inline int offset(int value)
{
    return std::clamp(value, 0, maxOffset) / step * step;
}

inline int size(int value, int origin)
{
    return std::clamp(value, step, extent - offset(origin)) / step * step;
}

inline QString defaultDirectory()
{
    auto path = QStandardPaths::writableLocation(QStandardPaths::PicturesLocation);
    return QDir(path.isEmpty() ? QDir::homePath() : path).filePath("XStream/BL13HB");
}
} // namespace ct::camera
