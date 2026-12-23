#pragma once

#include <algorithm>
#include <QDir>
#include <QStandardPaths>
#include <QString>

namespace ct::camera
{
// BL13HB C13440-20CU at 1x1 binning. Reject any different sensor at open.
constexpr int extent = 2048;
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

// Below 3 ms, slow scan cannot honor the requested exposure. Use the
// camera's internal master pulse to limit USB traffic in standard readout.
inline bool needsMasterPulse(double exposureMs) { return exposureMs < 3.0; }
inline QString readoutMode(double exposureMs)
{
    return needsMasterPulse(exposureMs) ? "DCAM MONO16 standard" : "DCAM MONO16 slow scan";
}
inline QString triggerMode(double exposureMs)
{
    return needsMasterPulse(exposureMs) ? "master_pulse_33334us" : "internal_timed";
}

inline QString defaultDirectory()
{
    auto path = QStandardPaths::writableLocation(QStandardPaths::PicturesLocation);
    return QDir(path.isEmpty() ? QDir::homePath() : path).filePath("XStream/BL13HB");
}
} // namespace ct::camera
