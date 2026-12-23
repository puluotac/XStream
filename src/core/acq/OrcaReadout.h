#pragma once

#include <QJsonObject>
#include <QString>
#include <algorithm>
#include <cmath>

namespace ct::orca
{
// C13440-20CU manual v1.9, sections 11-1 and 11-7. The sensor scans
// in pairs of rows from the centre out. USB cadence is a separate limit.
constexpr int extent = 2048;
constexpr int targetPeriodUs = 33334;
constexpr int pulseMarginUs = 100;

struct Plan
{
    bool standard = false;
    bool pulse = false;

    QString readoutName() const
    {
        return standard ? QStringLiteral("DCAM MONO16 standard") : QStringLiteral("DCAM MONO16 slow scan");
    }
    QString triggerName() const
    {
        return pulse ? QStringLiteral("master_pulse_adaptive_30_v1") : QStringLiteral("internal_timed");
    }
};

inline Plan plan(double exposureMs, int width, int height)
{
    // Full field uses fast rows even when the requested exposure would
    // allow slow scan. Long exposures already limit USB traffic. Retain
    // the established slow/short-exposure behaviour for cropped regions.
    if (width == extent && height == extent)
        return { true, exposureMs < targetPeriodUs / 1000.0 };
    return { exposureMs < 3.0, exposureMs < 3.0 };
}

// Round up from the live DCAM minimum, not from requested exposure alone.
// E.g. 24 ms at full field requires about 34.125 ms between edge triggers.
inline int pulseIntervalUs(double minimumSeconds)
{
    if (!std::isfinite(minimumSeconds) || minimumSeconds <= 0.0
        || minimumSeconds > (10000000 - pulseMarginUs) / 1e6)
        return 0;
    return std::max(targetPeriodUs, int(std::ceil(minimumSeconds * 1e6)) + pulseMarginUs);
}

inline bool validPulsePeriod(qint64 elapsedNs, int periodUs)
{
    // Timestamp quantisation and the sensor line grid can move an edge
    // by a few microseconds. A skipped trigger can leave stamps contiguous.
    return periodUs > 0 && std::abs(elapsedNs / 1000.0 - periodUs) <= pulseMarginUs;
}

inline int rowDistance(int y)
{
    return y < extent / 2 ? extent / 2 - 1 - y : y - extent / 2;
}

inline int rowIntervals(int y, int height)
{
    if (y < 0 || y >= extent || height <= 0 || height > extent - y) return -1;
    const int first = rowDistance(y);
    const int last = rowDistance(y + height - 1);
    const int nearest = y < extent / 2 && y + height > extent / 2 ? 0 : std::min(first, last);
    return std::max(first, last) - nearest;
}

struct Readout
{
    double lineUs = 0.0;
    double readoutMs = 0.0;
    double minTriggerMs = 0.0;
    int pulseUs = 0;

    double estimatedRowSpanMs(int y, int height) const
    {
        return rowIntervals(y, height) * lineUs / 1000.0;
    }
    bool matches(Plan expected) const
    {
        const double nominalLineUs = expected.standard ? 9.74436 : 32.4812;
        return std::isfinite(lineUs) && std::abs(lineUs - nominalLineUs) < 0.05
            && std::isfinite(readoutMs) && readoutMs > 0.0
            && std::isfinite(minTriggerMs) && minTriggerMs > 0.0
            && (expected.pulse ? pulseUs >= targetPeriodUs && pulseUs >= minTriggerMs * 1000.0
                                 && pulseUs <= 10000000 : pulseUs == 0);
    }
    QJsonObject toJson() const
    {
        return { { "LINE_INTERVAL_US", lineUs }, { "DCAM_READOUT_MS", readoutMs },
                 { "MIN_TRIGGER_INTERVAL_MS", minTriggerMs }, { "MASTER_PULSE_US", pulseUs } };
    }
    static Readout fromJson(const QJsonObject& object)
    {
        return { object["LINE_INTERVAL_US"].toDouble(), object["DCAM_READOUT_MS"].toDouble(),
                 object["MIN_TRIGGER_INTERVAL_MS"].toDouble(), object["MASTER_PULSE_US"].toInt() };
    }
};
} // namespace ct::orca
