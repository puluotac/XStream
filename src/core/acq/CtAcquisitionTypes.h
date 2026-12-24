#pragma once

#include "core/config/AppConfig.h"
#include "hardware/camera/PvcamCameraWorker.h"

#include <QJsonArray>
#include <QJsonObject>
#include <QString>
#include <QVector>

#include <opencv2/core.hpp>

#include <memory>
#include <algorithm>

namespace ct
{

// Keep acquisition-side TIFF fan-out bounded so the camera readout and frame pool
// retain enough scheduling capacity across Step, Fly, 2D, and replay paths.
constexpr int kAcquisitionWriterThreadLimit = 16;
// Burst buffer for Step/Fly, shared by the acquisition and replay code.
// TimeSeries2D uses its own pool. The writer reserves space for in-flight frames.
constexpr int kCtFramePoolCapacity = 128;

enum class CtAcquisitionMode
{
    StepAndShoot,
    FlyScan,
    TimeSeries2D
};

struct CtAcquisitionSettings
{
    CtAcquisitionMode mode = CtAcquisitionMode::StepAndShoot;
    QString savePath;
    double beginningAngleDeg = 0.0;
    double logicalBeginningAngleDeg = 0.0;
    bool reverseAngle = false;
    int projectionCount = 1080;
    int flatGap = 0;
    double flatMoveDistanceUm = 0.0;
    int flatCount = 10;
    double flySpeedDegPerSec = 1.0;
    double flyLeadAngleDeg = 2.0;
    double flyFrameIntervalMs = 0.0;
    double flyScanTimeS = 0.0;
    int timeSeriesRawFrameStride = 1;
    double timeSeriesFrameIntervalMs = 0.0;
    double rawFramePeriodMs = 0.0;
    double rawFrameRateFps = 0.0;
    int rawFrameStride = 1;
    QString timingSource;
    bool autoCor = true;
    int padding = 4;
    QString tomoPrefix = QStringLiteral("Tomo_");
    QString flatPrefix = QStringLiteral("Flat_");
    QString timeSeriesPrefix = QStringLiteral("Frame_");
    QString extension = QStringLiteral("tiff");
    int tiffThreads = 16;
    PvcamCaptureSettings camera;
    AppConfig reconConfig;
    double rPulsePerDeg = 400.0;
    double yPulsePerUm = 0.2;
    int rAxis = 9;
    int yAxis = 20;
};

// acquiredCount is the number already saved; reverse files retain ascending-angle numbering.
inline double ctStepProjectionAngle(double logicalBegin, int count, int acquiredCount, bool reverse)
{
    const int n = std::max(1, count);
    const int index = reverse ? std::max(0, n - 1 - acquiredCount) : acquiredCount;
    return logicalBegin + index * (180.0 / n);
}

inline double ctFlyLeadStart(const CtAcquisitionSettings& s)
{
    return s.beginningAngleDeg - (s.reverseAngle ? -1.0 : 1.0) * s.flyLeadAngleDeg;
}
inline double ctFlySweepEnd(const CtAcquisitionSettings& s)
{
    return s.beginningAngleDeg + (s.reverseAngle ? -1.0 : 1.0) * (180.0 + s.flyLeadAngleDeg);
}

// Stream index includes the 180-degree reference. File index is always ascending angle.
struct CtFlyFrameAddress { bool reference; int fileIndex; };
inline CtFlyFrameAddress ctFlyFrameAddress(int streamIndex, int count, bool reverse, bool autoCor)
{
    const bool reference = autoCor && streamIndex == (reverse ? 0 : count);
    return {reference, reference ? -1 : (reverse ? count - streamIndex + (autoCor ? 1 : 0) : streamIndex + 1)};
}

struct CtFrameSaveItem
{
    QString filePath;
    FrameBufferPool::LeasePtr bufferLease;
    std::shared_ptr<cv::Mat> ownedImage;
    int width = 0;
    int height = 0;
    int cvType = 0;
    int strideBytes = 0;
    qint64 captureTimeMs = 0, rawIndex = -1, deviceNumber = -1;
};

struct CtFlatGroup
{
    QString label;
    int afterProjectionCount = 0;
    int firstFlatIndex = 0;
    int flatCount = 0;
    double yMoveUm = 0.0;
};

inline QJsonObject flatGroupToJson(const CtFlatGroup& group)
{
    QJsonObject obj;
    obj["LABEL"] = group.label;
    obj["AFTER_PROJECTION_COUNT"] = group.afterProjectionCount;
    obj["FIRST_FLAT_INDEX"] = group.firstFlatIndex;
    obj["FLAT_COUNT"] = group.flatCount;
    obj["Y_MOVE_UM"] = group.yMoveUm;
    return obj;
}

inline QVector<CtFlatGroup> ctLogicalFlatGroups(QVector<CtFlatGroup> groups, int count, bool reverse)
{
    if (reverse) {
        for (auto& group : groups) group.afterProjectionCount = count - group.afterProjectionCount;
        std::sort(groups.begin(), groups.end(), [](const auto& a, const auto& b) {
            return a.afterProjectionCount < b.afterProjectionCount;
        });
    }
    return groups;
}

inline QJsonArray flatGroupsToJson(const QVector<CtFlatGroup>& groups)
{
    QJsonArray array;
    for (const CtFlatGroup& group : groups)
    {
        array.append(flatGroupToJson(group));
    }
    return array;
}

} // namespace ct
