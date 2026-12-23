#include "core/common/ProjectionTypes.h"
#include "core/common/GeometryVectorGenerator.h"
#include "core/acq/ContinuousTiming.h"
#include "core/acq/TimingProfileCache.h"
#include "core/acq/PvcamRingDiagnostics.h"
#include "core/acq/FrameBufferPool.h"
#include "core/acq/CtTiffWriter.h"
#include "core/config/AppConfig.h"
#include "core/cor/CorEstimatorFft.h"
#include "core/io/ImageFileIo.h"
#include "core/preprocess/ImageNormalizer.h"
#include "core/recon/GpuProjectionBatch.h"
#include "cuda/stripe_removal_kernels.h"

#include <QFile>
#include <QJsonDocument>
#include <QJsonObject>
#include <QTemporaryDir>

#include <cuda_runtime.h>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <cufft.h>
#include <cmath>
#include <iostream>
#include <algorithm>
#include <limits>

#include <vector>

int main()
{
    // The Kohzu ARIES WTB protocol requires top speed >= 2*start speed.
    // This is the boundary that previously turned the business fly plan
    // (11110/22219 pulses/s) into E WTB17 605 after floating-point rounding.
    const qint64 startPps = static_cast<qint64>(std::llround(1.110972239549061 * 10000.0));
    const qint64 roundedTopPps = static_cast<qint64>(std::llround(2.221944479098122 * 10000.0));
    const qint64 normalizedTopPps = std::max(roundedTopPps, startPps * 2);
    if (normalizedTopPps != 22220)
    {
        std::cerr << "Kohzu WTB boundary regression: top speed must be at least twice start speed\n";
        return 1;
    }
    QVector<ct::TimingSample> timingSamples;
    for (int i = 0; i < 100; ++i)
    {
        timingSamples.append({ 1000 + i, static_cast<qint64>(i) * 12000000LL });
    }
    const ct::TimingAnalysis timing = ct::analyzeTimingSamples(timingSamples);
    if (!timing.valid || !timing.stable || timing.droppedFrames != 0
        || std::abs(timing.medianPeriodMs - 12.0) > 1e-9
        || std::abs(timing.fittedPeriodMs - 12.0) > 1e-9
        || timing.maxPeriodDeviationMs > 1e-9
        || timing.maxFitResidualMs > 1e-9
        || std::abs(timing.rawFrameRateFps - (1000.0 / 12.0)) > 1e-9)
    {
        std::cerr << "Continuous timing analysis failed\n";
        return 30;
    }

    QVector<ct::TimingSample> timingWithGap = timingSamples;
    for (int i = 50; i < timingWithGap.size(); ++i)
    {
        ++timingWithGap[i].frameNumber;
    }
    const ct::TimingAnalysis gapTiming = ct::analyzeTimingSamples(timingWithGap);
    if (!gapTiming.valid || gapTiming.stable || gapTiming.droppedFrames != 1)
    {
        std::cerr << "Timing frame-gap detection failed\n";
        return 31;
    }

    QVector<ct::TimingSample> exposureTimingSamples;
    for (int i = 0; i < 10; ++i)
    {
        exposureTimingSamples.append({ 2000 + i, static_cast<qint64>(i) * 12000000LL, 10000000LL });
    }
    const ct::TimingAnalysis exposureTiming = ct::analyzeTimingSamples(exposureTimingSamples);
    if (!exposureTiming.valid || !exposureTiming.exposureTimingAvailable
        || std::abs(exposureTiming.meanExposureMs - 10.0) > 1e-9
        || exposureTiming.maxExposureDeviationMs > 1e-9)
    {
        std::cerr << "Exposure timing analysis failed\n";
        return 40;
    }

    ct::ContinuousTimingTracker fixedTracker;
    fixedTracker.reset(12.0, 2, 4);
    for (int i = 0; i < 10; ++i)
    {
        const qint64 frameNumber = i + 1;
        if (fixedTracker.observeRaw(frameNumber, static_cast<qint64>(i) * 12000000LL + 1)
            != ct::ContinuousTimingObservation::Accepted)
        {
            std::cerr << "Fixed timing tracker rejected a valid raw frame\n";
            return 41;
        }
        if (i % 2 == 0
            && fixedTracker.markKept(frameNumber, static_cast<qint64>(i) * 12000000LL + 1)
                != ct::ContinuousTimingObservation::Accepted)
        {
            std::cerr << "Fixed timing tracker rejected a valid kept frame\n";
            return 42;
        }
    }
    const ct::ContinuousTimingStats fixedStats = fixedTracker.snapshot(true);
    if (!fixedStats.valid || fixedStats.rawFrames != 10 || fixedStats.keptFrames != 5
        || std::abs(fixedStats.rollingPeriodMs - 12.0) > 1e-9
        || fixedStats.maxIntervalDeviationMs > 1e-9
        || fixedStats.maxAbsPhaseErrorMs > 1e-9)
    {
        std::cerr << "Fixed continuous timing statistics failed\n";
        return 43;
    }

    ct::ContinuousTimingTracker recoveredTracker;
    recoveredTracker.reset(12.0, 1, 16);
    const QVector<qint64> recoveredTimestampsNs {
        1LL, 12000001LL, 25000001LL, 36000001LL, 48000001LL, 60000001LL
    };
    for (int i = 0; i < recoveredTimestampsNs.size(); ++i)
    {
        const qint64 frameNumber = i + 1;
        if (recoveredTracker.observeRaw(frameNumber, recoveredTimestampsNs[i])
                != ct::ContinuousTimingObservation::Accepted
            || recoveredTracker.markKept(frameNumber, recoveredTimestampsNs[i])
                != ct::ContinuousTimingObservation::Accepted)
        {
            std::cerr << "Recovered timing tracker rejected a valid frame\n";
            return 44;
        }
    }
    const ct::ContinuousTimingStats recoveredStats = recoveredTracker.snapshot(true);
    if (std::abs(recoveredStats.currentPhaseErrorMs) > 1e-9
        || std::abs(recoveredStats.maxAbsPhaseErrorMs - 1.0) > 1e-9
        || std::abs(recoveredStats.maxIntervalDeviationMs - 1.0) > 1e-9)
    {
        std::cerr << "Local timing recovery statistics failed\n";
        return 45;
    }

    ct::ContinuousTimingTracker driftTracker;
    driftTracker.reset(12.0, 1, 4);
    for (int i = 0; i < 8; ++i)
    {
        const qint64 timestampNs = static_cast<qint64>(i) * 12120000LL + 1;
        driftTracker.observeRaw(i + 1, timestampNs);
        driftTracker.markKept(i + 1, timestampNs);
    }
    const ct::ContinuousTimingStats driftStats = driftTracker.snapshot(true);
    if (std::abs(driftStats.rollingDriftPercent - 1.0) > 1e-9
        || driftStats.currentPhaseErrorMs <= 0.0
        || driftStats.meanDriftMs > 1e-9)
    {
        std::cerr << "Sustained timing drift statistics failed\n";
        return 46;
    }

    ct::ContinuousTimingTracker discontinuityTracker;
    discontinuityTracker.reset(12.0, 1, 4);
    discontinuityTracker.observeRaw(1, 1);
    if (discontinuityTracker.observeRaw(1, 1) != ct::ContinuousTimingObservation::Duplicate
        || discontinuityTracker.observeRaw(3, 24000001LL) != ct::ContinuousTimingObservation::DeviceFrameLoss)
    {
        std::cerr << "Continuous timing discontinuity detection failed\n";
        return 47;
    }
    const ct::ContinuousTimingStats discontinuityStats = discontinuityTracker.snapshot(true);
    if (!discontinuityStats.frameLossDetected || discontinuityStats.missingDeviceFrames != 1
        || discontinuityStats.deviceDroppedFrames != 1 || discontinuityStats.duplicateNotifications != 1)
    {
        std::cerr << "Continuous timing discontinuity details failed\n";
        return 48;
    }

    ct::ContinuousTimingTracker reverseTracker;
    reverseTracker.reset(12.0, 1, 4);
    reverseTracker.observeRaw(5, 1);
    if (reverseTracker.observeRaw(4, 12000001LL) != ct::ContinuousTimingObservation::DeviceFrameLoss)
    {
        std::cerr << "Reverse device frame detection failed\n";
        return 49;
    }

    // Full-field BL13HB should keep a fast rolling scan while separately
    // pacing USB. A true 10 ms exposure still spans ~20 ms across the image.
    const auto full = ct::orca::plan(10.0, 2048, 2048);
    const auto crop = ct::orca::plan(10.0, 640, 480);
    const auto shortCrop = ct::orca::plan(1.0, 640, 480);
    const auto longFull = ct::orca::plan(33.334, 2048, 2048);
    const ct::orca::Readout readout { 9.744361, 23.893173, 25.043008, 33334 };
    const auto rowSpan = readout.estimatedRowSpanMs(0, 2048);
    if (!full.standard || !full.pulse || crop.standard || crop.pulse || !shortCrop.pulse
        || !longFull.standard || longFull.pulse || !readout.matches(full)
        || readout.matches(crop) || readout.matches(longFull)
        || ct::orca::pulseIntervalUs(0.025043008) != 33334
        || ct::orca::pulseIntervalUs(0.034124752) != 34225
        || ct::orca::pulseIntervalUs(10.0) != 0
        || ct::orca::pulseIntervalUs(std::numeric_limits<double>::quiet_NaN()) != 0
        || ct::orca::rowIntervals(0, 2048) != 1023 || ct::orca::rowIntervals(1020, 8) != 3
        || ct::orca::rowIntervals(80, 8) != 7 || ct::orca::rowIntervals(2040, 8) != 7
        || ct::orca::rowIntervals(2044, 8) >= 0 || ct::orca::rowIntervals(-1, 4) >= 0
        || !ct::orca::validPulsePeriod(33325000, 33334) || !ct::orca::validPulsePeriod(33336000, 33334)
        || ct::orca::validPulsePeriod(66668000, 33334) || ct::orca::validPulsePeriod(0, 33334)
        || std::abs(rowSpan - 9.968481303) > 1e-6)
    {
        std::cerr << "ORCA readout planning regression\n";
        return 81;
    }
    const auto conservative = ct::makeFlyTimingPlan(180, 1080, 1, 1024, 10.007459, 33.334, rowSpan);
    const auto slowRows = ct::makeFlyTimingPlan(180, 1080, 1, 1024, 10.004211, 33.3257, 33.22827);
    const auto unguarded = ct::makeFlyTimingPlan(180, 1080, 1, 1024, 10.007459, 33.334);
    if (!conservative.valid || conservative.rawFrameStride != 2 || slowRows.rawFrameStride != 4
        || unguarded.rawFrameStride != 1
        || ct::makeFlyTimingPlan(180, 1080, 1, 1024, 10, 33, -0.5).valid
        || ct::makeFlyTimingPlan(180, 1080, 1, 1024, 10, 33, std::numeric_limits<double>::infinity()).valid
        || conservative.flySpeedDegPerSec > conservative.maxFlySpeedDegPerSec)
    {
        std::cerr << "ORCA rolling shutter motion budget regression\n";
        return 82;
    }

    const ct::FlyTimingPlan flyTiming = ct::makeFlyTimingPlan(180.0, 1080, 1.0, 1600.0, 5.0, 12.0);
    if (!flyTiming.valid || flyTiming.rawFrameStride != 2
        || std::abs(flyTiming.projectionIntervalMs - 24.0) > 1e-9
        || flyTiming.flySpeedDegPerSec > flyTiming.maxFlySpeedDegPerSec
        || flyTiming.endpointReferenceLogicalIndex != 1080
        || flyTiming.endpointReferenceRawFrameOffset != 2160
        || std::abs(flyTiming.endpointReferenceTimeMs - 25920.0) > 1e-9)
    {
        std::cerr << "Fly integer-stride timing plan failed\n";
        return 32;
    }

    ct::ContinuousTimingTracker flyEndpointTracker;
    flyEndpointTracker.reset(12.0, flyTiming.rawFrameStride, 16);
    constexpr qint64 firstFlyDeviceFrame = 5000;
    constexpr qint64 firstFlyBofNs = 1000000;
    for (qint64 rawOffset = 0; rawOffset <= flyTiming.endpointReferenceRawFrameOffset; ++rawOffset)
    {
        const qint64 deviceFrame = firstFlyDeviceFrame + rawOffset;
        const qint64 bofNs = firstFlyBofNs + rawOffset * 12000000LL;
        if (flyEndpointTracker.observeRaw(deviceFrame, bofNs) != ct::ContinuousTimingObservation::Accepted)
        {
            std::cerr << "Fly endpoint sequence rejected a valid raw frame\n";
            return 50;
        }
        if (rawOffset % flyTiming.rawFrameStride == 0
            && flyEndpointTracker.markKept(deviceFrame, bofNs) != ct::ContinuousTimingObservation::Accepted)
        {
            std::cerr << "Fly endpoint sequence rejected a valid kept frame\n";
            return 51;
        }
    }
    const ct::ContinuousTimingStats flyEndpointStats = flyEndpointTracker.snapshot(true);
    if (flyEndpointStats.keptFrames != 1081
        || flyEndpointStats.rawFrames != flyTiming.endpointReferenceRawFrameOffset + 1
        || std::abs(flyEndpointStats.currentPhaseErrorMs) > 1e-9
        || flyEndpointStats.keptStrideViolationDetected)
    {
        std::cerr << "Fly endpoint reference sequence validation failed\n";
        return 52;
    }

    const ct::FlyTimingPlan flyTiming3ms = ct::makeFlyTimingPlan(180.0, 1080, 1.0, 1600.0, 3.0, 12.00375);
    const ct::FlyTimingPlan flyTiming8ms = ct::makeFlyTimingPlan(180.0, 1080, 1.0, 1600.0, 8.0, 12.00375);
    if (!flyTiming3ms.valid || flyTiming3ms.rawFrameStride != 2
        || !flyTiming8ms.valid || flyTiming8ms.rawFrameStride != 4)
    {
        std::cerr << "Fly exposure-dependent stride planning failed\n";
        return 38;
    }

    const ct::TimeSeriesTimingPlan seriesTiming = ct::makeTimeSeriesTimingPlan(5, 12.0);
    if (!seriesTiming.valid || seriesTiming.rawFrameStride != 5
        || std::abs(seriesTiming.actualIntervalMs - 60.0) > 1e-9)
    {
        std::cerr << "2D integer-stride timing plan failed\n";
        return 33;
    }

    const ct::TimeSeriesTimingPlan fullRateSeriesTiming = ct::makeTimeSeriesTimingPlan(1, 12.0);
    if (!fullRateSeriesTiming.valid || fullRateSeriesTiming.rawFrameStride != 1
        || std::abs(fullRateSeriesTiming.actualIntervalMs - 12.0) > 1e-9)
    {
        std::cerr << "2D full-rate timing plan failed\n";
        return 39;
    }

    ct::FrameBufferPool framePool;
    QString poolError;
    if (!framePool.configure(64, 4, true, &poolError))
    {
        std::cerr << "Frame pool configuration failed: " << poolError.toStdString() << "\n";
        return 34;
    }
    std::vector<ct::FrameBufferPool::LeasePtr> leases;
    for (int i = 0; i < 4; ++i)
    {
        auto lease = framePool.tryAcquire();
        if (!lease || lease->data() == nullptr || lease->size() != 64)
        {
            std::cerr << "Frame pool acquisition failed\n";
            return 35;
        }
        lease->data()[0] = static_cast<unsigned char>(i);
        leases.push_back(std::move(lease));
    }
    if (framePool.tryAcquire() || framePool.stats().peakInUse != 4)
    {
        std::cerr << "Frame pool exhaustion tracking failed\n";
        return 36;
    }
    leases.pop_back();
    if (!framePool.tryAcquire())
    {
        std::cerr << "Frame pool lease return failed\n";
        return 37;
    }

    const ct::AppConfig defaults = ct::AppConfig::defaults();
    const ct::AppConfig roundTrip = ct::AppConfig::fromJsonObject(defaults.toJsonObject());
    if (roundTrip.compute.batchSize != defaults.compute.batchSize
        || roundTrip.compute.zChunkSize != defaults.compute.zChunkSize
        || roundTrip.compute.gpuIndex != defaults.compute.gpuIndex
        || roundTrip.stripe.sigma != defaults.stripe.sigma
        || roundTrip.stripe.strengthPercent != defaults.stripe.strengthPercent
        || roundTrip.stripe.enable != defaults.stripe.enable)
    {
        std::cerr << "Compute config round-trip mismatch\n";
        return 3;
    }
    if (defaults.toJsonObject().value("COMPUTE").toObject().contains("BP_KERNEL_MODE"))
    {
        std::cerr << "Unexpected legacy BP kernel field in new config JSON\n";
        return 11;
    }

    QTemporaryDir tempDir;
    if (!tempDir.isValid())
    {
        std::cerr << "Failed to create temp directory\n";
        return 4;
    }

    cv::Mat tiffSource(3, 4, CV_16UC1);
    for (int y = 0; y < tiffSource.rows; ++y)
    {
        for (int x = 0; x < tiffSource.cols; ++x)
        {
            tiffSource.at<quint16>(y, x) = static_cast<quint16>(1000 + y * tiffSource.cols + x);
        }
    }
    const QString tiffPath = tempDir.filePath("direct_gray16.tiff");
    QString tiffError;
    if (!ct::writeImageFile(tiffPath, tiffSource, &tiffError))
    {
        std::cerr << "Direct TIFF write failed: " << tiffError.toStdString() << "\n";
        return 53;
    }
    const cv::Mat tiffReadBack = ct::readImageFile(tiffPath);
    if (tiffReadBack.type() != CV_16UC1 || tiffReadBack.size() != tiffSource.size()
        || cv::norm(tiffReadBack, tiffSource, cv::NORM_INF) != 0.0)
    {
        std::cerr << "Direct TIFF round-trip mismatch\n";
        return 54;
    }

    ct::AppConfig sessionConfig = defaults;
    sessionConfig.geometry.corShift = 12.5f;
    sessionConfig.phase.enable = true;
    sessionConfig.phase.energyKev = 18.0f;
    sessionConfig.stripe.enable = true;
    sessionConfig.stripe.strengthPercent = 78;
    sessionConfig.stripe.sigma = 2.5f;
    sessionConfig.compute.batchSize = 32;
    sessionConfig.cameraUi.exposureValue = 123.0;
    sessionConfig.cameraUi.exposureUnit = "ms";
    sessionConfig.cameraUi.roiX = 11;
    sessionConfig.cameraUi.roiY = 12;
    sessionConfig.cameraUi.roiWidth = 1024;
    sessionConfig.cameraUi.roiHeight = 768;
    sessionConfig.cameraUi.snapPrefix = "snap_";
    sessionConfig.cameraUi.snapPadding = 5;
    sessionConfig.cameraUi.snapIndex = 42;
    sessionConfig.cameraUi.saveDir = "E:/demo/camera";
    sessionConfig.ctAcquisitionUi.beginningAngleDeg = -12.5;
    sessionConfig.ctAcquisitionUi.modeIndex = 2;
    sessionConfig.ctAcquisitionUi.savePath = "E:/demo/ct";
    sessionConfig.ctAcquisitionUi.projectionNum = std::numeric_limits<int>::max();
    sessionConfig.ctAcquisitionUi.stepFlatGap = 180;
    sessionConfig.ctAcquisitionUi.stepFlatMoveUm = 10000.0;
    sessionConfig.ctAcquisitionUi.stepFlatNum = 2;
    sessionConfig.ctAcquisitionUi.flyFlatMoveUm = 12000.0;
    sessionConfig.ctAcquisitionUi.flyFlatNum = 3;
    sessionConfig.ctAcquisitionUi.flyLeadAngleDeg = 3.0;
    sessionConfig.ctAcquisitionUi.rawFrameStride = 5;
    sessionConfig.ctAcquisitionUi.tiffThreads = 16;
    sessionConfig.ctFly.allowedBlurPx = 1.25;
    sessionConfig.kohzuUi.host = "10.30.92.202";
    sessionConfig.kohzuUi.port = 12322;
    sessionConfig.io.watchDir = "E:/demo/watch";
    sessionConfig.io.saveDir = "E:/demo/save";
    sessionConfig.motorAxes["R"].hasBaseSpeed = true;
    sessionConfig.motorAxes["R"].hasRelativeStep = true;
    sessionConfig.motorAxes["R"].relativeStep = 0.25;
    sessionConfig.motorAxes["R"].hasAbsoluteTarget = true;
    sessionConfig.motorAxes["R"].absoluteTarget = 90.0;
    sessionConfig.motorAxes["R"].baseSpeed = 1.0;
    sessionConfig.motorAxes["R"].speed = 2.5;
    sessionConfig.motorAxes["R"].accel = 10.0;
    sessionConfig.motorAxes["Y"].hasBaseSpeed = true;
    sessionConfig.motorAxes["Y"].hasRelativeStep = true;
    sessionConfig.motorAxes["Y"].relativeStep = 500.0;
    sessionConfig.motorAxes["Y"].hasAbsoluteTarget = true;
    sessionConfig.motorAxes["Y"].absoluteTarget = -1000.0;
    sessionConfig.motorAxes["Y"].baseSpeed = 100.0;
    sessionConfig.motorAxes["Y"].speed = 500.0;
    sessionConfig.motorAxes["Y"].accel = 2000.0;

    QJsonObject legacyRoot = sessionConfig.toJsonObject();
    QJsonObject legacyCompute = legacyRoot.value("COMPUTE").toObject();
    legacyCompute["BP_KERNEL_MODE"] = "baseline";
    legacyRoot["COMPUTE"] = legacyCompute;

    const QString sessionPath = tempDir.filePath("legacy_session.json");
    QFile sessionFile(sessionPath);
    if (!sessionFile.open(QIODevice::WriteOnly | QIODevice::Truncate))
    {
        std::cerr << "Failed to create legacy session config\n";
        return 5;
    }
    sessionFile.write(QJsonDocument(legacyRoot).toJson(QJsonDocument::Indented));
    sessionFile.close();

    ct::AppConfig loadedConfig = ct::AppConfig::defaults();
    QString loadError;
    if (!ct::AppConfig::tryLoadFromJsonFile(sessionPath, &loadedConfig, &loadError))
    {
        std::cerr << "Failed to load saved session config: " << loadError.toStdString() << "\n";
        return 6;
    }

    if (!loadedConfig.phase.enable
        || loadedConfig.compute.batchSize != sessionConfig.compute.batchSize
        || !loadedConfig.stripe.enable
        || loadedConfig.stripe.strengthPercent != sessionConfig.stripe.strengthPercent
        || std::abs(loadedConfig.stripe.sigma - sessionConfig.stripe.sigma) > 1e-6f
        || loadedConfig.io.watchDir != sessionConfig.io.watchDir
        || std::abs(loadedConfig.geometry.corShift - sessionConfig.geometry.corShift) > 1e-6f
        || std::abs(loadedConfig.cameraUi.exposureValue - sessionConfig.cameraUi.exposureValue) > 1e-9
        || loadedConfig.cameraUi.exposureUnit != sessionConfig.cameraUi.exposureUnit
        || loadedConfig.cameraUi.roiX != sessionConfig.cameraUi.roiX
        || loadedConfig.cameraUi.roiY != sessionConfig.cameraUi.roiY
        || loadedConfig.cameraUi.roiWidth != sessionConfig.cameraUi.roiWidth
        || loadedConfig.cameraUi.roiHeight != sessionConfig.cameraUi.roiHeight
        || loadedConfig.cameraUi.snapPrefix != sessionConfig.cameraUi.snapPrefix
        || loadedConfig.cameraUi.snapPadding != sessionConfig.cameraUi.snapPadding
        || loadedConfig.cameraUi.snapIndex != sessionConfig.cameraUi.snapIndex
        || loadedConfig.cameraUi.saveDir != sessionConfig.cameraUi.saveDir
        || std::abs(loadedConfig.ctAcquisitionUi.beginningAngleDeg - sessionConfig.ctAcquisitionUi.beginningAngleDeg) > 1e-9
        || loadedConfig.ctAcquisitionUi.modeIndex != sessionConfig.ctAcquisitionUi.modeIndex
        || loadedConfig.ctAcquisitionUi.savePath != sessionConfig.ctAcquisitionUi.savePath
        || loadedConfig.ctAcquisitionUi.projectionNum != sessionConfig.ctAcquisitionUi.projectionNum
        || loadedConfig.ctAcquisitionUi.stepFlatGap != sessionConfig.ctAcquisitionUi.stepFlatGap
        || std::abs(loadedConfig.ctAcquisitionUi.stepFlatMoveUm - sessionConfig.ctAcquisitionUi.stepFlatMoveUm) > 1e-9
        || loadedConfig.ctAcquisitionUi.stepFlatNum != sessionConfig.ctAcquisitionUi.stepFlatNum
        || std::abs(loadedConfig.ctAcquisitionUi.flyFlatMoveUm - sessionConfig.ctAcquisitionUi.flyFlatMoveUm) > 1e-9
        || loadedConfig.ctAcquisitionUi.flyFlatNum != sessionConfig.ctAcquisitionUi.flyFlatNum
        || std::abs(loadedConfig.ctAcquisitionUi.flyLeadAngleDeg - sessionConfig.ctAcquisitionUi.flyLeadAngleDeg) > 1e-9
        || loadedConfig.ctAcquisitionUi.rawFrameStride != sessionConfig.ctAcquisitionUi.rawFrameStride
        || loadedConfig.ctAcquisitionUi.tiffThreads != sessionConfig.ctAcquisitionUi.tiffThreads
        || std::abs(loadedConfig.ctFly.allowedBlurPx - sessionConfig.ctFly.allowedBlurPx) > 1e-9
        || loadedConfig.kohzuUi.host != sessionConfig.kohzuUi.host
        || loadedConfig.kohzuUi.port != sessionConfig.kohzuUi.port
        || !loadedConfig.motorAxes.value("R").hasBaseSpeed
        || !loadedConfig.motorAxes.value("R").hasRelativeStep
        || std::abs(loadedConfig.motorAxes.value("R").relativeStep - 0.25) > 1e-9
        || !loadedConfig.motorAxes.value("R").hasAbsoluteTarget
        || std::abs(loadedConfig.motorAxes.value("R").absoluteTarget - 90.0) > 1e-9
        || std::abs(loadedConfig.motorAxes.value("R").baseSpeed - 1.0) > 1e-9
        || std::abs(loadedConfig.motorAxes.value("R").speed - 2.5) > 1e-9
        || std::abs(loadedConfig.motorAxes.value("R").accel - 10.0) > 1e-9
        || !loadedConfig.motorAxes.value("Y").hasBaseSpeed
        || !loadedConfig.motorAxes.value("Y").hasRelativeStep
        || std::abs(loadedConfig.motorAxes.value("Y").relativeStep - 500.0) > 1e-9
        || !loadedConfig.motorAxes.value("Y").hasAbsoluteTarget
        || std::abs(loadedConfig.motorAxes.value("Y").absoluteTarget + 1000.0) > 1e-9
        || std::abs(loadedConfig.motorAxes.value("Y").baseSpeed - 100.0) > 1e-9
        || std::abs(loadedConfig.motorAxes.value("Y").speed - 500.0) > 1e-9
        || std::abs(loadedConfig.motorAxes.value("Y").accel - 2000.0) > 1e-9)
    {
        std::cerr << "Session config round-trip mismatch\n";
        return 7;
    }

    QJsonObject legacyWriterRoot = sessionConfig.toJsonObject();
    QJsonObject legacyCtAcquisition = legacyWriterRoot.value("CT_ACQUISITION").toObject();
    legacyCtAcquisition.remove("STEP_FLAT_GAP");
    legacyCtAcquisition.remove("STEP_FLAT_MOVE_UM");
    legacyCtAcquisition.remove("STEP_FLAT_NUM");
    legacyCtAcquisition.remove("FLY_FLAT_MOVE_UM");
    legacyCtAcquisition.remove("FLY_FLAT_NUM");
    legacyCtAcquisition["FLAT_GAP"] = 24;
    legacyCtAcquisition["FLAT_MOVE_UM"] = 3210.0;
    legacyCtAcquisition["FLAT_NUM"] = 4;
    legacyCtAcquisition["TIFF_THREADS"] = 24;
    legacyWriterRoot["CT_ACQUISITION"] = legacyCtAcquisition;
    const QString legacyWriterPath = tempDir.filePath("legacy_writer_session.json");
    QFile legacyWriterFile(legacyWriterPath);
    if (!legacyWriterFile.open(QIODevice::WriteOnly | QIODevice::Truncate))
    {
        std::cerr << "Failed to create legacy writer config\n";
        return 8;
    }
    legacyWriterFile.write(QJsonDocument(legacyWriterRoot).toJson(QJsonDocument::Indented));
    legacyWriterFile.close();
    ct::AppConfig legacyWriterConfig = ct::AppConfig::defaults();
    if (!ct::AppConfig::tryLoadFromJsonFile(legacyWriterPath, &legacyWriterConfig, &loadError)
        || legacyWriterConfig.ctAcquisitionUi.tiffThreads != 16
        || legacyWriterConfig.ctAcquisitionUi.stepFlatGap != 24
        || legacyWriterConfig.ctAcquisitionUi.stepFlatNum != 4
        || std::abs(legacyWriterConfig.ctAcquisitionUi.stepFlatMoveUm - 3210.0) > 1e-9
        || legacyWriterConfig.ctAcquisitionUi.flyFlatNum != 4
        || std::abs(legacyWriterConfig.ctAcquisitionUi.flyFlatMoveUm - 3210.0) > 1e-9)
    {
        std::cerr << "Legacy acquisition config migration/clamping failed\n";
        return 9;
    }

    ct::TimingProfileCache timingCache;
    ct::TimingProfile profile;
    profile.key.cameraIdentity = "Kinetix/PVCAM";
    profile.key.readoutMode = "16-bit Dynamic Range";
    profile.key.triggerMode = "internal_timed";
    profile.key.exposureMs = 10.0;
    profile.key.roiWidth = 3200;
    profile.key.roiHeight = 3200;
    profile.cameraName = "PMPCIECam00";
    profile.cameraPartNumber = "Kinetix";
    profile.cameraSerial = "A25D723013";
    profile.bitDepth = 16;
    profile.metadataVersion = 3;
    profile.timingSource = "embedded_hardware_metadata";
    profile.readoutPort = "Dynamic Range";
    profile.readoutSpeed = "Standard";
    profile.gain = "Standard";
    profile.analysis.valid = true;
    profile.analysis.fittedPeriodMs = 12.00375;
    profile.analysis.rawFrameRateFps = 1000.0 / profile.analysis.fittedPeriodMs;
    timingCache.upsert(profile);
    if (timingCache.size() != 1 || timingCache.find(profile.key) == nullptr)
    {
        std::cerr << "Timing profile cache lookup failed\n";
        return 55;
    }
    const QString timingCachePath = tempDir.filePath("timing_profiles.json");
    QString timingCacheError;
    if (!timingCache.saveAtomic(timingCachePath, &timingCacheError))
    {
        std::cerr << "Timing profile cache save failed: " << timingCacheError.toStdString() << "\n";
        return 56;
    }
    ct::TimingProfileCache loadedTimingCache;
    if (!loadedTimingCache.load(timingCachePath, &timingCacheError)
        || loadedTimingCache.find(profile.key) == nullptr)
    {
        std::cerr << "Timing profile cache round-trip failed: " << timingCacheError.toStdString() << "\n";
        return 57;
    }
    ct::TimingProfile orcaProfile = profile;
    orcaProfile.key.cameraIdentity = "Hamamatsu C13440-20CU/DCAM";
    orcaProfile.key.roiWidth = orcaProfile.key.roiHeight = 2048;
    orcaProfile.key.readoutMode = full.readoutName();
    orcaProfile.key.triggerMode = full.triggerName();
    orcaProfile.readout = readout;
    orcaProfile.actualExposureMs = 10.007459;
    orcaProfile.analysis.fittedPeriodMs = 33.334;
    orcaProfile.timingSource = "dcam_camera_timestamp";
    ct::TimingProfileCache orcaCache;
    orcaCache.upsert(orcaProfile);
    const auto orcaFile = tempDir.filePath("orca-timing.json");
    ct::TimingProfileKey oldKey = orcaProfile.key;
    oldKey.triggerMode = "internal_timed";
    oldKey.readoutMode = "DCAM MONO16 slow scan";
    if (!orcaCache.saveAtomic(orcaFile) || !orcaCache.load(orcaFile)
        || !orcaCache.find(orcaProfile.key) || orcaCache.find(oldKey)
        || !orcaCache.find(orcaProfile.key)->readout.matches(full)
        || orcaCache.find(orcaProfile.key)->readout.pulseUs != 33334)
    {
        std::cerr << "ORCA clock profile isolation failed\n";
        return 83;
    }
    ct::TimingProfile changedProfile = profile;
    changedProfile.analysis.fittedPeriodMs = 13.0;
    timingCache.upsert(changedProfile);
    if (timingCache.size() != 1 || std::abs(timingCache.find(profile.key)->analysis.fittedPeriodMs - 13.0) > 1e-9)
    {
        std::cerr << "Timing profile cache upsert failed\n";
        return 58;
    }
    if (!timingCache.markUsed(profile.key, QStringLiteral("2026-08-25T23:00:00.000"))
        || timingCache.find(profile.key)->lastUsedAt != QStringLiteral("2026-08-25T23:00:00.000"))
    {
        std::cerr << "Timing profile cache last-used update failed\n";
        return 60;
    }
    ct::TimingProfileKey mismatchedTimingKey = profile.key;
    mismatchedTimingKey.exposureMs = 11.0;
    if (timingCache.find(mismatchedTimingKey) != nullptr)
    {
        std::cerr << "Timing profile cache matched a changed exposure\n";
        return 61;
    }
    const QString corruptTimingCachePath = tempDir.filePath("corrupt_timing_profiles.json");
    QFile corruptTimingCacheFile(corruptTimingCachePath);
    if (!corruptTimingCacheFile.open(QIODevice::WriteOnly | QIODevice::Truncate))
    {
        std::cerr << "Failed to create corrupt timing cache\n";
        return 62;
    }
    corruptTimingCacheFile.write("{\"FORMAT_VERSION\":1,\"PROFILES\":[{\"BROKEN\":true}]}");
    corruptTimingCacheFile.close();
    ct::TimingProfileCache corruptTimingCache;
    if (corruptTimingCache.load(corruptTimingCachePath, &timingCacheError)
        || corruptTimingCache.size() != 0)
    {
        std::cerr << "Corrupt timing profile cache did not fall back to empty\n";
        return 63;
    }

    ct::CtTiffWriter writerLimitTest;
    writerLimitTest.configure(24, 10);
    if (writerLimitTest.configuredThreadCount() != ct::kAcquisitionWriterThreadLimit)
    {
        std::cerr << "Acquisition writer thread limit was not enforced\n";
        return 64;
    }

    ct::PvcamRingWaterlineTracker ringTracker;
    ringTracker.reset(192);
    if (ringTracker.update(100, 0).unread != 0
        || ringTracker.update(1145, 1140).unread != 5
        || ringTracker.update(1145, 1145).unread != 0
        || ringTracker.update(1337, 1145).unread != 192
        || ringTracker.update(1146, 1145).peakUnread != 192)
    {
        std::cerr << "PVCAM ring waterline estimate failed\n";
        return 59;
    }

    const QString cleanedPath = tempDir.filePath("cleaned_session.json");
    if (!loadedConfig.saveToJsonFile(cleanedPath))
    {
        std::cerr << "Failed to save cleaned session config\n";
        return 12;
    }

    QFile cleanedFile(cleanedPath);
    if (!cleanedFile.open(QIODevice::ReadOnly))
    {
        std::cerr << "Failed to re-open cleaned session config\n";
        return 13;
    }
    const QJsonDocument cleanedDoc = QJsonDocument::fromJson(cleanedFile.readAll());
    cleanedFile.close();
    if (cleanedDoc.object().value("COMPUTE").toObject().contains("BP_KERNEL_MODE"))
    {
        std::cerr << "Legacy BP kernel field was not stripped on save\n";
        return 14;
    }
    if (!cleanedDoc.object().value("MOTOR").toObject().contains("R")
        || !cleanedDoc.object().value("MOTOR").toObject().contains("Y"))
    {
        std::cerr << "Motor speed/accel config was not saved\n";
        return 21;
    }
    if (!cleanedDoc.object().value("MOTOR").toObject().value("R").toObject().contains("BASE_SPEED"))
    {
        std::cerr << "Motor base speed config was not saved\n";
        return 23;
    }
    if (!cleanedDoc.object().value("MOTOR").toObject().value("R").toObject().contains("RELATIVE_STEP")
        || !cleanedDoc.object().value("MOTOR").toObject().value("R").toObject().contains("ABSOLUTE_TARGET"))
    {
        std::cerr << "Motor motion input config was not saved\n";
        return 29;
    }
    QJsonObject oldMotorRoot;
    QJsonObject oldMotorAxis;
    oldMotorAxis["SPEED"] = 12.0;
    oldMotorAxis["ACCEL"] = 3.0;
    oldMotorRoot["R"] = oldMotorAxis;
    QJsonObject oldRoot;
    oldRoot["MOTOR"] = oldMotorRoot;
    const ct::AppConfig oldMotorConfig = ct::AppConfig::fromJsonObject(oldRoot);
    if (oldMotorConfig.motorAxes.value("R").hasBaseSpeed
        || std::abs(oldMotorConfig.motorAxes.value("R").speed - 12.0) > 1e-9
        || std::abs(oldMotorConfig.motorAxes.value("R").accel - 3.0) > 1e-9)
    {
        std::cerr << "Legacy motor config base speed compatibility failed\n";
        return 24;
    }
    const auto ring = cleanedDoc.object().value("STRIPE").toObject();
    if (!ring.value("ENABLE").toBool() || ring.value("METHOD").toString() != "GROUPED_COLUMN_V1"
        || ring.value("STRENGTH_PERCENT").toInt() != 78 || ring.value("SIGMA_PX").toDouble() != 2.5
        || ct::StripeConfig::fromJsonObject({{"ENABLE", true}, {"METHOD", "FW"}, {"SIGMA", 1}}).enable
        || ct::StripeConfig::fromJsonObject({{"ENABLE", true}}).enable || defaults.stripe.enable)
    {
        std::cerr << "Unexpected ring removal settings or unsafe legacy import\n";
        return 22;
    }
    if (!cleanedDoc.object().contains("CAMERA")
        || !cleanedDoc.object().contains("CT_ACQUISITION")
        || !cleanedDoc.object().contains("KOHZU"))
    {
        std::cerr << "Left-side UI config objects were not saved\n";
        return 28;
    }

    const QString invalidPath = tempDir.filePath("invalid.json");
    QFile invalidFile(invalidPath);
    if (!invalidFile.open(QIODevice::WriteOnly | QIODevice::Truncate))
    {
        std::cerr << "Failed to create invalid JSON file\n";
        return 8;
    }
    invalidFile.write("{ invalid json");
    invalidFile.close();

    QString invalidError;
    if (ct::AppConfig::tryLoadFromJsonFile(invalidPath, &loadedConfig, &invalidError))
    {
        std::cerr << "Invalid JSON unexpectedly loaded\n";
        return 9;
    }
    if (invalidError.isEmpty())
    {
        std::cerr << "Invalid JSON did not return an error message\n";
        return 10;
    }

    const QJsonObject retiredMethod{{"RECON_METHOD", "retired-algorithm"}};
    const QJsonObject retiredConfig{{"IO", retiredMethod}, {"GEOMETRY", QJsonObject{{"VOL_W", 643}}}};
    if (!invalidFile.open(QIODevice::WriteOnly | QIODevice::Truncate)) return 11;
    invalidFile.write(QJsonDocument(retiredConfig).toJson());
    invalidFile.close();
    if (ct::hasSupportedReconMethod(QJsonObject{{"SETTINGS", retiredMethod}})
        || ct::hasSupportedReconMethod(QJsonObject{{"SETTINGS", QJsonObject{{"RECON_CONFIG", retiredConfig}}}})
        || ct::hasSupportedReconMethod(QJsonObject{{"IO", retiredMethod},
                                                   {"SETTINGS", QJsonObject{{"RECON_METHOD", "OfflineFBP"}}}})
        || !ct::hasSupportedReconMethod(QJsonObject{{"SETTINGS", QJsonObject{{"RECON_METHOD", "OfflineFBP"}}}})
        || ct::AppConfig::tryLoadFromJsonFile(invalidPath, &loadedConfig, &invalidError)
        || !ct::AppConfig::tryLoadFromJsonFile(invalidPath, &loadedConfig, &invalidError, true)
        || loadedConfig.geometry.volW != 643 || loadedConfig.io.reconMethod != ct::ReconMethod::OfflineFBP
        || ct::parseReconMethod("offline-fbp") != ct::ReconMethod::OfflineFBP
        || ct::parseReconMethod("realtime-fbp") != ct::ReconMethod::RealTimeFBP)
    {
        std::cerr << "Unsupported reconstruction method was executed or session fields were lost\n";
        return 11;
    }

    const auto vectors = ct::GeometryVectorGenerator::createParallel3dVectors(defaults.geometry);
    if (vectors.size() != static_cast<size_t>(defaults.geometry.totalAngles) * 12)
    {
        std::cerr << "Geometry vector size mismatch\n";
        return 1;
    }

    constexpr int width = 192;
    constexpr int height = 160;
    constexpr float detectorShiftPixels = -20.0f;

    cv::Mat attenuation(height, width, CV_32F, cv::Scalar(0.2f));
    for (int y = 0; y < height; ++y)
    {
        for (int x = 0; x < width; ++x)
        {
            const float gx = static_cast<float>(x - width / 2) / 30.0f;
            const float gy = static_cast<float>(y - height / 2) / 25.0f;
            attenuation.at<float>(y, x) = 0.4f + 0.9f * std::exp(-(gx * gx + gy * gy)) + 0.15f * std::sin(x * 0.13f);
        }
    }

    cv::Mat shifted;
    cv::Mat affine = (cv::Mat_<double>(2, 3) << 1.0, 0.0, detectorShiftPixels, 0.0, 1.0, 0.0);
    cv::warpAffine(attenuation, shifted, affine, attenuation.size(), cv::INTER_LINEAR, cv::BORDER_REPLICATE);

    cv::Mat raw0;
    cv::Mat raw180PreFlip;
    cv::exp(-attenuation, raw0);
    cv::exp(-shifted, raw180PreFlip);
    raw0 *= 65535.0f;
    raw180PreFlip *= 65535.0f;

    ct::CorrectionContext context;
    context.mode = ct::CorrectionMode::None;
    context.cropMargin = 0;

    ct::CorEstimatorFft estimator;
    const float estimatedShift = estimator.estimateShift(raw0, raw180PreFlip, context);
    const float expectedCor = detectorShiftPixels * 0.5f;
    if (std::abs(estimatedShift - expectedCor) > 0.5f)
    {
        std::cerr << "COR estimator mismatch: expected " << expectedCor
                  << " got " << estimatedShift << "\n";
        return 2;
    }

    int deviceCount = 0;
    if (cudaGetDeviceCount(&deviceCount) != cudaSuccess || deviceCount <= 0)
    {
        std::cerr << "No CUDA device available for preprocessing test\n";
        return 15;
    }
    if (cudaSetDevice(defaults.compute.gpuIndex) != cudaSuccess)
    {
        std::cerr << "Failed to select CUDA device for preprocessing test\n";
        return 16;
    }

    ct::HostPinnedProjectionBatch hostBatch;
    ct::GpuProjectionBatch gpuBatch;
    constexpr int testHeight = 2;
    constexpr int testWidth = 3;
    if (!hostBatch.initialize(1, testHeight, testWidth) || !gpuBatch.initialize(1, testHeight, testWidth))
    {
        std::cerr << "Failed to initialize GPU preprocessing buffers\n";
        return 17;
    }

    cv::Mat raw(testHeight, testWidth, CV_32F);
    cv::Mat flatRef(testHeight, testWidth, CV_32F, cv::Scalar(20.0f));
    cv::Mat darkRef(testHeight, testWidth, CV_32F, cv::Scalar(2.0f));
    for (int y = 0; y < testHeight; ++y)
    {
        for (int x = 0; x < testWidth; ++x)
        {
            raw.at<float>(y, x) = static_cast<float>(10 + y * testWidth + x);
        }
    }

    ct::DeviceCorrectionImages correctionImages;
    if (!hostBatch.copyFrame(0, raw)
        || !gpuBatch.uploadRawFromHostAsync(hostBatch, 1, nullptr)
        || !ct::ImageNormalizer::uploadCorrectionImages(flatRef, darkRef, testHeight, testWidth, correctionImages)
        || !ct::ImageNormalizer::applyCorrection(gpuBatch, correctionImages, ct::CorrectionMode::FlatDark, nullptr)
        || cudaDeviceSynchronize() != cudaSuccess)
    {
        const cudaError_t status = cudaGetLastError();
        correctionImages.release();
        std::cerr << "GPU flat/dark correction smoke test failed: " << cudaGetErrorString(status) << "\n";
        return 18;
    }

    std::vector<float> corrected(static_cast<size_t>(testHeight) * testWidth);
    if (cudaMemcpy(corrected.data(), gpuBatch.rawAngleMajor(),
        corrected.size() * sizeof(float), cudaMemcpyDeviceToHost) != cudaSuccess)
    {
        correctionImages.release();
        std::cerr << "Failed to download GPU correction smoke test result\n";
        return 19;
    }
    correctionImages.release();

    for (size_t index = 0; index < corrected.size(); ++index)
    {
        const float expected = (raw.ptr<float>()[index] - 2.0f) / 18.0f;
        if (std::abs(corrected[index] - expected) > 1e-5f)
        {
            std::cerr << "GPU correction mismatch at " << index
                      << ": expected " << expected
                      << " got " << corrected[index] << "\n";
            return 20;
        }
    }

    constexpr int stripeZ = 2;
    constexpr int stripeAngles = 8;
    constexpr int stripeWidth = 8;
    constexpr int paddedAngles = 9;
    constexpr int angleShift = 0;
    constexpr int angleCoeff = (paddedAngles + 9) / 2;
    constexpr int anglePadded = angleCoeff * 2;
    constexpr int widthCoeff = (stripeWidth + 9) / 2;
    constexpr int widthPadded = widthCoeff * 2;
    const size_t stripeInputCount = static_cast<size_t>(stripeZ) * stripeAngles * stripeWidth;
    const size_t paddedCount = static_cast<size_t>(stripeZ) * paddedAngles * stripeWidth;
    const size_t bandCount = static_cast<size_t>(stripeZ) * angleCoeff * widthCoeff;
    std::vector<float> stripeHost(stripeInputCount);
    for (int z = 0; z < stripeZ; ++z)
    {
        for (int a = 0; a < stripeAngles; ++a)
        {
            for (int x = 0; x < stripeWidth; ++x)
            {
                const float stripe = (x % 4 < 2) ? 0.25f : -0.25f;
                stripeHost[(static_cast<size_t>(z) * stripeAngles + a) * stripeWidth + x] =
                    1.0f + 0.02f * static_cast<float>(z) + 0.01f * static_cast<float>(a) + stripe;
            }
        }
    }
    float* stripeDevice = nullptr;
    float* paddedDevice = nullptr;
    float* tempA = nullptr;
    float* tempD = nullptr;
    float* approx = nullptr;
    float* cV = nullptr;
    float* cH = nullptr;
    float* cD = nullptr;
    float* packed = nullptr;
    cufftComplex* spectrum = nullptr;
    cufftHandle r2c = 0;
    cufftHandle c2r = 0;
    const int spectrumLength = angleCoeff / 2 + 1;
    const int vectorCount = stripeZ * widthCoeff;
    if (cudaMalloc(&stripeDevice, stripeInputCount * sizeof(float)) != cudaSuccess
        || cudaMalloc(&paddedDevice, paddedCount * sizeof(float)) != cudaSuccess
        || cudaMalloc(&tempA, paddedCount * sizeof(float)) != cudaSuccess
        || cudaMalloc(&tempD, paddedCount * sizeof(float)) != cudaSuccess
        || cudaMalloc(&approx, bandCount * sizeof(float)) != cudaSuccess
        || cudaMalloc(&cV, bandCount * sizeof(float)) != cudaSuccess
        || cudaMalloc(&cH, bandCount * sizeof(float)) != cudaSuccess
        || cudaMalloc(&cD, bandCount * sizeof(float)) != cudaSuccess
        || cudaMalloc(&packed, bandCount * sizeof(float)) != cudaSuccess
        || cudaMalloc(&spectrum, static_cast<size_t>(vectorCount) * spectrumLength * sizeof(cufftComplex)) != cudaSuccess)
    {
        std::cerr << "Failed to allocate stripe kernel smoke buffers\n";
        return 23;
    }
    if (cudaMemcpy(stripeDevice, stripeHost.data(), stripeInputCount * sizeof(float), cudaMemcpyHostToDevice) != cudaSuccess
        || !ct::launchPadStripeInput(stripeDevice, paddedDevice, stripeZ, stripeAngles, paddedAngles, stripeWidth, angleShift, nullptr)
        || !ct::launchDwtAxis1Db5(paddedDevice, tempA, tempD, stripeZ, paddedAngles, stripeWidth, angleCoeff, anglePadded, nullptr)
        || !ct::launchDwtAxis2Db5(tempA, approx, cV, stripeZ, angleCoeff, stripeWidth, widthCoeff, widthPadded, nullptr)
        || !ct::launchDwtAxis2Db5(tempD, cH, cD, stripeZ, angleCoeff, stripeWidth, widthCoeff, widthPadded, nullptr)
        || !ct::launchPackSinogramColumnsForStripe(cV, packed, stripeZ, angleCoeff, widthCoeff, nullptr))
    {
        std::cerr << "Stripe FW CUDA smoke launch failed before FFT\n";
        return 24;
    }
    int n[1] = { angleCoeff };
    int inembed[1] = { angleCoeff };
    int onembed[1] = { spectrumLength };
    if (cufftPlanMany(&r2c, 1, n, inembed, 1, angleCoeff, onembed, 1, spectrumLength, CUFFT_R2C, vectorCount) != CUFFT_SUCCESS
        || cufftPlanMany(&c2r, 1, n, onembed, 1, spectrumLength, inembed, 1, angleCoeff, CUFFT_C2R, vectorCount) != CUFFT_SUCCESS
        || cufftExecR2C(r2c, reinterpret_cast<cufftReal*>(packed), spectrum) != CUFFT_SUCCESS
        || !ct::launchDampStripeSpectrum(spectrum, vectorCount, spectrumLength, angleCoeff, 2.0f, nullptr)
        || cufftExecC2R(c2r, spectrum, reinterpret_cast<cufftReal*>(packed)) != CUFFT_SUCCESS
        || !ct::launchUnpackSinogramColumnsForStripe(packed, cV, stripeZ, angleCoeff, widthCoeff, nullptr)
        || !ct::launchIdwtAxis2Db5(cH, cD, tempD, stripeZ, angleCoeff, widthCoeff, stripeWidth, nullptr)
        || !ct::launchIdwtAxis2Db5(approx, cV, tempA, stripeZ, angleCoeff, widthCoeff, stripeWidth, nullptr)
        || !ct::launchIdwtAxis1Db5(tempA, tempD, paddedDevice, stripeZ, angleCoeff, stripeWidth, paddedAngles, nullptr)
        || !ct::launchCropStripeOutput(paddedDevice, stripeDevice, stripeZ, stripeAngles, paddedAngles, stripeWidth, angleShift, nullptr)
        || cudaDeviceSynchronize() != cudaSuccess)
    {
        std::cerr << "Stripe FW CUDA smoke failed after FFT\n";
        return 25;
    }
    std::vector<float> stripeOut(stripeInputCount);
    if (cudaMemcpy(stripeOut.data(), stripeDevice, stripeInputCount * sizeof(float), cudaMemcpyDeviceToHost) != cudaSuccess)
    {
        std::cerr << "Failed to download stripe smoke output\n";
        return 26;
    }
    for (float value : stripeOut)
    {
        if (!std::isfinite(value))
        {
            std::cerr << "Stripe smoke output contained non-finite value\n";
            return 27;
        }
    }
    if (r2c != 0) { cufftDestroy(r2c); }
    if (c2r != 0) { cufftDestroy(c2r); }
    cudaFree(stripeDevice);
    cudaFree(paddedDevice);
    cudaFree(tempA);
    cudaFree(tempD);
    cudaFree(approx);
    cudaFree(cV);
    cudaFree(cH);
    cudaFree(cD);
    cudaFree(packed);
    cudaFree(spectrum);

    std::cout << "ct_workstation_tests passed\n";
    return 0;
}
