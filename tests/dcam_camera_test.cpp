// Deliberately not a CTest: acquires images from the local ORCA when invoked.
#include "hardware/camera/PvcamCameraWorker.h"
#include "core/io/ImageFileIo.h"

#include <QCoreApplication>
#include <QTemporaryDir>
#include <cmath>
#include <QDebug>
#include <stdexcept>
using namespace ct;

static void require(bool test, const char* message)
{
    if (!test) throw std::runtime_error(message);
}

class TestSink : public ContinuousFrameSink
{
public:
    bool submitContinuousFrame(const CameraFrame& f, QString* error) override
    {
        if (f.logicalIndex != received || f.width != 2048 || f.height != 2048 ||
            f.bitDepth != 16 || !f.bufferLease || f.bufferLease->size() != 2048 * 2048 * 2 ||
            (received && (f.deviceFrameNumber != stamp + 2 || f.bofTimestampNs <= time))) {
            *error = "Invalid image or stride";
            return false;
        }
        stamp = f.deviceFrameNumber;
        time = f.bofTimestampNs;
        ++received;
        return true;
    }
    void continuousCaptureFinished(bool ok, const QString&) override { complete = ok; }
    qint64 stamp = -1, time = -1, received = 0;
    bool complete = false;
};

int main(int argc, char** argv)
{
    QCoreApplication app(argc, argv);
    if (!app.arguments().contains("--use-connected-orca")) return 2;
    try {
        QTemporaryDir tmp;
        require(tmp.isValid(), "No temporary directory");
        PvcamCameraWorker worker;
        PvcamCaptureSettings s;
        bool ok = false;
        bool valid = true;
        bool prepared = false;
        int frames = 0;
        cv::Mat last;
        qint64 stamp = -1, timestamp = -1;
        QObject::connect(&worker, &PvcamCameraWorker::logMessage, [](const QString& text) { qInfo().noquote() << text; });
        auto finished = [&](bool success, const QString& text) {
            qInfo().noquote() << success << text;
            ok = success;
        };
        QObject::connect(&worker, &PvcamCameraWorker::captureFinished, finished);
        QObject::connect(&worker, &PvcamCameraWorker::preparedCaptureReady, finished);
        QObject::connect(&worker, &PvcamCameraWorker::preparedFrameBatchFinished, finished);
        QObject::connect(&worker, &PvcamCameraWorker::frameReady, [&](const CameraFrame& f) {
            ++frames;
            valid &= f.width == s.roiWidth && f.height == s.roiHeight && f.cvType == CV_16UC1 &&
                f.strideBytes == s.roiWidth * 2 && f.bitDepth == 16 && f.bofTimestampNs > 0;
            if (prepared) valid &= f.bufferLease && f.frameIndex == frames - 1;
            else {
                last = f.image;
                valid &= !last.empty() && last.type() == CV_16UC1;
            }
            if (s.previewOnly) {
                worker.previewConsumed();
                valid &= stamp < f.deviceFrameNumber && timestamp < f.bofTimestampNs;
                stamp = f.deviceFrameNumber;
                timestamp = f.bofTimestampNs;
                if (frames == 12) worker.stopCapture();
            }
        });
        s.frameCount = 1;
        s.previewOnly = true;
        s.previewIntervalMs = 50;
        worker.prepareLiveRequest();
        worker.startCapture(s);
        require(ok && valid && frames == 12, "Live/stop failed");
        s.previewOnly = false;
        s.saveRaw = true;
        s.singleFramePath = tmp.filePath("frame.tiff");
        s.roiX = 404; s.roiY = 608; s.roiWidth = 640; s.roiHeight = 480;
        s.exposureUnit = PvcamExposureUnit::Microseconds;
        s.exposureValue = 4500;
        frames = 0;
        worker.startCapture(s);
        require(ok && valid && frames == 1, "ROI Snap failed");
        auto saved = readImageFile(s.singleFramePath);
        require(saved.type() == CV_16UC1 && saved.size() == last.size() &&
            cv::norm(saved, last, cv::NORM_INF) == 0, "TIFF differs from original");
        s.roiX = 405;
        worker.startCapture(s);
        require(!ok && frames == 1, "Unaligned ROI accepted");
        s = PvcamCaptureSettings{};
        s.framePoolCapacity = 8;
        s.ringFrameCount = 16;
        s.exposureValue = 1;
        s.frameCount = 1;
        frames = 0;
        worker.startCapture(s);
        require(ok && valid && frames == 1, "Short exposure failed");
        s.exposureValue = 10;
        prepared = true;
        frames = 0;
        worker.beginPreparedCapture(s);
        require(ok, "Prepare failed");
        worker.capturePreparedFrame(3);
        worker.endPreparedCapture();
        require(ok && valid && frames == 3, "Prepared sequence failed");
        PvcamTimingCalibrationResult timing;
        QObject::connect(&worker, &PvcamCameraWorker::timingCalibrationFinished,
            [&](const PvcamTimingCalibrationResult& r) { timing = r; qInfo().noquote() << r.message; });
        worker.calibrateContinuousTiming({});
        require(timing.ok && timing.analysis.valid && !timing.analysis.droppedFrames, "Calibration failed");
        require(timing.readout.pulseUs == 33334 && timing.readoutSpeed == "2"
            && std::abs(timing.readout.estimatedRowSpanMs(0, 2048) - 9.96848) < 0.01,
            "Expected standard scan, 30 Hz pacing and short row span");
        s.calibratedReadout = timing.readout;
        s.calibratedExposureMs = timing.exposureMs;
        TestSink sink;
        worker.setContinuousFrameSink(&sink);
        s.rawFrameStride = 2;
        s.frameCount = 48;
        s.baselineRawFramePeriodMs = timing.analysis.fittedPeriodMs;
        worker.startContinuousCapture(s);
        worker.setContinuousFrameSink(nullptr);
        require(ok && sink.complete && sink.received == 48, "Continuous stride failed");
        auto stale = s;
        stale.calibratedReadout.pulseUs = 0;
        stale.frameCount = 1;
        worker.startContinuousCapture(stale);
        require(!ok, "Mismatched timing profile was accepted");
        PvcamTimingCalibrationSettings calibration;
        calibration.exposureValue = 24;
        worker.calibrateContinuousTiming(calibration);
        require(timing.ok && timing.readout.pulseUs > 33334
            && timing.readout.pulseUs >= timing.readout.minTriggerMs * 1000
            && std::abs(timing.analysis.fittedPeriodMs * 1000 - timing.readout.pulseUs) < 50,
            "Adaptive edge trigger period failed");
        calibration.exposureValue = 35;
        worker.calibrateContinuousTiming(calibration);
        require(timing.ok && timing.readout.pulseUs == 0 && timing.readoutSpeed == "2"
            && std::abs(timing.analysis.fittedPeriodMs - timing.exposureMs) < 0.05,
            "Long exposure free-run failed");
        worker.shutdown();
        qInfo() << "PASS: live, stop, ROI, TIFF equality, invalid ROI recovery, prepared, timing, 2D stride, stale profile, adaptive pulse and long exposure";
        return 0;
    } catch (const std::exception& e) {
        qCritical() << e.what();
        return 1;
    }
}
