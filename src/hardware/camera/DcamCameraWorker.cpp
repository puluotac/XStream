// BL13HB implements the existing Qt camera worker contract with DCAM-API 4.
// The Pvcam* value type names are retained for the shared acquisition pipeline.
#include "hardware/camera/PvcamCameraWorker.h"
#include "core/io/ImageFileIo.h"
#include "core/acq/GratingLink.h"

#include <QElapsedTimer>
#include <QFileInfo>
#include <chrono>
#include <cmath>
#include <stdexcept>

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#define DCAMAPI_VER 4000
#define DCAMAPI_VERMIN 4000
#include <dcamapi4.h>
#include <dcamprop.h>

namespace ct
{
namespace
{
constexpr int liveRing = 8;
constexpr auto timingSource = "dcam_camera_timestamp";

[[noreturn]] void fail(const QString& message)
{
    throw std::runtime_error(message.toStdString());
}

void check(DCAMERR code, const char* operation)
{
    if (failed(code))
        fail(QStringLiteral("DCAM %1 failed (0x%2).").arg(operation).arg(quint32(code), 8, 16, QChar('0')));
}

qint64 steadyNs()
{
    using namespace std::chrono;
    return duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count();
}

double seconds(const PvcamCaptureSettings& s)
{
    switch (s.exposureUnit) {
    case PvcamExposureUnit::Microseconds: return s.exposureValue / 1e6;
    case PvcamExposureUnit::Milliseconds: return s.exposureValue / 1e3;
    case PvcamExposureUnit::Seconds: return s.exposureValue;
    }
    return 0;
}

void saveFrame(const PvcamCaptureSettings& s, const CameraFrame& frame)
{
    const QString path = s.singleFramePath.isEmpty()
        ? QDir(s.outputDir).filePath(QStringLiteral("%1%2.tiff")
            .arg(s.filePrefix).arg(frame.frameIndex, std::clamp(s.filePadding, 1, 12), 10, QChar('0')))
        : s.singleFramePath;
    QString error;
    if (!QDir().mkpath(QFileInfo(path).absolutePath()) || !writeImageFile(path, frame.image, &error))
        fail(QStringLiteral("Cannot save %1: %2").arg(path, error));
}
} // namespace

// All handles belong to the camera thread. The UI only sets atomics, never
// closes a handle underneath a wait. Unwind in reverse order on every error.
class DcamSession final
{
public:
    DcamSession() = default;
    DcamSession(const DcamSession&) = delete;
    DcamSession& operator=(const DcamSession&) = delete;

    ~DcamSession()
    {
        if (running_) dcamcap_stop(handle_);
        if (allocated_) dcambuf_release(handle_);
        if (wait_) dcamwait_close(wait_);
        if (handle_) dcamdev_close(handle_);
        if (initialized_) dcamapi_uninit();
    }

    void open()
    {
        DCAMAPI_INIT init{};
        init.size = sizeof(init);
        check(dcamapi_init(&init), "initialize");
        initialized_ = true;
        if (init.iDeviceCount != 1)
            fail(QStringLiteral("Expected one ORCA-Flash4.0 V3, found %1. Check USB3 and camera power.")
                .arg(init.iDeviceCount));
        DCAMDEV_OPEN device{};
        device.size = sizeof(device);
        check(dcamdev_open(&device), "open (close any other camera application)");
        handle_ = device.hdcam;
        char text[256]{};
        DCAMDEV_STRING model{};
        model.size = sizeof(model);
        model.iString = DCAM_IDSTR_MODEL;
        model.text = text;
        model.textbytes = sizeof(text);
        check(dcamdev_getstring(handle_, &model), "read camera model");
        if (QString::fromLatin1(text).trimmed() != "C13440-20CU")
            fail("Unexpected camera model. BL13HB requires C13440-20CU.");
        DCAMDEV_STRING bus{};
        bus.size = sizeof(bus);
        bus.iString = DCAM_IDSTR_BUS;
        bus.text = text;
        bus.textbytes = sizeof(text);
        check(dcamdev_getstring(handle_, &bus), "read camera bus");
        if (!QString::fromLatin1(text).trimmed().startsWith("USB3", Qt::CaseInsensitive))
            fail("BL13HB CT16 requires the validated USB3 path. Camera Link needs its own timing profile.");
    }

    void configure(const PvcamCaptureSettings& s, int buffers)
    {
        if (s.roiX != camera::offset(s.roiX) || s.roiY != camera::offset(s.roiY)
            || s.roiWidth != camera::size(s.roiWidth, s.roiX)
            || s.roiHeight != camera::size(s.roiHeight, s.roiY))
            fail("Invalid ORCA ROI. Use Apply ROI for 4-pixel alignment inside 2048 x 2048.");
        set(DCAM_IDPROP_TRIGGERSOURCE, DCAMPROP_TRIGGERSOURCE__INTERNAL, "internal trigger");
        set(DCAM_IDPROP_SENSORMODE, DCAMPROP_SENSORMODE__AREA, "normal area");
        set(DCAM_IDPROP_TRIGGER_MODE, DCAMPROP_TRIGGER_MODE__NORMAL, "normal trigger");
        plan = orca::plan(seconds(s) * 1000.0, s.roiWidth, s.roiHeight);
        readout = {};
        set(DCAM_IDPROP_READOUTSPEED, plan.standard ? 2 : 1, "readout speed");
        if (plan.pulse) {
            set(DCAM_IDPROP_TRIGGERSOURCE, DCAMPROP_TRIGGERSOURCE__MASTERPULSE, "master pulse");
            set(DCAM_IDPROP_MASTERPULSE_MODE, DCAMPROP_MASTERPULSE_MODE__CONTINUOUS, "continuous pulse");
            set(DCAM_IDPROP_TRIGGERACTIVE, DCAMPROP_TRIGGERACTIVE__EDGE, "edge trigger");
            set(DCAM_IDPROP_TRIGGER_GLOBALEXPOSURE, DCAMPROP_TRIGGER_GLOBALEXPOSURE__DELAYED, "rolling exposure");
            set(DCAM_IDPROP_TRIGGERDELAY, 0, "trigger delay");
        }
        set(DCAM_IDPROP_BINNING, 1, "1x1 binning");
        set(DCAM_IDPROP_SUBARRAYMODE, DCAMPROP_MODE__OFF, "reset subarray");
        // Clear the previous offsets before enlarging a cropped region.
        set(DCAM_IDPROP_SUBARRAYHPOS, 0, "clear X");
        set(DCAM_IDPROP_SUBARRAYVPOS, 0, "clear Y");
        set(DCAM_IDPROP_SUBARRAYHSIZE, s.roiWidth, "ROI width");
        set(DCAM_IDPROP_SUBARRAYVSIZE, s.roiHeight, "ROI height");
        set(DCAM_IDPROP_SUBARRAYHPOS, s.roiX, "ROI X");
        set(DCAM_IDPROP_SUBARRAYVPOS, s.roiY, "ROI Y");
        if (s.roiWidth != camera::extent || s.roiHeight != camera::extent)
            set(DCAM_IDPROP_SUBARRAYMODE, DCAMPROP_MODE__ON, "enable subarray");
        set(DCAM_IDPROP_BITSPERCHANNEL, 16, "16-bit readout");
        set(DCAM_IDPROP_IMAGE_PIXELTYPE, DCAM_PIXELTYPE_MONO16, "MONO16");
        width = int(get(DCAM_IDPROP_IMAGE_WIDTH));
        height = int(get(DCAM_IDPROP_IMAGE_HEIGHT));
        if (width != s.roiWidth || height != s.roiHeight || get(DCAM_IDPROP_SUBARRAYHPOS) != s.roiX
            || get(DCAM_IDPROP_SUBARRAYVPOS) != s.roiY || get(DCAM_IDPROP_IMAGE_ROWBYTES) < width * 2)
            fail("DCAM readback does not match the requested ROI.");

        DCAMPROP_ATTR attr{};
        attr.cbSize = sizeof(attr);
        attr.iProp = DCAM_IDPROP_EXPOSURETIME;
        check(dcamprop_getattr(handle_, &attr), "exposure range");
        double exposure = seconds(s);
        if (!std::isfinite(exposure) || exposure <= 0 || exposure > attr.valuemax + 1e-8)
            fail(QStringLiteral("Exposure outside supported range. Maximum %1 s.").arg(attr.valuemax));
        // ORCA rounds to a sensor line. Short exposures below the current
        // subarray's lower limit must not be silently used for calibrated CT.
        if (exposure < attr.valuemin * 0.99)
            fail(QStringLiteral("Exposure too short for this ROI. Minimum %1 us.").arg(attr.valuemin * 1e6, 0, 'f', 1));
        exposure = std::clamp(exposure, attr.valuemin, attr.valuemax);
        check(dcamprop_setgetvalue(handle_, DCAM_IDPROP_EXPOSURETIME, &exposure), "set exposure");
        if (plan.pulse) {
            const int us = orca::pulseIntervalUs(get(DCAM_IDPROP_TIMING_MINTRIGGERINTERVAL));
            if (us == 0) fail("DCAM reported an invalid minimum trigger interval.");
            double period = us / 1e6;
            check(dcamprop_setgetvalue(handle_, DCAM_IDPROP_MASTERPULSE_INTERVAL, &period), "pulse interval");
            const double actualUs = get(DCAM_IDPROP_MASTERPULSE_INTERVAL) * 1e6;
            if (!std::isfinite(actualUs) || std::abs(actualUs - us) > 0.1)
                fail("DCAM did not accept the calculated master pulse interval.");
            readout.pulseUs = us;
        }
        exposureMs = get(DCAM_IDPROP_EXPOSURETIME) * 1000.0;
        readout.lineUs = get(DCAM_IDPROP_INTERNAL_LINEINTERVAL) * 1e6;
        readout.readoutMs = get(DCAM_IDPROP_TIMING_READOUTTIME) * 1e3;
        readout.minTriggerMs = get(DCAM_IDPROP_TIMING_MINTRIGGERINTERVAL) * 1e3;
        if (!readout.matches(plan) || get(DCAM_IDPROP_TIMING_EXPOSURE) != DCAMPROP_TIMING_EXPOSURE__ROLLING
            || get(DCAM_IDPROP_TRIGGERSOURCE) != (plan.pulse ? DCAMPROP_TRIGGERSOURCE__MASTERPULSE
                                                           : DCAMPROP_TRIGGERSOURCE__INTERNAL))
            fail("Unexpected DCAM readout or trigger timing. Check normal area mode.");
        if (s.calibratedExposureMs > 0.0 && (std::abs(s.calibratedExposureMs - exposureMs) > 0.00001
            || s.calibratedReadout.pulseUs != readout.pulseUs
            || std::abs(s.calibratedReadout.lineUs - readout.lineUs) > 0.00001
            || std::abs(s.calibratedReadout.readoutMs - readout.readoutMs) > 0.00001))
            fail("ORCA exposure or row timing changed. Run Calibrate Timing again.");
        nativeTiming = get(DCAM_IDPROP_TIMESTAMP_PRODUCER) == DCAMPROP_TIMESTAMP_PRODUCER__IMAGINGDEVICE
            && get(DCAM_IDPROP_FRAMESTAMP_PRODUCER) == DCAMPROP_FRAMESTAMP_PRODUCER__IMAGINGDEVICE;
        readoutSpeed = int(get(DCAM_IDPROP_READOUTSPEED));
        ring = buffers;
        unread = peak = 0;
        DCAMWAIT_OPEN w{};
        w.size = sizeof(w);
        w.hdcam = handle_;
        check(dcamwait_open(&w), "open wait handle");
        wait_ = w.hwait;
        check(dcambuf_alloc(handle_, ring), "allocate frame ring");
        allocated_ = true;
    }

    void releaseBuffers()
    {
        stop();
        if (allocated_) {
            check(dcambuf_release(handle_), "release buffers");
            allocated_ = false;
        }
        if (wait_) {
            check(dcamwait_close(wait_), "close wait handle");
            wait_ = nullptr;
        }
    }

    QString description() const
    {
        return QStringLiteral("ORCA %1x%2 | 16-bit | %3 ms | %4")
            .arg(width).arg(height).arg(exposureMs, 0, 'f', 4)
            .arg(plan.standard ? QStringLiteral("Standard") : QStringLiteral("Slow"));
    }

    QString timingDescription(int y) const
    {
        return QStringLiteral("Line %1 us, estimated row span %2 ms, %3.")
            .arg(readout.lineUs, 0, 'f', 4)
            .arg(readout.estimatedRowSpanMs(y, height), 0, 'f', 4)
            .arg(plan.pulse ? QStringLiteral("master pulse %1 us").arg(readout.pulseUs)
                            : QStringLiteral("internal timing"));
    }

    void checkPulse(qint64 deltaNs) const
    {
        if (plan.pulse && !orca::validPulsePeriod(deltaNs, readout.pulseUs))
            fail(QStringLiteral("ORCA pulse mismatch: expected %1 us, observed %2 us. Check trigger interval.")
                .arg(readout.pulseUs).arg(deltaNs / 1000.0, 0, 'f', 3));
    }

    void start(bool single)
    {
        check(dcamcap_start(handle_, single ? DCAMCAP_START_SNAP : DCAMCAP_START_SEQUENCE), "start capture");
        running_ = true;
        retrieved_ = 0;
    }

    void stop()
    {
        if (!running_) return;
        const auto err = dcamcap_stop(handle_);
        if (err != DCAMERR_NOTBUSY) check(err, "stop capture");
        running_ = false;
    }

    // Drain every slot for recorded sequences. Live can skip to the newest
    // slot and only copies at the display cadence. No SDK pointer escapes.
    bool next(const std::atomic_bool& stopRequested, bool latest)
    {
        QElapsedTimer timer;
        timer.start();
        while (!stopRequested.load()) {
            DCAMCAP_TRANSFERINFO info{};
            info.size = sizeof(info);
            info.iKind = DCAMCAP_TRANSFERKIND_FRAME;
            check(dcamcap_transferinfo(handle_, &info), "transfer info");
            if (info.nFrameCount > retrieved_) {
                int pending = info.nFrameCount - retrieved_;
                peak = std::max(peak, pending);
                if (!latest && pending > ring)
                    fail(QStringLiteral("DCAM ring overrun: %1 unread, %2 slots.").arg(pending).arg(ring));
                if (latest) pending = 1;
                slot_ = (info.nNewestFrameIndex + ring - pending + 1) % ring;
                unread = pending - 1;
                retrieved_ = info.nFrameCount - unread;
                return true;
            }
            if (timer.elapsed() > exposureMs + 3000.0)
                fail("DCAM frame timeout. Check USB3 connection and camera power.");
            DCAMWAIT_START w{};
            w.size = sizeof(w);
            w.eventmask = DCAMWAIT_CAPEVENT_FRAMEREADY;
            w.timeout = 80;
            const auto err = dcamwait_start(wait_, &w);
            if (err != DCAMERR_TIMEOUT) check(err, "wait for frame");
        }
        return false;
    }

    CameraFrame copy(qint64 index, FrameBufferPool* pool = nullptr)
    {
        CameraFrame frame;
        frame.frameIndex = index;
        frame.timestampMs = QDateTime::currentMSecsSinceEpoch();
        frame.width = width;
        frame.height = height;
        frame.cvType = CV_16UC1;
        frame.bitDepth = 16;
        frame.bytesPerPixel = 2;
        frame.strideBytes = width * 2;
        DCAMBUF_FRAME data{};
        data.size = sizeof(data);
        data.iFrame = slot_;
        data.width = width;
        data.height = height;
        data.rowbytes = frame.strideBytes;
        if (pool) {
            frame.bufferLease = pool->tryAcquire();
            if (!frame.bufferLease) fail("Camera frame pool exhausted. Check writer throughput.");
            data.buf = frame.bufferLease->data();
        } else {
            frame.image.create(height, width, CV_16UC1);
            data.buf = frame.image.data;
        }
        check(dcambuf_copyframe(handle_, &data), "copy frame");
        if (data.width != width || data.height != height || data.rowbytes != frame.strideBytes
            || data.type != DCAM_PIXELTYPE_MONO16)
            fail("Unexpected DCAM frame layout.");
        frame.deviceFrameNumber = quint32(data.framestamp);
        frame.bofTimestampNs = qint64(data.timestamp.sec) * 1000000000LL
            + qint64(data.timestamp.microsec) * 1000LL;
        // API supplies a single timestamp. Do not invent a hardware EOF.
        frame.timingSource = nativeTiming ? timingSource : "dcam_driver_timestamp";
        return frame;
    }

    orca::Plan plan;
    orca::Readout readout;
    int width = 0, height = 0, ring = 0, unread = 0, peak = 0, readoutSpeed = 0;
    double exposureMs = 0;
    bool nativeTiming = false;

private:
    double get(int id) const
    {
        double value = 0;
        check(dcamprop_getvalue(handle_, id, &value), "read property");
        return value;
    }

    void set(int id, int value, const char* label)
    {
        if (get(id) != value) check(dcamprop_setvalue(handle_, id, value), label);
        if (get(id) != value) fail(QStringLiteral("DCAM rejected %1.").arg(label));
    }

    HDCAM handle_ = nullptr;
    HDCAMWAIT wait_ = nullptr;
    bool initialized_ = false, running_ = false, allocated_ = false;
    int slot_ = -1, retrieved_ = 0;
};

PvcamCameraWorker::PvcamCameraWorker(QObject* parent) : QObject(parent)
{
    qRegisterMetaType<CameraFrame>("ct::CameraFrame");
    qRegisterMetaType<PvcamCaptureSettings>("ct::PvcamCaptureSettings");
    qRegisterMetaType<PvcamTimingCalibrationSettings>("ct::PvcamTimingCalibrationSettings");
    qRegisterMetaType<PvcamTimingCalibrationResult>("ct::PvcamTimingCalibrationResult");
    qRegisterMetaType<ContinuousTimingStats>("ct::ContinuousTimingStats");
}

PvcamCameraWorker::~PvcamCameraWorker() = default;

void PvcamCameraWorker::warmOpen()
{
    emit cameraStateChanged("Ready (open on demand)");
}

void PvcamCameraWorker::stopCapture()
{
    stopRequested_.store(true);
}

void PvcamCameraWorker::shutdown()
{
    stopCapture();
    endPreparedCapture();
    restartSession_.reset();
    framePool_.clear();
}

void PvcamCameraWorker::setContinuousFrameSink(ContinuousFrameSink* sink)
{
    continuousFrameSink_ = sink;
}

void PvcamCameraWorker::armContinuousFrameGate()
{
    continuousGateArmSteadyNs_.store(steadyNs());
    continuousGateArmed_.store(true);
}

bool PvcamCameraWorker::ensureFramePool(qsizetype bytes, int capacity, QString* error)
{
    const auto stats = framePool_.stats();
    if (stats.frameBytes == bytes && stats.capacity == capacity) {
        framePool_.resetPeak();
        return true;
    }
    return framePool_.configure(bytes, capacity, true, error);
}

void PvcamCameraWorker::startCapture(const PvcamCaptureSettings& s)
{
    if (preparedSession_) {
        emit captureFinished(false, "Prepared acquisition is active.");
        return;
    }
    if (!s.previewOnly) stopRequested_.store(false);
    if (shuttingDown_.load()) return;
    previewPending_.store(false);
    qint64 count = 0;
    try {
        emit cameraStateChanged("Opening ORCA...");
        // A live exposure/ROI edit only needs a new buffer layout. A normal
        // Close Live releases the device for other applications.
        auto device = std::move(restartSession_);
        if (!device) {
            device = std::make_unique<DcamSession>();
            device->open();
        }
        auto& session = *device;
        const bool single = !s.previewOnly && s.frameCount == 1;
        session.configure(s, single ? 1 : liveRing);
        emit logMessage("DCAM C13440-20CU: " + session.description() + ". " + session.timingDescription(s.roiY));
        if (!stopRequested_.load()) {
            session.start(single);
            emit cameraStateChanged((s.previewOnly ? "Live | " : "Snap | ") + session.description());
            QElapsedTimer timer;
            timer.start();
            qint64 last = -1;
            while ((s.previewOnly || count < s.frameCount) && session.next(stopRequested_, s.previewOnly)) {
                if (s.previewOnly && ((last >= 0 && timer.elapsed() - last < s.previewIntervalMs)
                    || previewPending_.exchange(true))) continue;
                auto frame = session.copy(count);
                frame.elapsedMs = timer.elapsed();
                if (s.saveRaw && !s.previewOnly) saveFrame(s, frame);
                last = timer.elapsed();
                ++count;
                emit frameReady(frame);
                emit captureStatsChanged(count, 0, count, 0);
            }
            session.stop();
        }
        if (s.previewOnly && restarting_.exchange(false)) {
            session.releaseBuffers();
            restartSession_ = std::move(device);
        }
    } catch (const std::exception& e) {
        restarting_.store(false);
        const QString error = QString::fromUtf8(e.what());
        emit cameraStateChanged("Error: " + error);
        emit captureFinished(false, error);
        return;
    }
    emit cameraStateChanged("Ready");
    emit captureFinished(s.previewOnly || count == s.frameCount, QStringLiteral("%1 frame(s)").arg(count));
}

void PvcamCameraWorker::beginPreparedCapture(const PvcamCaptureSettings& s)
{
    endPreparedCapture();
    stopRequested_.store(false);
    if (shuttingDown_.load()) return;
    try {
        auto prepared = std::make_unique<DcamSession>();
        prepared->open();
        prepared->configure(s, 1);
        QString error;
        if (!ensureFramePool(qsizetype(prepared->width) * prepared->height * 2,
                std::max(1, s.framePoolCapacity), &error)) fail(error);
        preparedSession_ = std::move(prepared);
        preparedFrameIndex_ = 0;
        emit cameraStateChanged("Ready | " + preparedSession_->description());
        emit preparedCaptureReady(true, preparedSession_->description());
    } catch (const std::exception& e) {
        emit cameraStateChanged("Error: " + QString::fromUtf8(e.what()));
        emit preparedCaptureReady(false, QString::fromUtf8(e.what()));
    }
}

void PvcamCameraWorker::captureGratingFrame(const QString& path)
{
    try {
        if (!preparedSession_ || stopRequested_.load()) fail("Grating capture not armed.");
        auto& session = *preparedSession_;
        session.start(true);
        if (!session.next(stopRequested_, false)) fail("Exposure cancelled.");
        const auto frame = session.copy(preparedFrameIndex_++);
        session.stop();
        if (stopRequested_.load()) fail("Grating capture cancelled.");
        const auto error = GratingLink::publish(path, frame.image);
        emit gratingFrameFinished(frame, error);
    } catch (const std::exception& e) {
        endPreparedCapture();
        emit gratingFrameFinished(CameraFrame{}, QString::fromUtf8(e.what()));
    }
}

void PvcamCameraWorker::capturePreparedFrame(int frameCount)
{
    try {
        if (!preparedSession_ || frameCount < 1) fail("No prepared ORCA capture.");
        auto& session = *preparedSession_;
        for (int i = 0; i < frameCount; ++i) {
            if (stopRequested_.load()) fail("Capture stopped.");
            session.start(true);
            if (!session.next(stopRequested_, false)) fail("Capture stopped.");
            CameraFrame frame = session.copy(preparedFrameIndex_++, &framePool_);
            session.stop();
            emit frameReady(frame);
        }
        emit preparedFrameBatchFinished(true, "ORCA batch complete.");
    } catch (const std::exception& e) {
        endPreparedCapture();
        emit preparedFrameBatchFinished(false, QString::fromUtf8(e.what()));
    }
}

void PvcamCameraWorker::endPreparedCapture()
{
    if (!preparedSession_) return;
    preparedSession_.reset();
    emit cameraStateChanged("Ready");
}

void PvcamCameraWorker::calibrateContinuousTiming(const PvcamTimingCalibrationSettings& s)
{
    PvcamTimingCalibrationResult result;
    stopRequested_.store(false);
    if (shuttingDown_.load()) return;
    try {
        if (preparedSession_) fail("Prepared acquisition is active.");
        emit cameraStateChanged("Measuring DCAM timing...");
        DcamSession session;
        session.open();
        PvcamCaptureSettings capture;
        capture.exposureValue = s.exposureValue;
        capture.exposureUnit = s.exposureUnit;
        capture.roiX = s.roiX;
        capture.roiY = s.roiY;
        capture.roiWidth = s.roiWidth;
        capture.roiHeight = s.roiHeight;
        session.configure(capture, std::clamp(s.ringFrameCount, 8, 64));
        if (!session.nativeTiming) fail("ORCA device timestamps and frame stamps are required.");
        result.cameraName = "Hamamatsu ORCA-Flash4.0 V3";
        result.cameraPartNumber = "C13440-20CU";
        result.timingSource = timingSource;
        result.exposureMs = session.exposureMs;
        result.roiX = s.roiX;
        result.roiY = s.roiY;
        result.roiWidth = session.width;
        result.roiHeight = session.height;
        result.bitDepth = 16;
        result.readout = session.readout;
        result.readoutMode = session.plan.readoutName();
        result.readoutPort = "USB3";
        result.readoutSpeed = QString::number(session.readoutSpeed);
        result.triggerMode = session.plan.triggerName();
        QVector<TimingSample> samples;
        const int warmup = std::max(0, s.warmupFrames);
        const int n = std::max(3, s.sampleFrames);
        session.start(false);
        for (int i = 0; i < warmup + n; ++i) {
            if (!session.next(stopRequested_, false)) fail("Calibration stopped.");
            const auto frame = session.copy(i);
            if (i >= warmup) {
                if (!samples.isEmpty()) session.checkPulse(frame.bofTimestampNs - samples.last().timestampNs);
                samples.append({frame.deviceFrameNumber, frame.bofTimestampNs, 0});
            }
        }
        session.stop();
        result.analysis = analyzeTimingSamples(samples);
        if (!result.analysis.valid) fail(result.analysis.error);
        if (result.analysis.droppedFrames) fail("Frame gap during calibration.");
        result.ok = true;
        result.message = QStringLiteral("DCAM: %1 camera timestamps, %2 ms/frame, %3 fps")
            .arg(n).arg(result.analysis.fittedPeriodMs, 0, 'f', 6)
            .arg(result.analysis.rawFrameRateFps, 0, 'f', 3) + ". " + session.timingDescription(s.roiY);
    } catch (const std::exception& e) {
        result.message = QString::fromUtf8(e.what());
    }
    emit cameraStateChanged(result.ok ? QStringLiteral("Ready") : "Error: " + result.message);
    emit timingCalibrationFinished(result);
}

void PvcamCameraWorker::startContinuousCapture(const PvcamCaptureSettings& s)
{
    stopRequested_.store(false);
    if (shuttingDown_.load()) return;
    continuousGateArmed_.store(false);
    auto* sink = continuousFrameSink_;
    ContinuousTimingTracker tracker;
    const int stride = std::max(1, s.rawFrameStride);
    tracker.reset(s.baselineRawFramePeriodMs, stride);
    qint64 raw = 0, kept = 0;
    bool started = false, ok = false;
    QString message;
    auto publish = [&](bool final) {
        const auto timing = tracker.snapshot(final);
        const auto pool = framePool_.stats();
        emit continuousTimingStatsChanged(timing);
        emit continuousStatsChanged(raw, kept, raw - kept, timing.deviceDroppedFrames, pool.inUse, pool.peakInUse);
        emit captureStatsChanged(kept, pool.inUse, raw, timing.deviceDroppedFrames);
    };
    try {
        if (preparedSession_) fail("End prepared capture first.");
        if (s.frameCount < 1 || s.frameIntervalMs > 0 || !s.selectedFrameIndices.isEmpty())
            fail("DCAM continuous acquisition requires a positive count and fixed frame stride.");
        DcamSession session;
        session.open();
        session.configure(s, std::clamp(s.ringFrameCount, 8, 192));
        if (!session.nativeTiming) fail("Continuous mode requires camera timestamps and frame stamps.");
        QString error;
        if (!ensureFramePool(qsizetype(session.width) * session.height * 2,
                std::max(1, s.framePoolCapacity), &error)) fail(error);
        session.start(false);
        const auto startedNs = steadyNs();
        started = true;
        emit cameraStateChanged("Continuous | " + session.description());
        emit continuousIntervalStrategyResolved("device_frame_stride", "DCAM frame stamp");
        emit continuousCaptureStarted(true, "ORCA sequence started.");
        qint64 firstStamp = -1, firstTime = 0, previousTime = 0;
        const qint64 delayNs = qRound64(s.firstKeepDelayMs * 1e6);
        while (kept < s.frameCount && session.next(stopRequested_, false)) {
            if (s.rawFrameLimit > 0 && raw >= s.rawFrameLimit) fail("Raw frame limit reached.");
            auto frame = session.copy(raw, &framePool_);
            const auto stamp = frame.deviceFrameNumber;
            const auto ns = frame.bofTimestampNs;
            const auto observation = tracker.observeRaw(stamp, ns);
            if (observation != ContinuousTimingObservation::Accepted) {
                const auto stats = tracker.snapshot();
                fail(QStringLiteral("DCAM timing error %1: raw index %2, stamp %3 after %4, timestamp %5, backlog %6.")
                    .arg(int(observation)).arg(raw).arg(stamp).arg(stats.previousDeviceFrame)
                    .arg(ns).arg(session.unread));
            }
            if (raw > 0) session.checkPulse(ns - previousTime);
            previousTime = ns;
            ++raw;
            if (firstStamp < 0 && (!s.waitForFrameGate || continuousGateArmed_.load())) {
                const auto gate = s.waitForFrameGate ? continuousGateArmSteadyNs_.load() : startedNs;
                if (steadyNs() - gate >= delayNs) {
                    firstStamp = stamp;
                    firstTime = ns;
                }
            }
            if (firstStamp >= 0 && (stamp - firstStamp) % stride == 0) {
                if (tracker.markKept(stamp, ns) != ContinuousTimingObservation::Accepted)
                    fail("DCAM kept frame stride violation.");
                frame.logicalIndex = kept;
                frame.elapsedMs = double(ns - firstTime) / 1e6;
                if (sink) {
                    if (!sink->submitContinuousFrame(frame, &error)) fail(error);
                } else {
                    emit frameReady(frame);
                }
                ++kept;
            }
            if (raw == 1 || raw % 8 == 0 || kept == s.frameCount) {
                emit continuousRingStatsChanged(session.unread, session.ring, session.peak);
                publish(false);
            }
        }
        session.stop();
        ok = kept == s.frameCount;
        message = QStringLiteral("ORCA %1: %2 raw, %3 kept, stride %4.")
            .arg(ok ? "complete" : "stopped").arg(raw).arg(kept).arg(stride);
    } catch (const std::exception& e) {
        message = QString::fromUtf8(e.what());
    }
    publish(true);
    emit cameraStateChanged(ok || stopRequested_.load() ? QStringLiteral("Ready") : "Error: " + message);
    if (!started) emit continuousCaptureStarted(false, message);
    if (sink) sink->continuousCaptureFinished(ok, message);
    emit captureFinished(ok, message);
}
} // namespace ct
