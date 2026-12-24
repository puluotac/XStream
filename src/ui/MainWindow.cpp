#include "hardware/kohzu/S7Axes.h"
#include "hardware/kohzu/S5Axes.h"
#include <QMessageBox>
#include "core/io/ReconstructionRecord.h"
#include "ui/MainWindow.h"

#include "core/common/PreviewSliceRenderer.h"
#include "core/io/ImageFileIo.h"
#include "core/acq/GratingLink.h"
#include "ui/ContrastHistogramWidget.h"
#include "ui/ZoomPanImageView.h"

#include <QAbstractSpinBox>
#include <QCloseEvent>
#include <QCheckBox>
#include <QComboBox>
#include <QCoreApplication>
#include <QDoubleSpinBox>
#include <QDir>
#include <QEvent>
#include <QFileDialog>
#include <QFileInfo>
#include <QFile>
#include <QFormLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QImage>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QListWidgetItem>
#include <QMetaObject>
#include <QDateTime>
#include <QPixmap>
#include <QProgressBar>
#include <QPushButton>
#include <QRegularExpression>
#include <QSaveFile>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QSizePolicy>
#include <QSlider>
#include <QSpinBox>
#include <QStringList>
#include <QSplitter>
#include <QTextEdit>
#include <QTabWidget>
#include <QTextStream>
#include <QTimer>
#include <QVBoxLayout>
#include <QWidget>

#include <cuda_runtime.h>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>
#include <thread>

namespace ct
{

namespace
{

#ifndef CT_STREAM_VERSION
#define CT_STREAM_VERSION "0.1.0-dev"
#endif

constexpr int kMotorSpeedColumnsLeftOffset = 70 + 78 + 34 + 8;
constexpr int kMotorSpeedColumnWidth = 92;
constexpr int kMotorSpeedColumnSpacing = 4;
constexpr int kMotorManualSpeedTable = s7::table;
constexpr int kCtStepSpeedTable = s7::table;
constexpr int kCtFlySpeedTable = s7::table;
constexpr int kKohzuSpeedPattern = 2;
constexpr qint64 kReconQueueCameraSettleMs = 1000;
constexpr int kPreviewClipCheckMaxSamples = 4096;
constexpr double kPreviewClipResetFraction = 0.995;
constexpr double kCtFlyLeadMarginDeg = 3.0;
constexpr int kCtTabStep = 0;
constexpr int kCtTabTiming = 1;
constexpr int kCtTabFly = 2;
constexpr int kCtTabTimeSeries = 3;
// Preserve burst headroom for long runs without pre-touching 7000 full
// frames for a short test. Leave room for in-flight writes and preview.
int timeSeriesPoolCapacity(int count)
{
    return std::clamp(std::min(count, 7000) + 32, kCtFramePoolCapacity, 7000);
}
// Current CT dataset format. These names are fixed; the scan manifest records
// acquisition facts and reconstruction.json records one reconstruction.
constexpr int kCtFilePadding = 7;
constexpr int kCtFirstFileIndex = 1;
const QString kCtTomoPrefix = QStringLiteral("Tomo_");
const QString kCtFlatPrefix = QStringLiteral("Flat_");
const QString kCtDarkPrefix = QStringLiteral("Dark_");
const QString kCtFileExtension = QStringLiteral("tif");
const QString kCtCor180FileName = QStringLiteral("alignment180.tif");
const QString kCtDefaultReconDirName = QStringLiteral("Recon");

bool previewWindowProducesClippedImage(const cv::Mat& image, const PreviewWindow& window)
{
    if (image.empty() || !window.isValid())
    {
        return false;
    }

    const int total = image.rows * image.cols;
    if (total <= 0)
    {
        return false;
    }

    const int stride = std::max(1, total / kPreviewClipCheckMaxSamples);
    int finiteCount = 0;
    int lowClipped = 0;
    int highClipped = 0;
    int index = 0;
    for (int y = 0; y < image.rows; ++y)
    {
        const float* row = image.ptr<float>(y);
        for (int x = 0; x < image.cols; ++x, ++index)
        {
            if ((index % stride) != 0)
            {
                continue;
            }
            const float value = row[x];
            if (!std::isfinite(value))
            {
                continue;
            }
            ++finiteCount;
            if (value <= window.lower)
            {
                ++lowClipped;
            }
            else if (value >= window.upper)
            {
                ++highClipped;
            }
        }
    }

    if (finiteCount < 64)
    {
        return false;
    }

    const double lowFraction = static_cast<double>(lowClipped) / static_cast<double>(finiteCount);
    const double highFraction = static_cast<double>(highClipped) / static_cast<double>(finiteCount);
    return lowFraction >= kPreviewClipResetFraction || highFraction >= kPreviewClipResetFraction;
}

void writeStartupTrace(const QString& text)
{
    QFile file(QDir(qEnvironmentVariable("CT_UI_SMOKE",QCoreApplication::applicationDirPath()))
                   .filePath(QStringLiteral("ct_startup_trace.log")));
    if (file.open(QIODevice::WriteOnly | QIODevice::Append | QIODevice::Text))
    {
        QTextStream stream(&file);
        stream << QDateTime::currentDateTime().toString(Qt::ISODateWithMs) << " " << text << '\n';
    }
}

template <typename T>
T* makeSpin(QWidget* parent, double min, double max, double step)
{
    auto* spin = new T(parent);
    spin->setRange(min, max);
    spin->setSingleStep(step);
    // Numeric fields are edited directly in the UI.  Hide the native
    // up/down button column consistently for both QSpinBox and
    // QDoubleSpinBox (including Padding, Snap, CT mode and reconstruction
    // controls); keyboard entry and the configured range remain unchanged.
    spin->setButtonSymbols(QAbstractSpinBox::NoButtons);
    return spin;
}

bool isKohzuErrorLog(const QString& text)
{
    const QString lower = text.toLower();
    // Keep only actionable controller failures.  Routine connection,
    // position/status polling, command traces, successful WTB/APS and normal
    // idle/recovery messages are intentionally omitted from the run log.
    static const QStringList errorMarkers = {
        QStringLiteral(" failed"),
        QStringLiteral("failure"),
        QStringLiteral(" error"),
        QStringLiteral(" timeout"),
        QStringLiteral("timed out"),
        QStringLiteral("not connected"),
        QStringLiteral("not idle"),
        QStringLiteral("not confirmed"),
        QStringLiteral("incomplete"),
        QStringLiteral("blocked"),
        QStringLiteral("retry"),
        QStringLiteral("busy"),
        QStringLiteral("605"),
        QStringLiteral("803"),
        QStringLiteral("unavailable"),
        QStringLiteral("unrecognized"),
        QStringLiteral("not understood")
    };
    for (const QString& marker : errorMarkers)
    {
        if (lower.contains(marker))
        {
            return true;
        }
    }
    return false;
}

bool isRoutineMotorLog(const QString& text)
{
    const QString lower = text.toLower();
    // These are high-frequency, successful motion/status messages.  They do
    // not describe a fault and are intentionally kept out of the UI/run log;
    // command failures still pass through isKohzuErrorLog above.
    static const QStringList motorIndicators = {
        QStringLiteral("kohzu"),
        QStringLiteral("motor"),
        QStringLiteral("axis "),
        QStringLiteral("axes "),
        QStringLiteral(" rdp"),
        QStringLiteral(" aps"),
        QStringLiteral(" wtb"),
        QStringLiteral(" stp"),
        QStringLiteral("speed table"),
        QStringLiteral("position polling")
    };
    // STR17 and STR are motor queries. Words such as "strength" and
    // "stride" belong to reconstruction and camera diagnostics.
    static const QRegularExpression statusQuery(QStringLiteral(R"(\bstr[0-9]*\b)"));
    bool motorMessage = lower.contains(statusQuery);
    for (const QString& marker : motorIndicators)
    {
        if (lower.contains(marker))
        {
            motorMessage = true;
            break;
        }
    }
    if (motorMessage && !isKohzuErrorLog(text))
    {
        return true;
    }

    static const QStringList routineMessages = {
        QStringLiteral("kohzu tcp connected"),
        QStringLiteral("kohzu idn:"),
        QStringLiteral("kohzu connected:"),
        QStringLiteral("kohzu controller verified"),
        QStringLiteral("kohzu initial position refresh"),
        QStringLiteral("kohzu command #"),
        QStringLiteral("kohzu rdp polling trace"),
        QStringLiteral("axis "),
        QStringLiteral("ct motor setup:"),
        QStringLiteral("ct fly scan motor sweep started:"),
        QStringLiteral("ct fly r scan move completed."),
        QStringLiteral("ct fly device-frame gate armed"),
        QStringLiteral("stopping all kohzu axes"),
        QStringLiteral("kohzu idle all-axis polling paused."),
        QStringLiteral("kohzu idle all-axis polling resumed."),
        QStringLiteral("kohzu recovery: issuing controlled stop"),
        QStringLiteral("kohzu recovery completed"),
        QStringLiteral("ct recovery: controller connected; checking r/y idle state."),
        QStringLiteral("ct recovery confirmed; new acquisitions are enabled.")
    };
    for (const QString& marker : routineMessages)
    {
        if (lower.contains(marker) && !isKohzuErrorLog(text))
        {
            return true;
        }
    }
    return false;
}

QComboBox* makeCombo(QWidget* parent)
{
    auto* combo = new QComboBox(parent);
    return combo;
}

QString motorDisplayUnit(const QString& unit)
{
    if (unit == QStringLiteral("um"))
    {
        return QString::fromUtf8("\xCE\xBCm");
    }
    if (unit == QStringLiteral("deg"))
    {
        return QString::fromUtf8("\xC2\xB0");
    }
    return unit;
}

QString formatCtSeconds(qint64 ms)
{
    return QString::number(static_cast<double>(std::max<qint64>(0, ms)) / 1000.0, 'f', 3);
}

QString formatDurationSeconds(double seconds)
{
    const double safeSeconds = std::max(0.0, seconds);
    if (safeSeconds >= 60.0)
    {
        return QStringLiteral("%1 s (%2 min)")
            .arg(safeSeconds, 0, 'f', 3)
            .arg(safeSeconds / 60.0, 0, 'f', 2);
    }
    return QStringLiteral("%1 s").arg(safeSeconds, 0, 'f', 3);
}

QString formatClockDuration(double seconds)
{
    const qint64 totalSeconds = static_cast<qint64>(std::llround(std::max(0.0, seconds)));
    const qint64 hours = totalSeconds / 3600;
    const qint64 minutes = (totalSeconds % 3600) / 60;
    const qint64 secs = totalSeconds % 60;
    if (hours > 0)
    {
        return QStringLiteral("%1:%2:%3")
            .arg(hours)
            .arg(minutes, 2, 10, QLatin1Char('0'))
            .arg(secs, 2, 10, QLatin1Char('0'));
    }
    return QStringLiteral("%1:%2")
        .arg(minutes)
        .arg(secs, 2, 10, QLatin1Char('0'));
}

void addTimingMs(QJsonObject& obj, const QString& key, qint64 ms)
{
    const qint64 clamped = std::max<qint64>(0, ms);
    obj[key + QStringLiteral("_MS")] = static_cast<double>(clamped);
    obj[key + QStringLiteral("_S")] = static_cast<double>(clamped) / 1000.0;
}

QLabel* makeCenteredHeader(const QString& text, QWidget* parent)
{
    auto* label = new QLabel(text, parent);
    label->setAlignment(Qt::AlignCenter);
    return label;
}

struct MotorSpeedTableParams
{
    int speedTable = 0;
    int startSpeedPps = 1;
    int topSpeedPps = 2;
    int accelTime10ms = 1;
    int decelTime10ms = 1;
    int accelPattern = kKohzuSpeedPattern;
    QString summary;
};

MotorSpeedTableParams makeMotorSpeedTableParams(const QString& axisName, int speedTable, double pulsePerUnit,
    const QString& unit, double startSpeedPerSec, double topSpeedPerSec, double accelTimeSec)
{
    MotorSpeedTableParams params;
    params.speedTable = speedTable;
    const double safePulsePerUnit = std::max(1e-9, pulsePerUnit);
    const double safeStart = std::max(0.0, startSpeedPerSec);
    const double safeTop = std::max(0.0, topSpeedPerSec);

    qint64 startPps = std::llround(safeStart * safePulsePerUnit);
    qint64 topPps = std::llround(safeTop * safePulsePerUnit);
    startPps = std::clamp<qint64>(startPps, 1, 2500000);
    topPps = std::clamp<qint64>(topPps, 2, 5000000);
    // ARIES speed tables require the configured top speed to leave enough
    // headroom above the start speed for the acceleration profile.  In the
    // field the controller rejects a table with top < 2*start as WTB 605
    // even though the two values are otherwise positive and ordered (for
    // example 11110/22219).  The fly-plan calculation is floating point, so
    // rounding can land exactly one pulse below that boundary.  Normalize
    // the pair before sending WTB; this changes the commanded speed by at
    // most one pulse in the usual case and avoids a controller-side reject.
    const qint64 minimumTopPps = std::min<qint64>(5000000, startPps * 2);
    if (topPps < minimumTopPps)
    {
        topPps = minimumTopPps;
    }
    if (topPps <= startPps)
    {
        if (startPps < 5000000)
        {
            topPps = startPps + 1;
        }
        else
        {
            startPps = topPps - 1;
        }
    }

    const double safeAccelTimeSec = std::max(0.01, accelTimeSec);
    const int accelTicks = static_cast<int>(std::clamp<qint64>(std::llround(safeAccelTimeSec * 100.0), 1, 10000));

    params.startSpeedPps = static_cast<int>(startPps);
    params.topSpeedPps = static_cast<int>(topPps);
    params.accelTime10ms = accelTicks;
    params.decelTime10ms = accelTicks;
    params.summary = QStringLiteral("%1 speed ok: %2 -> %3 %4/s, acc %5 s")
        .arg(axisName)
        .arg(safeStart, 0, 'f', 4)
        .arg(safeTop, 0, 'f', 4)
        .arg(unit)
        .arg(static_cast<double>(params.accelTime10ms) / 100.0, 0, 'f', 2);
    return params;
}

void configureMotorSpinBox(QDoubleSpinBox* spin, int decimals, int width)
{
    spin->setDecimals(decimals);
    spin->setButtonSymbols(QAbstractSpinBox::NoButtons);
    spin->setAlignment(Qt::AlignRight);
    spin->setFixedWidth(width);
}

QPushButton* makeCompactMotorButton(const QString& text, QWidget* parent)
{
    auto* button = new QPushButton(text, parent);
    button->setFixedSize(24, 24);
    button->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
    return button;
}

PvcamExposureUnit cameraExposureUnitFromText(const QString& text)
{
    if (text == QStringLiteral("us"))
    {
        return PvcamExposureUnit::Microseconds;
    }
    if (text == QStringLiteral("s"))
    {
        return PvcamExposureUnit::Seconds;
    }
    return PvcamExposureUnit::Milliseconds;
}

double exposureMsFromSettings(const PvcamCaptureSettings& settings)
{
    switch (settings.exposureUnit)
    {
    case PvcamExposureUnit::Microseconds:
        return settings.exposureValue / 1000.0;
    case PvcamExposureUnit::Seconds:
        return settings.exposureValue * 1000.0;
    case PvcamExposureUnit::Milliseconds:
    default:
        return settings.exposureValue;
    }
}

QString cameraSnapPathForIndex(const QString& outputDir, const QString& filePrefix, int filePadding, int index)
{
    const QString prefix = filePrefix.isEmpty() ? QStringLiteral("orca_frame_") : filePrefix;
    const int padding = std::clamp(filePadding, 1, 12);
    QDir dir(outputDir);
    return dir.filePath(QStringLiteral("%1%2.tiff")
        .arg(prefix)
        .arg(std::max(0, index), padding, 10, QLatin1Char('0')));
}

QString numberedPath(const QString& dirPath, const QString& prefix, int padding, int index, const QString& ext)
{
    QDir dir(dirPath);
    return dir.filePath(QStringLiteral("%1%2.%3")
        .arg(prefix)
        .arg(std::max(0, index), std::clamp(padding, 1, 12), 10, QLatin1Char('0'))
        .arg(ext));
}

cv::Mat materializeCameraFrameImage(const CameraFrame& frame)
{
    if (!frame.image.empty())
    {
        return frame.image;
    }
    if (!frame.bufferLease || frame.bufferLease->data() == nullptr
        || frame.width <= 0 || frame.height <= 0 || frame.strideBytes <= 0)
    {
        return {};
    }
    return cv::Mat(frame.height, frame.width, frame.cvType,
        frame.bufferLease->data(), static_cast<size_t>(frame.strideBytes));
}

bool directoryHasAnyEntries(const QString& path)
{
    QDir dir(path);
    if (!dir.exists())
    {
        return false;
    }
    return !dir.entryList(QDir::AllEntries | QDir::NoDotAndDotDot | QDir::Hidden | QDir::System).isEmpty();
}

void addFrameClock(QJsonObject& json, const QString& source, qint64 timestampNs, qint64 endNs)
{
    json["TIMING_SOURCE"] = source;
    json["BOF_TIMESTAMP_NS"] = timestampNs; // compatibility key
    json["EOF_TIMESTAMP_NS"] = endNs;
    if (source == QStringLiteral("dcam_camera_timestamp"))
        json["DEVICE_TIMESTAMP_US"] = timestampNs / 1000;
}

QJsonObject pvcamSettingsToJson(const PvcamCaptureSettings& settings)
{
    QJsonObject obj;
#ifdef CT_HAS_DCAM
    obj["BACKEND"] = "DCAM";
    obj["MODEL"] = "C13440-20CU";
    obj["PIXEL_FORMAT"] = "MONO16";
    const auto plan = orca::plan(exposureMsFromSettings(settings), settings.roiWidth, settings.roiHeight);
    obj["READOUT_MODE"] = plan.readoutName();
    obj["TRIGGER_MODE"] = plan.triggerName();
    obj["SENSOR_MODE"] = "normal_area";
    obj["ROW_SCAN"] = "paired_center_out";
    obj["DEVICE_TIMESTAMP_EVENT"] = "unspecified";
    obj["BOF_TIMESTAMP_NS_MEANING"] = "DCAM frame timestamp converted from microseconds, not a verified exposure start";
    obj["EOF_AVAILABLE"] = false;
    obj["TIMESTAMP_MS_MEANING"] = "host time at image copy";
#endif
    obj["EXPOSURE_VALUE"] = settings.exposureValue;
    switch (settings.exposureUnit)
    {
    case PvcamExposureUnit::Microseconds: obj["EXPOSURE_UNIT"] = "us"; break;
    case PvcamExposureUnit::Seconds: obj["EXPOSURE_UNIT"] = "s"; break;
    case PvcamExposureUnit::Milliseconds:
    default: obj["EXPOSURE_UNIT"] = "ms"; break;
    }
    obj["ROI_X"] = settings.roiX;
    obj["ROI_Y"] = settings.roiY;
    obj["ROI_WIDTH"] = settings.roiWidth;
    obj["ROI_HEIGHT"] = settings.roiHeight;
    obj["RAW_FRAME_LIMIT"] = settings.rawFrameLimit;
    obj["FRAME_INTERVAL_MS"] = settings.frameIntervalMs;
    obj["FIRST_KEEP_DELAY_MS"] = settings.firstKeepDelayMs;
    obj["ALLOW_FRAME_INTERVAL_DECIMATION"] = settings.allowFrameIntervalDecimation;
    obj["RAW_FRAME_STRIDE"] = settings.rawFrameStride;
    obj["BASELINE_RAW_FRAME_PERIOD_MS"] = settings.baselineRawFramePeriodMs;
    obj["FRAME_POOL_CAPACITY"] = settings.framePoolCapacity;
    obj["RING_FRAME_COUNT"] = settings.ringFrameCount;
    obj["WAIT_FOR_FRAME_GATE"] = settings.waitForFrameGate;
    return obj;
}

bool writeJsonFileAtomic(const QString& path, const QJsonObject& object)
{
    // Never unlink the previous scan or job between writing and publishing.
    // On ENOSPC or a killed process, the last committed record must survive.
    const std::lock_guard<std::mutex> recordLock(reconstructionRecordMutex());
    if (!QDir().mkpath(QFileInfo(path).absolutePath())) return false;
    QSaveFile file(path);
    const auto data=QJsonDocument(object).toJson(QJsonDocument::Indented);
    return file.open(QIODevice::WriteOnly) && file.write(data)==data.size() && file.commit();
}

bool readJsonFile(const QString& path, QJsonObject* object, QString* errorMessage = nullptr)
{
    const std::lock_guard<std::mutex> recordLock(reconstructionRecordMutex());
    if (object == nullptr)
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("Output JSON pointer is null.");
        }
        return false;
    }
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly))
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("Failed to open JSON: %1").arg(path);
        }
        return false;
    }
    QJsonParseError parseError;
    const QJsonDocument doc = QJsonDocument::fromJson(file.readAll(), &parseError);
    if (parseError.error != QJsonParseError::NoError || !doc.isObject())
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("Invalid JSON %1: %2").arg(path, parseError.errorString());
        }
        return false;
    }
    *object = doc.object();
    return true;
}

QString manifestPathForProjectionDir(const QString& projectionDir)
{
    return QDir(projectionDir).filePath(QStringLiteral("scan_manifest.json"));
}

QString projectionDirFromJob(const QJsonObject& job)
{
    QString projectionDir = job.value(QStringLiteral("PROJECTION_DIR")).toString();
    if (!projectionDir.isEmpty())
    {
        return projectionDir;
    }
    const QString manifestPath = job.value(QStringLiteral("MANIFEST_PATH")).toString();
    if (!manifestPath.isEmpty())
    {
        return QFileInfo(manifestPath).absolutePath();
    }
    return {};
}

QJsonArray flatGroupConfigsToJson(const QVector<FlatGroupConfig>& groups)
{
    QJsonArray array;
    for (const FlatGroupConfig& group : groups)
    {
        QJsonObject obj;
        obj["LABEL"] = group.label;
        obj["AFTER_PROJECTION_COUNT"] = group.afterProjectionCount;
        obj["FIRST_FLAT_INDEX"] = group.firstFlatIndex;
        obj["FLAT_COUNT"] = group.flatCount;
        array.append(obj);
    }
    return array;
}

void applyJobObjectToConfig(const QJsonObject& job, AppConfig& cfg)
{
    const QJsonObject legacyRecon = job.value(QStringLiteral("RECON_CONFIG")).toObject();
    if (!legacyRecon.isEmpty())
    {
        cfg = AppConfig::fromJsonObject(legacyRecon);
    }

    if (job.contains(QStringLiteral("RECON_METHOD")))
    {
        cfg.io.reconMethod = reconMethodFromString(job.value(QStringLiteral("RECON_METHOD")).toString(toString(cfg.io.reconMethod)));
    }
    const QJsonObject geometry = job.value(QStringLiteral("GEOMETRY")).toObject();
    if (!geometry.isEmpty())
    {
        cfg.geometry.corShift = static_cast<float>(geometry.value(QStringLiteral("COR_SHIFT")).toDouble(cfg.geometry.corShift));
        cfg.geometry.corAuto = geometry.value(QStringLiteral("COR_AUTO")).toBool(cfg.geometry.corAuto);
    }
    const QJsonObject phase = job.value(QStringLiteral("PHASE")).toObject();
    if (!phase.isEmpty())
    {
        cfg.phase.enable = phase.value(QStringLiteral("ENABLE")).toBool(cfg.phase.enable);
        cfg.phase.energyKev = static_cast<float>(phase.value(QStringLiteral("ENERGY_KEV")).toDouble(cfg.phase.energyKev));
        cfg.phase.distanceM = static_cast<float>(phase.value(QStringLiteral("DISTANCE_M")).toDouble(cfg.phase.distanceM));
        cfg.phase.pixelSizeUm = static_cast<float>(phase.value(QStringLiteral("PIXEL_SIZE_UM")).toDouble(cfg.phase.pixelSizeUm));
        cfg.phase.alphaRatio = static_cast<float>(phase.value(QStringLiteral("ALPHA_RATIO")).toDouble(cfg.phase.alphaRatio));
    }
    if (job.contains("STRIPE") || legacyRecon.isEmpty())
        cfg.stripe = StripeConfig::fromJsonObject(job.value("STRIPE").toObject());

    const QJsonObject preprocess = job.value(QStringLiteral("PREPROCESS")).toObject();
    if (!preprocess.isEmpty())
    {
        cfg.preprocess.method = PreprocessMethod::Log;
        cfg.preprocess.airValue = 1.0f;
        // The production baseline is fixed: preserve detector data and use
        // only the validated 256 px edge extension. Older queued JSON files
        // may still contain TAPER_WIDTH=128; do not resurrect that setting.
        cfg.preprocess.edgeExtendPx = 256;
        cfg.preprocess.taperWidth = 0;
        cfg.preprocess.filterType = filterTypeFromString(preprocess.value(QStringLiteral("FILTER_TYPE")).toString(toString(cfg.preprocess.filterType)));
        cfg.preprocess.flatGap = std::max(0, preprocess.value(QStringLiteral("FLAT_GAP")).toInt(cfg.preprocess.flatGap));
        cfg.preprocess.flatNum = std::max(1, preprocess.value(QStringLiteral("FLAT_NUM")).toInt(cfg.preprocess.flatNum));
        const QJsonArray flatGroups = preprocess.value(QStringLiteral("FLAT_GROUPS")).toArray();
        if (!flatGroups.isEmpty())
        {
            cfg.preprocess.flatGroups.clear();
            for (const QJsonValue& value : flatGroups)
            {
                const QJsonObject obj = value.toObject();
                FlatGroupConfig group;
                group.label = obj.value(QStringLiteral("LABEL")).toString();
                group.afterProjectionCount = obj.value(QStringLiteral("AFTER_PROJECTION_COUNT")).toInt();
                group.firstFlatIndex = obj.value(QStringLiteral("FIRST_FLAT_INDEX")).toInt();
                group.flatCount = obj.value(QStringLiteral("FLAT_COUNT")).toInt();
                if (group.flatCount > 0)
                {
                    cfg.preprocess.flatGroups.append(group);
                }
            }
        }
    }
    const QJsonObject compute = job.value(QStringLiteral("COMPUTE")).toObject();
    if (!compute.isEmpty())
    {
        cfg.compute.batchSize = compute.value(QStringLiteral("BATCH_SIZE")).toInt(cfg.compute.batchSize);
        cfg.compute.zChunkSize = compute.value(QStringLiteral("Z_CHUNK_SIZE")).toInt(cfg.compute.zChunkSize);
        cfg.compute.gpuIndex = compute.value(QStringLiteral("GPU_INDEX")).toInt(cfg.compute.gpuIndex);
        cfg.compute.zBlockSplit = compute.value(QStringLiteral("Z_BLOCK_SPLIT")).toInt(cfg.compute.zBlockSplit);
    }
    const QJsonObject io = job.value(QStringLiteral("IO")).toObject();
    if (!io.isEmpty())
    {
        cfg.io.correctionMode = correctionModeFromString(io.value(QStringLiteral("CORRECTION_MODE")).toString(toString(cfg.io.correctionMode)));
        cfg.io.darkPrefix = io.value(QStringLiteral("DARK_PREFIX")).toString(cfg.io.darkPrefix);
        cfg.io.filePrefix = io.value(QStringLiteral("FILE_PREFIX")).toString(cfg.io.filePrefix);
        cfg.io.saveDepth = saveDepthFromString(io.value(QStringLiteral("SAVE_DEPTH")).toString(toString(cfg.io.saveDepth)));
        cfg.io.saveFormat = io.value(QStringLiteral("SAVE_FMT")).toString(cfg.io.saveFormat);
        cfg.io.tiffThreads = std::clamp(io.value(QStringLiteral("TIFF_THREADS")).toInt(cfg.io.tiffThreads), 1, 64);
    }
}

QString numberedFileName(const QString& prefix, int padding, int index, const QString& ext)
{
    return QStringLiteral("%1%2.%3")
        .arg(prefix)
        .arg(std::max(0, index), std::clamp(padding, 1, 12), 10, QLatin1Char('0'))
        .arg(ext);
}

int extractStartIndexFromPattern(const QString& pattern)
{
    const QRegularExpression numberRegex(QStringLiteral(R"((\d+))"));
    QRegularExpressionMatchIterator it = numberRegex.globalMatch(pattern);
    int value = 0;
    while (it.hasNext())
    {
        value = it.next().captured(1).toInt();
    }
    return value;
}

QVector<FlatGroupConfig> inferQueueFlatGroups(const AppConfig& cfg, int firstFlatIndex)
{
    QVector<FlatGroupConfig> groups;
    const int flatNum = std::max(1, cfg.preprocess.flatNum);

    auto appendGroup = [&](const QString& label, int afterProjectionCount) {
        FlatGroupConfig group;
        group.label = label;
        group.afterProjectionCount = std::clamp(afterProjectionCount, 0, cfg.geometry.totalAngles);
        group.firstFlatIndex = firstFlatIndex + groups.size() * flatNum;
        group.flatCount = flatNum;
        groups.append(group);
    };

    appendGroup(QStringLiteral("start"), 0);
    if (cfg.preprocess.flatGap > 0)
    {
        for (int after = cfg.preprocess.flatGap; after < cfg.geometry.totalAngles; after += cfg.preprocess.flatGap)
        {
            appendGroup(QStringLiteral("interval"), after);
        }
        appendGroup(QStringLiteral("end"), cfg.geometry.totalAngles);
    }
    return groups;
}

int findFirstFlatIndexForConfig(const AppConfig& cfg)
{
    const QDir projectionDir(cfg.io.watchDir);
    for (int index = kCtFirstFileIndex; index < 100000; ++index)
    {
        const QString flatPath = projectionDir.filePath(numberedFileName(cfg.io.flatPrefix,
            cfg.io.inputPadding, index, cfg.io.inputExt));
        if (QFileInfo::exists(flatPath))
        {
            return index;
        }
    }
    return -1;
}

int findFirstTomoIndexForConfig(const AppConfig& cfg)
{
    const QDir projectionDir(cfg.io.watchDir);
    for (int index = kCtFirstFileIndex; index < 100000; ++index)
    {
        const QString tomoPath = projectionDir.filePath(numberedFileName(cfg.io.tomoPrefix,
            cfg.io.inputPadding, index, cfg.io.inputExt));
        if (QFileInfo::exists(tomoPath))
        {
            return index;
        }
    }
    return -1;
}

int resolveTomoStartIndexForConfig(AppConfig& cfg)
{
    const QDir projectionDir(cfg.io.watchDir);
    const auto hasCompleteTomoRange = [&](int startIndex) {
        const QString firstTomo = projectionDir.filePath(numberedFileName(cfg.io.tomoPrefix,
            cfg.io.inputPadding, startIndex, cfg.io.inputExt));
        const QString lastTomo = projectionDir.filePath(numberedFileName(cfg.io.tomoPrefix,
            cfg.io.inputPadding, startIndex + cfg.geometry.totalAngles - 1, cfg.io.inputExt));
        return QFileInfo::exists(firstTomo) && QFileInfo::exists(lastTomo);
    };

    int configuredStartIndex = kCtFirstFileIndex;
    const QRegularExpression numberRegex(QStringLiteral("(\\d+)"));
    const auto match = numberRegex.match(cfg.io.filePattern0);
    if (match.hasMatch())
    {
        configuredStartIndex = match.captured(1).toInt();
    }
    if (hasCompleteTomoRange(configuredStartIndex))
    {
        return configuredStartIndex;
    }

    // New datasets use index 1. Older completed scan manifests may explicitly
    // record another start index; that recorded pattern is authoritative for
    // offline reconstruction and does not change the acquisition format.
    return configuredStartIndex;
}

void moveJobToFailed(const QString& jobPath, QJsonObject job, const QString& resultPath,
    const QString& stage, const QString& code, const QString& message)
{
    QJsonObject latest;
    if (readJsonFile(jobPath, &latest)) job = latest;
    if (!job.contains(QStringLiteral("TYPE")))
    {
        job["TYPE"] = "CT_STREAM_RECON_JOB";
    }
    job["STATUS"] = "failed";
    job["JOB_PATH"] = jobPath;
    job["FINISHED_AT"] = QDateTime::currentDateTime().toString(Qt::ISODate);
    job["FAILED_STAGE"] = stage;
    job["ERROR_CODE"] = code;
    job["ERROR_MESSAGE"] = message;
    Q_UNUSED(resultPath);
    job.remove("RESULT_PATH");
    writeJsonFileAtomic(jobPath, job);

}

qint64 previewIntervalForRoi(int width, int height)
{
    const qint64 pixels = static_cast<qint64>(std::max(1, width)) * static_cast<qint64>(std::max(1, height));
    if (pixels >= 2500LL * 2500LL)
    {
        return 200; // 5 FPS for full-frame ORCA preview.
    }
    if (pixels >= 1500LL * 1500LL)
    {
        return 100; // 10 FPS for medium-large ROI.
    }
    return 33; // About 30 FPS for small ROI.
}

cv::Mat makeCameraPreviewMat(const cv::Mat& source)
{
    constexpr int kMaxPreviewSide = 1024;
    if (source.empty())
    {
        return {};
    }
    const int maxSide = std::max(source.cols, source.rows);
    if (maxSide <= kMaxPreviewSide)
    {
        return source.clone();
    }
    const double scale = static_cast<double>(kMaxPreviewSide) / static_cast<double>(maxSide);
    cv::Mat preview;
    cv::resize(source, preview, cv::Size(), scale, scale, cv::INTER_AREA);
    return preview;
}

QString pixelValueText(const cv::Mat& image, int x, int y)
{
    if (image.empty() || x < 0 || y < 0 || x >= image.cols || y >= image.rows)
    {
        return QStringLiteral("-");
    }
    switch (image.depth())
    {
    case CV_8U:
        return QString::number(image.at<uchar>(y, x));
    case CV_16U:
        return QString::number(image.at<ushort>(y, x));
    case CV_16S:
        return QString::number(image.at<short>(y, x));
    case CV_32S:
        return QString::number(image.at<int>(y, x));
    case CV_32F:
        return QString::number(static_cast<double>(image.at<float>(y, x)), 'g', 7);
    case CV_64F:
        return QString::number(image.at<double>(y, x), 'g', 7);
    default:
        return QStringLiteral("type%1").arg(image.type());
    }
}

} // namespace

MainWindow::MainWindow(QWidget* parent)
    : QMainWindow(parent)
{
    writeStartupTrace(QStringLiteral("MainWindow ctor begin"));
#ifdef CT_HAS_DCAM
    setWindowTitle(QStringLiteral("XStream BL13HB CT16 | Hamamatsu ORCA-Flash4.0 V3 | S7 / ARIES"));
#else
    setWindowTitle(QStringLiteral("XStream BL13HB OFFLINE | No camera or motor connection"));
#endif
    resize(1850, 980);
    cameraPreviewFitInitialized_ = false;
    reconPreviewFitInitialized_ = false;
    qRegisterMetaType<ct::CameraFrame>("ct::CameraFrame");
    qRegisterMetaType<ct::CtFrameSaveItem>("ct::CtFrameSaveItem");
    qRegisterMetaType<ct::CtReplayAcquisitionSettings>("ct::CtReplayAcquisitionSettings");
    qRegisterMetaType<ct::PvcamTimingCalibrationSettings>("ct::PvcamTimingCalibrationSettings");
    qRegisterMetaType<ct::PvcamTimingCalibrationResult>("ct::PvcamTimingCalibrationResult");
    qRegisterMetaType<ct::ContinuousTimingStats>("ct::ContinuousTimingStats");
    qRegisterMetaType<ct::ContinuousFrameMetadata>("ct::ContinuousFrameMetadata");
    qRegisterMetaType<QVector<ct::ContinuousFrameMetadata>>("QVector<ct::ContinuousFrameMetadata>");

    auto* central = new QWidget(this);
    auto* mainLayout = new QHBoxLayout(central);
    mainLayout->setContentsMargins(8, 8, 8, 8);
    mainLayout->setSpacing(8);
    setCentralWidget(central);

    auto* hardwareScroll = new QScrollArea(central);
    hardwareScroll->setWidgetResizable(true);
    // Let the hardware panel grow on the workstation. If a smaller screen
    // cannot fit the motor grid, keep its rightmost controls reachable.
    hardwareScroll->setMinimumWidth(510);
    hardwareScroll->setMaximumWidth(600);
    hardwareScroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAsNeeded);
    auto* hardwareHost = new QWidget(hardwareScroll);
    auto* hardwareLayout = new QVBoxLayout(hardwareHost);
    hardwareLayout->setContentsMargins(6, 6, 6, 6);
    hardwareLayout->setSpacing(6);

    auto* cameraGroup = new QGroupBox(QStringLiteral("Hamamatsu ORCA-Flash4.0 V3"), hardwareHost);
    auto* cameraForm = new QFormLayout(cameraGroup);
    cameraForm->setContentsMargins(8, 8, 8, 8);
    cameraForm->setHorizontalSpacing(6);
    cameraForm->setVerticalSpacing(4);
    cameraForm->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    cameraStateLabel_ = new QLabel(QStringLiteral("Idle"), cameraGroup);
    cameraStateLabel_->setWordWrap(true);
    cameraExposureSpin_ = makeSpin<QDoubleSpinBox>(cameraGroup, 1.0, 600000.0, 1.0);
    cameraExposureSpin_->setValue(10.0);
    cameraExposureSpin_->setDecimals(0);
    cameraExposureSpin_->setToolTip(QStringLiteral("ORCA exposure: 1 ms to 10 s. Actual exposure is shown in State."));
    cameraExposureSpin_->setKeyboardTracking(false);
    cameraExposureSpin_->setButtonSymbols(QAbstractSpinBox::NoButtons);
    cameraExposureUnitCombo_ = makeCombo(cameraGroup);
    cameraExposureUnitCombo_->addItems({ "us", "ms", "s" });
    cameraExposureUnitCombo_->setCurrentText(QStringLiteral("ms"));
    auto* cameraExposureLayout = new QHBoxLayout();
    cameraExposureLayout->setContentsMargins(0, 0, 0, 0);
    cameraExposureLayout->addWidget(cameraExposureSpin_, 1);
    cameraExposureLayout->addWidget(cameraExposureUnitCombo_);
    auto* cameraExposureWidget = new QWidget(cameraGroup);
    cameraExposureWidget->setLayout(cameraExposureLayout);
    cameraRoiXSpin_ = makeSpin<QSpinBox>(cameraGroup, 0, camera::maxOffset, camera::step);
    cameraRoiYSpin_ = makeSpin<QSpinBox>(cameraGroup, 0, camera::maxOffset, camera::step);
    cameraRoiWidthSpin_ = makeSpin<QSpinBox>(cameraGroup, camera::step, camera::extent, camera::step);
    cameraRoiHeightSpin_ = makeSpin<QSpinBox>(cameraGroup, camera::step, camera::extent, camera::step);
    for (auto* control : {cameraRoiXSpin_, cameraRoiYSpin_, cameraRoiWidthSpin_, cameraRoiHeightSpin_})
        control->setToolTip(QStringLiteral("ORCA ROI: offsets and sizes align down to 4 pixels."));
    cameraRoiXSpin_->setValue(0);
    cameraRoiYSpin_->setValue(0);
    cameraRoiWidthSpin_->setValue(camera::extent);
    cameraRoiHeightSpin_->setValue(camera::extent);
    auto* cameraRoiXLayout = new QHBoxLayout();
    cameraRoiXLayout->setContentsMargins(0, 0, 0, 0);
    cameraRoiXLayout->setSpacing(6);
    cameraRoiXLayout->addWidget(cameraRoiXSpin_, 1);
    cameraRoiXLayout->addWidget(new QLabel(QStringLiteral("Width"), cameraGroup));
    cameraRoiXLayout->addWidget(cameraRoiWidthSpin_, 1);
    auto* cameraRoiXWidget = new QWidget(cameraGroup);
    cameraRoiXWidget->setLayout(cameraRoiXLayout);
    auto* cameraRoiYLayout = new QHBoxLayout();
    cameraRoiYLayout->setContentsMargins(0, 0, 0, 0);
    cameraRoiYLayout->setSpacing(6);
    cameraRoiYLayout->addWidget(cameraRoiYSpin_, 1);
    cameraRoiYLayout->addWidget(new QLabel(QStringLiteral("Height"), cameraGroup));
    cameraRoiYLayout->addWidget(cameraRoiHeightSpin_, 1);
    auto* cameraRoiYWidget = new QWidget(cameraGroup);
    cameraRoiYWidget->setLayout(cameraRoiYLayout);
    cameraApplyRoiButton_ = new QPushButton(QStringLiteral("Apply ROI"), cameraGroup);
    cameraResetRoiButton_ = new QPushButton(QStringLiteral("Reset Full"), cameraGroup);
    auto* cameraRoiButtonLayout = new QHBoxLayout();
    cameraRoiButtonLayout->setContentsMargins(0, 0, 0, 0);
    cameraRoiButtonLayout->addWidget(cameraApplyRoiButton_);
    cameraRoiButtonLayout->addWidget(cameraResetRoiButton_);
    auto* cameraRoiButtonWidget = new QWidget(cameraGroup);
    cameraRoiButtonWidget->setLayout(cameraRoiButtonLayout);
    cameraSnapPrefixEdit_ = new QLineEdit(QStringLiteral("orca_frame_"), cameraGroup);
    cameraSnapPaddingSpin_ = makeSpin<QSpinBox>(cameraGroup, 1, 12, 1);
    cameraSnapPaddingSpin_->setValue(6);
    cameraSnapIndexSpin_ = makeSpin<QSpinBox>(cameraGroup, 0, 999999999, 1);
    cameraSnapIndexSpin_->setValue(0);
    auto* cameraSnapIndexLayout = new QHBoxLayout();
    cameraSnapIndexLayout->setContentsMargins(0, 0, 0, 0);
    cameraSnapIndexLayout->setSpacing(6);
    cameraSnapIndexLayout->addWidget(cameraSnapPaddingSpin_, 1);
    cameraSnapIndexLayout->addWidget(new QLabel(QStringLiteral("Snap Index"), cameraGroup));
    cameraSnapIndexLayout->addWidget(cameraSnapIndexSpin_, 1);
    auto* cameraSnapIndexWidget = new QWidget(cameraGroup);
    cameraSnapIndexWidget->setLayout(cameraSnapIndexLayout);
    cameraSaveDirEdit_ = new QLineEdit(camera::defaultDirectory(), cameraGroup);
    cameraSaveDirEdit_->setMinimumWidth(120);
    auto* cameraSaveBrowse = new QPushButton(QStringLiteral("..."), cameraGroup);
    connect(cameraSaveBrowse, &QPushButton::clicked, this, &MainWindow::browseCameraSaveDir);
    auto* cameraSaveLayout = new QHBoxLayout();
    cameraSaveLayout->addWidget(cameraSaveDirEdit_);
    cameraSaveLayout->addWidget(cameraSaveBrowse);
    auto* cameraSaveWidget = new QWidget(cameraGroup);
    cameraSaveWidget->setLayout(cameraSaveLayout);
    cameraSnapButton_ = new QPushButton(QStringLiteral("Snap"), cameraGroup);
    cameraLiveButton_ = new QPushButton(QStringLiteral("Open Live"), cameraGroup);
    auto* cameraButtonLayout = new QHBoxLayout();
    cameraButtonLayout->setContentsMargins(0, 0, 0, 0);
    cameraButtonLayout->addWidget(cameraSnapButton_);
    cameraButtonLayout->addWidget(cameraLiveButton_);
    auto* cameraButtonWidget = new QWidget(cameraGroup);
    cameraButtonWidget->setLayout(cameraButtonLayout);
    cameraForm->addRow(QStringLiteral("State"), cameraStateLabel_);
    cameraForm->addRow(QStringLiteral("Exposure"), cameraExposureWidget);
    cameraForm->addRow(QStringLiteral("ROI X"), cameraRoiXWidget);
    cameraForm->addRow(QStringLiteral("ROI Y"), cameraRoiYWidget);
    cameraForm->addRow(cameraRoiButtonWidget);
    cameraForm->addRow(QStringLiteral("Snap Prefix"), cameraSnapPrefixEdit_);
    cameraForm->addRow(QStringLiteral("Padding"), cameraSnapIndexWidget);
    cameraForm->addRow(QStringLiteral("Save Dir"), cameraSaveWidget);
    cameraForm->addRow(cameraButtonWidget);
    hardwareLayout->addWidget(cameraGroup);
#ifdef CT_HAS_DCAM
    cameraSaveDirEdit_->setObjectName("snapDirectory");
    auto* linkRow = new QHBoxLayout;
    gratingButton_ = new QPushButton(QStringLiteral("光栅联动"), hardwareHost);
    gratingButton_->setObjectName("gratingLink");
    gratingButton_->setToolTip(QStringLiteral("关闭 Live 后启用，每个到位信号拍一张。取消联动不等同于电机急停。"));
    gratingStatus_ = new QLabel(QStringLiteral("未启用"), hardwareHost);
    gratingStatus_->setObjectName("gratingStatus");
    gratingStatus_->setWordWrap(true);
    linkRow->addWidget(gratingButton_);
    linkRow->addWidget(gratingStatus_, 1);
    hardwareLayout->addLayout(linkRow);
#endif

    auto* motorConnectGroup = new QGroupBox(QStringLiteral("Kohzu ARIES"), hardwareHost);
    auto* motorConnectForm = new QFormLayout(motorConnectGroup);
    motorConnectForm->setContentsMargins(8, 8, 8, 8);
    motorConnectForm->setHorizontalSpacing(6);
    motorConnectForm->setVerticalSpacing(4);
    motorHostEdit_ = new QLineEdit(motorConnectGroup);
    motorPortSpin_ = makeSpin<QSpinBox>(motorConnectGroup, 1, 65535, 1);
    motorPortSpin_->setValue(12321);
    motorHostEdit_->hide();
    motorPortSpin_->hide();
    motorConnectionLabel_ = new QLabel(QStringLiteral("Disconnected"), motorConnectGroup);
    motorConnectButton_ = new QPushButton("Connect S7", motorConnectGroup);
    motorArmButton_ = new QPushButton("Enable motion", motorConnectGroup);
    motorConnectGroup->setObjectName("s7Connection");
    motorConnectionLabel_->setObjectName("s7Status");
    motorConnectButton_->setObjectName("s7Connect");
    motorConnectButton_->setToolTip("ARIES 1  |  10.30.90.151:12321  |  Table 0");
    motorConnectForm->addRow(motorConnectButton_, motorConnectionLabel_);
    motorConnectForm->addRow(motorArmButton_, new QLabel("Verified stored table 0 · software soft limits", motorConnectGroup));
    auto* motorBankWidget = new QWidget(motorConnectGroup);
    auto* motorBankLayout = new QHBoxLayout(motorBankWidget);
    motorBankLayout->setContentsMargins(0, 0, 0, 0);
    motorS7BankButton_ = new QPushButton(QStringLiteral("S7"), motorBankWidget);
    motorS5BankButton_ = new QPushButton(QStringLiteral("S5"), motorBankWidget);
    motorS7BankButton_->setCheckable(true);
    motorS5BankButton_->setCheckable(true);
    motorS7BankButton_->setObjectName(QStringLiteral("motorBankS7"));
    motorS5BankButton_->setObjectName(QStringLiteral("motorBankS5"));
    motorS7BankButton_->setChecked(true);
    motorBankLayout->addWidget(motorS7BankButton_);
    motorBankLayout->addWidget(motorS5BankButton_);
    motorConnectForm->addRow(QStringLiteral("Motor bank"), motorBankWidget);
    connect(motorS7BankButton_, &QPushButton::clicked, this, [this]() {
        if (ctRunning_ || mosaicRunning_ || std::any_of(motorAxes_.cbegin(), motorAxes_.cend(),
            [](const MotorAxisUi& axis) { return axis.active; })) return;
        activeMotorBank_ = QStringLiteral("S7");
        activeMotorAxisKeys_.clear();
        for (const auto& def : s7::axes) activeMotorAxisKeys_.insert(QString::fromLatin1(def.name));
        s7AxisGroup_->show(); s5AxisGroup_->hide();
        motorMotionHeader_ = s7MotorMotionHeader_;
        motorSpeedHeader_ = s7MotorSpeedHeader_;
        motorModeButton_ = s7MotorModeButton_;
        motorStopAllButton_ = s7MotorStopAllButton_;
        motorS7BankButton_->setChecked(true); motorS5BankButton_->setChecked(false);
        updateMotorUiEnabled();
    });
    connect(motorS5BankButton_, &QPushButton::clicked, this, [this]() {
        if (ctRunning_ || mosaicRunning_ || std::any_of(motorAxes_.cbegin(), motorAxes_.cend(),
            [](const MotorAxisUi& axis) { return axis.active; })) return;
        activeMotorBank_ = QStringLiteral("S5");
        activeMotorAxisKeys_.clear();
        for (const auto& def : s5::axes) activeMotorAxisKeys_.insert(QStringLiteral("S5_") + QString::fromLatin1(def.name));
        s7AxisGroup_->hide(); s5AxisGroup_->show();
        motorMotionHeader_ = s5MotorMotionHeader_;
        motorSpeedHeader_ = s5MotorSpeedHeader_;
        motorModeButton_ = s5MotorModeButton_;
        motorStopAllButton_ = s5MotorStopAllButton_;
        motorS7BankButton_->setChecked(false); motorS5BankButton_->setChecked(true);
        updateMotorUiEnabled();
    });
#ifdef CT_HAS_DCAM
    hardwareLayout->addWidget(motorConnectGroup);
#else
    motorConnectGroup->hide();
#endif
    connect(motorConnectButton_, &QPushButton::clicked, this, &MainWindow::requestMotorConnect);
    connect(motorArmButton_, &QPushButton::clicked, this, [this] {
        if (!motorConnected_ || ctRunning_ || mosaicRunning_) return;
        if (!motorArmed_ && QMessageBox::question(this, "BL13HB / S7",
            "Confirm the S7 wiring, direction, travel clearance and emergency stop.\n"
            "Only axes with verified table 0 and entered 13-line MRES are available.\n"
            "Keep EPICS motion idle. Enable motion for this connection?",
            QMessageBox::Yes | QMessageBox::No, QMessageBox::No) != QMessageBox::Yes) return;
        if (!motorConnected_) return;
        motorArmed_ = !motorArmed_;
        QMetaObject::invokeMethod(kohzuController_, "setMotionEnabled", Qt::QueuedConnection, Q_ARG(bool, motorArmed_));
        updateMotorUiEnabled();
    });

    auto* ctGroup = new QGroupBox(QStringLiteral("Acquisition"), hardwareHost);
    auto* ctForm = new QFormLayout(ctGroup);
    ctForm->setContentsMargins(8, 8, 8, 8);
    ctForm->setHorizontalSpacing(6);
    ctForm->setVerticalSpacing(4);
    ctBeginningAngleSpin_ = makeSpin<QDoubleSpinBox>(ctGroup, -360.0, 360.0, 0.1);
    ctBeginningAngleSpin_->setDecimals(4);
    ctBeginningAngleSpin_->setValue(0.0);
    ctSavePathEdit_ = new QLineEdit(ctGroup);
    ctSavePathEdit_->setMinimumWidth(120);
    auto* ctSaveBrowse = new QPushButton(QStringLiteral("..."), ctGroup);
    connect(ctSaveBrowse, &QPushButton::clicked, this, &MainWindow::browseCtSavePath);
    auto* ctSaveLayout = new QHBoxLayout();
    ctSaveLayout->setContentsMargins(0, 0, 0, 0);
    ctSaveLayout->addWidget(ctSavePathEdit_);
    ctSaveLayout->addWidget(ctSaveBrowse);
    auto* ctSaveWidget = new QWidget(ctGroup);
    ctSaveWidget->setLayout(ctSaveLayout);
    ctProjectionNumSpin_ = makeSpin<QSpinBox>(ctGroup, 1, 20000, 1);
    ctProjectionNumSpin_->setValue(1080);
    ctModeTabs_ = new QTabWidget(ctGroup);
    auto* ctStepPage = new QWidget(ctModeTabs_);
    auto* ctStepLayout = new QFormLayout(ctStepPage);
    ctStepLayout->setContentsMargins(6, 6, 6, 6);
    auto* ctStepLabel = new QLabel(QStringLiteral("Step-and-shoot: move R, expose one projection, repeat."), ctStepPage);
    ctStepLabel->setWordWrap(true);
    ctStepFlatGapSpin_ = makeSpin<QSpinBox>(ctStepPage, 0, 20000, 1);
    ctStepFlatGapSpin_->setValue(0);
    ctStepFlatMoveSpin_ = makeSpin<QDoubleSpinBox>(ctStepPage, -500000.0, 500000.0, 100.0);
    ctStepFlatMoveSpin_->setDecimals(4);
    ctStepFlatMoveSpin_->setValue(0.0);
    ctStepFlatNumSpin_ = makeSpin<QSpinBox>(ctStepPage, 0, 10000, 1);
    ctStepFlatNumSpin_->setValue(10);
    ctStepLayout->addRow(ctStepLabel);
    ctStepLayout->addRow(QStringLiteral("Flat Gap"), ctStepFlatGapSpin_);
    ctStepLayout->addRow(QStringLiteral("Flat Move um"), ctStepFlatMoveSpin_);
    ctStepLayout->addRow(QStringLiteral("Flat Num"), ctStepFlatNumSpin_);
    auto* ctTimingPage = new QWidget(ctModeTabs_);
    auto* ctTimingForm = new QFormLayout(ctTimingPage);
    ctTimingForm->setContentsMargins(6, 6, 6, 6);
    ctTimingStatusValueLabel_ = new QLabel(QStringLiteral("Not measured"), ctTimingPage);
    ctTimingSourceValueLabel_ = new QLabel(QStringLiteral("-"), ctTimingPage);
    ctTimingExposureValueLabel_ = new QLabel(QStringLiteral("-"), ctTimingPage);
    ctTimingRoiValueLabel_ = new QLabel(QStringLiteral("-"), ctTimingPage);
    ctTimingReadoutValueLabel_ = new QLabel(QStringLiteral("-"), ctTimingPage);
    ctTimingReadoutValueLabel_->setWordWrap(true);
    ctTimingSourceValueLabel_->setToolTip(QStringLiteral("One timestamp per frame, in microseconds. The exposure start and end are not separately reported."));
    ctTimingSamplesValueLabel_ = new QLabel(QStringLiteral("3 warm-up + 10 measured"), ctTimingPage);
    ctTimingPeriodValueLabel_ = new QLabel(QStringLiteral("-"), ctTimingPage);
    ctTimingRateValueLabel_ = new QLabel(QStringLiteral("-"), ctTimingPage);
    ctTimingMaxDeviationValueLabel_ = new QLabel(QStringLiteral("-"), ctTimingPage);
    ctTimingRangeValueLabel_ = new QLabel(QStringLiteral("-"), ctTimingPage);
    ctTimingDriftValueLabel_ = new QLabel(QStringLiteral("-"), ctTimingPage);
    ctTimingFitResidualValueLabel_ = new QLabel(QStringLiteral("-"), ctTimingPage);
    ctTimingExposureRangeValueLabel_ = new QLabel(QStringLiteral("-"), ctTimingPage);
    ctTimingFramesValueLabel_ = new QLabel(QStringLiteral("-"), ctTimingPage);
    ctTimingDroppedValueLabel_ = new QLabel(QStringLiteral("-"), ctTimingPage);
    ctTimingCalibrateButton_ = new QPushButton(QStringLiteral("Calibrate Timing"), ctTimingPage);
    ctTimingForm->addRow(QStringLiteral("Timing Status"), ctTimingStatusValueLabel_);
    ctTimingForm->addRow(QStringLiteral("Timing Source"), ctTimingSourceValueLabel_);
    ctTimingForm->addRow(QStringLiteral("Exposure"), ctTimingExposureValueLabel_);
    ctTimingForm->addRow(QStringLiteral("ROI"), ctTimingRoiValueLabel_);
    ctTimingForm->addRow(QStringLiteral("Readout"), ctTimingReadoutValueLabel_);
    ctTimingForm->addRow(QStringLiteral("Samples"), ctTimingSamplesValueLabel_);
    ctTimingForm->addRow(QStringLiteral("Fitted Frame Period"), ctTimingPeriodValueLabel_);
    ctTimingForm->addRow(QStringLiteral("Raw Frame Rate"), ctTimingRateValueLabel_);
    ctTimingForm->addRow(QStringLiteral("Max Period Deviation"), ctTimingMaxDeviationValueLabel_);
    ctTimingForm->addRow(QStringLiteral("Observed Range"), ctTimingRangeValueLabel_);
    ctTimingForm->addRow(QStringLiteral("Mean Drift"), ctTimingDriftValueLabel_);
    ctTimingForm->addRow(QStringLiteral("Max Fit Residual"), ctTimingFitResidualValueLabel_);
    ctTimingForm->addRow(QStringLiteral("Exposure Range"), ctTimingExposureRangeValueLabel_);
    ctTimingForm->addRow(QStringLiteral("Device Frames"), ctTimingFramesValueLabel_);
    ctTimingForm->addRow(QStringLiteral("Dropped Frames"), ctTimingDroppedValueLabel_);
    ctTimingForm->addRow(ctTimingCalibrateButton_);
    auto* ctFlyPage = new QWidget(ctModeTabs_);
    auto* ctFlyForm = new QFormLayout(ctFlyPage);
    ctFlyForm->setContentsMargins(6, 6, 6, 6);
    ctFlyAllowedBlurSpin_ = makeSpin<QDoubleSpinBox>(ctFlyPage, 0.01, 1000.0, 0.1);
    ctFlyAllowedBlurSpin_->setDecimals(3);
    ctFlyAllowedBlurSpin_->setToolTip(QStringLiteral("Conservative edge motion limit over the actual exposure plus the estimated rolling row span."));
    ctFlyAllowedBlurSpin_->setValue(1.0);
    ctFlyFlatMoveSpin_ = makeSpin<QDoubleSpinBox>(ctFlyPage, -500000.0, 500000.0, 100.0);
    ctFlyFlatMoveSpin_->setDecimals(4);
    ctFlyFlatMoveSpin_->setValue(0.0);
    ctFlyFlatNumSpin_ = makeSpin<QSpinBox>(ctFlyPage, 0, 10000, 1);
    ctFlyFlatNumSpin_->setValue(10);
    ctFlyTotalAngleSpin_ = makeSpin<QDoubleSpinBox>(ctFlyPage, 180.0, 180.0, 1.0);
    ctFlyTotalAngleSpin_->setDecimals(4);
    ctFlyTotalAngleSpin_->setValue(180.0);
    ctFlyTotalAngleSpin_->setEnabled(false);
    ctFlyRadiusLabel_ = new QLabel(QStringLiteral("-"), ctFlyPage);
    ctFlySpeedLabel_ = new QLabel(QStringLiteral("-"), ctFlyPage);
    ctFlySpeedLabel_->setToolTip(QStringLiteral("Derived from exposure, ROI radius, and allowed edge blur."));
    ctFlyLeadAngleLabel_ = new QLabel(QStringLiteral("-"), ctFlyPage);
    ctFlyLeadAngleLabel_->setToolTip(QStringLiteral("Automatically derived from R start speed, fly speed, acceleration time, and a fixed 3 deg safety margin."));
    ctFlyScanTimeLabel_ = new QLabel(QStringLiteral("-"), ctFlyPage);
    ctFlyFrameIntervalLabel_ = new QLabel(QStringLiteral("-"), ctFlyPage);
    ctFlyRawStrideLabel_ = new QLabel(QStringLiteral("-"), ctFlyPage);
    ctFlyValidationLabel_ = new QLabel(QStringLiteral("-"), ctFlyPage);
    ctFlyValidationLabel_->setWordWrap(true);
    auto* ctFlyNote = new QLabel(QStringLiteral("Fly v1 uses start/end flats only; interval Flat Gap is ignored."), ctFlyPage);
    ctFlyNote->setWordWrap(true);
    ctFlyForm->addRow(QStringLiteral("ROI Radius px"), ctFlyRadiusLabel_);
    ctFlyForm->addRow(QStringLiteral("Flat Move um"), ctFlyFlatMoveSpin_);
    ctFlyForm->addRow(QStringLiteral("Flat Num"), ctFlyFlatNumSpin_);
    ctFlyForm->addRow(QStringLiteral("Edge Blur px"), ctFlyAllowedBlurSpin_);
    ctFlyForm->addRow(QStringLiteral("Fly Speed deg/s"), ctFlySpeedLabel_);
    ctFlyForm->addRow(QStringLiteral("Scan Time"), ctFlyScanTimeLabel_);
    ctFlyForm->addRow(QStringLiteral("Lead Angle deg"), ctFlyLeadAngleLabel_);
    ctFlyForm->addRow(QStringLiteral("Total Angle deg"), ctFlyTotalAngleSpin_);
    ctFlyForm->addRow(QStringLiteral("Frame Interval"), ctFlyFrameIntervalLabel_);
    ctFlyForm->addRow(QStringLiteral("Raw Frame Stride"), ctFlyRawStrideLabel_);
    ctFlyForm->addRow(QStringLiteral("Fly Check"), ctFlyValidationLabel_);
    ctFlyForm->addRow(ctFlyNote);
    auto* ctTimeSeriesPage = new QWidget(ctModeTabs_);
    auto* ctTimeSeriesForm = new QFormLayout(ctTimeSeriesPage);
    ctTimeSeriesForm->setContentsMargins(6, 6, 6, 6);
    ctTimeSeriesRawFrameStrideSpin_ = makeSpin<QSpinBox>(ctTimeSeriesPage, 1, 1000000, 1);
    ctTimeSeriesRawFrameStrideSpin_->setValue(1);
    ctTimeSeriesActualIntervalLabel_ = new QLabel(QStringLiteral("-"), ctTimeSeriesPage);
    ctTimeSeriesActualRateLabel_ = new QLabel(QStringLiteral("-"), ctTimeSeriesPage);
    ctTimeSeriesDurationLabel_ = new QLabel(QStringLiteral("-"), ctTimeSeriesPage);
    ctTimeSeriesDataSizeLabel_ = new QLabel(QStringLiteral("-"), ctTimeSeriesPage);
    ctTimeSeriesValidationLabel_ = new QLabel(QStringLiteral("Timing calibration required."), ctTimeSeriesPage);
    ctTimeSeriesValidationLabel_->setWordWrap(true);
    auto* ctTimeSeriesNote = new QLabel(QStringLiteral("2D time series: fixed-position continuous imaging; no motor move, flats, COR, or reconstruction job."), ctTimeSeriesPage);
    ctTimeSeriesNote->setWordWrap(true);
    ctTimeSeriesForm->addRow(QStringLiteral("Raw Frame Stride"), ctTimeSeriesRawFrameStrideSpin_);
    ctTimeSeriesForm->addRow(QStringLiteral("Actual Interval"), ctTimeSeriesActualIntervalLabel_);
    ctTimeSeriesForm->addRow(QStringLiteral("Actual Frame Rate"), ctTimeSeriesActualRateLabel_);
    ctTimeSeriesForm->addRow(QStringLiteral("Estimated Duration"), ctTimeSeriesDurationLabel_);
    ctTimeSeriesForm->addRow(QStringLiteral("Estimated Data Size"), ctTimeSeriesDataSizeLabel_);
    ctTimeSeriesForm->addRow(QStringLiteral("2D Check"), ctTimeSeriesValidationLabel_);
    ctTimeSeriesForm->addRow(ctTimeSeriesNote);
    ctModeTabs_->addTab(ctStepPage, QStringLiteral("Step"));
    ctModeTabs_->addTab(ctTimingPage, QStringLiteral("Timing"));
    ctModeTabs_->addTab(ctFlyPage, QStringLiteral("Fly"));
    ctModeTabs_->addTab(ctTimeSeriesPage, QStringLiteral("2D"));
    ctModeTabs_->addTab(createMosaicPage(), QStringLiteral("Mosaic"));
    ctModeTabs_->setTabEnabled(kCtTabFly, false);
    ctModeTabs_->setTabEnabled(kCtTabTimeSeries, false);
    ctTiffThreadsSpin_ = makeSpin<QSpinBox>(ctGroup, 1, kAcquisitionWriterThreadLimit, 1);
    ctTiffThreadsSpin_->setValue(kAcquisitionWriterThreadLimit);
    ctStatusLabel_ = new QLabel(QStringLiteral("Idle"), ctGroup);
    ctTimingLabel_ = new QLabel(QStringLiteral("Elapsed 0:00 / remaining --"), ctGroup);
    ctTimingLabel_->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    ctProgressBar_ = new QProgressBar(ctGroup);
    ctProgressBar_->setRange(0, 1000);
    ctProgressBar_->setValue(0);
    ctProgressBar_->setTextVisible(true);
    ctProgressBar_->setFormat(QStringLiteral("%p%"));
    ctProgressBar_->setMaximumHeight(18);
    ctWriterLabel_ = new QLabel(QStringLiteral("16 threads, 0.0 MiB/s, saved 0"), ctGroup);
    ctPvcamRingLabel_ = new QLabel(QStringLiteral("Inactive"), ctGroup);
    ctBufferLabel_ = new QLabel(QStringLiteral("0 / 128 frames, 0.0 / 2.5 GiB"), ctGroup);
    ctFrameTimingLabel_ = new QLabel(QStringLiteral("-"), ctGroup);
    // Long status and timing text must not push the motor Go column out of view.
    for (auto* label : {ctStatusLabel_, ctTimingLabel_, ctWriterLabel_, ctPvcamRingLabel_,
                        ctBufferLabel_, ctFrameTimingLabel_})
        label->setWordWrap(true);
    ctStartButton_ = new QPushButton(QStringLiteral("Start"), ctGroup);
    ctStopButton_ = new QPushButton(QStringLiteral("Stop"), ctGroup);
    ctStopButton_->setEnabled(false);
    ctStopButton_->setStyleSheet(QStringLiteral(
        "QPushButton:enabled { background: #b00020; color: white; font-weight: 600; }"
        "QPushButton:disabled { background: #d0d0d0; color: #777777; font-weight: 600; }"));
    auto* ctButtonLayout = new QHBoxLayout();
    ctButtonLayout->setContentsMargins(0, 0, 0, 0);
    ctButtonLayout->addWidget(ctStartButton_);
    mosaicPauseButton_=new QPushButton(QStringLiteral("拍完本套暂停"),ctGroup);
    mosaicPauseButton_->setVisible(false);
    mosaicPauseButton_->setCheckable(true);
    ctButtonLayout->addWidget(mosaicPauseButton_);
    connect(mosaicPauseButton_,&QPushButton::clicked,this,[this](bool on) {
        if (!mosaicFormalMode_) return;
        mosaicPauseRequested_=on;
        mosaicPauseButton_->setText(on ? QStringLiteral("取消暂停") : QStringLiteral("拍完本套暂停"));
        appendLog(on ? "Mosaic will pause after this CT." : "Mosaic pause cancelled.");
    });
    ctButtonLayout->addWidget(ctStopButton_);
    auto* ctButtonWidget = new QWidget(ctGroup);
    ctButtonWidget->setLayout(ctButtonLayout);
    auto* ctStatusLayout = new QHBoxLayout();
    ctStatusLayout->setContentsMargins(0, 0, 0, 0);
    ctStatusLayout->setSpacing(8);
    ctStatusLayout->addWidget(ctStatusLabel_);
    ctStatusLayout->addWidget(ctTimingLabel_, 1);
    auto* ctStatusWidget = new QWidget(ctGroup);
    ctStatusWidget->setLayout(ctStatusLayout);
    ctForm->addRow(QStringLiteral("Beginning Angle"), ctBeginningAngleSpin_);
    ctForm->addRow(QStringLiteral("Mode"), ctModeTabs_);
    ctForm->addRow(QStringLiteral("Save Path"), ctSaveWidget);
    ctForm->addRow(QStringLiteral("Projection Num"), ctProjectionNumSpin_);
    ctForm->addRow(QStringLiteral("TIFF Writer Threads"), ctTiffThreadsSpin_);
    ctForm->addRow(QStringLiteral("Status"), ctStatusWidget);
    ctForm->addRow(QStringLiteral("Progress"), ctProgressBar_);
    ctForm->addRow(QStringLiteral("Writer"), ctWriterLabel_);
    ctForm->addRow(QStringLiteral("DCAM Ring"), ctPvcamRingLabel_);
    ctForm->addRow(QStringLiteral("Buffer"), ctBufferLabel_);
    ctForm->addRow(QStringLiteral("Frame Timing"), ctFrameTimingLabel_);
    ctForm->addRow(ctButtonWidget);
    hardwareLayout->addWidget(ctGroup);

    auto* axisGroup = new QGroupBox(QStringLiteral("S7  ·  ARIES  /  Table 0"), hardwareHost);
    axisGroup->setObjectName("s7Axes");
    auto* axisLayout = new QGridLayout(axisGroup);
    axisLayout->setContentsMargins(8, 8, 8, 8);
    axisLayout->setHorizontalSpacing(4);
    axisLayout->setVerticalSpacing(4);
    axisLayout->setColumnMinimumWidth(0, 70);
    axisLayout->setColumnMinimumWidth(1, 78);
    axisLayout->setColumnMinimumWidth(2, 34);
    axisLayout->setColumnMinimumWidth(3, 126);
    axisLayout->setColumnMinimumWidth(4, 76);
    axisLayout->setColumnMinimumWidth(5, 40);
    motorMotionHeader_ = new QWidget(axisGroup);
    auto* motionHeaderLayout = new QGridLayout(motorMotionHeader_);
    motionHeaderLayout->setContentsMargins(0, 0, 0, 0);
    motionHeaderLayout->setHorizontalSpacing(4);
    motionHeaderLayout->setColumnMinimumWidth(0, 70);
    motionHeaderLayout->setColumnMinimumWidth(1, 78);
    motionHeaderLayout->setColumnMinimumWidth(2, 34);
    motionHeaderLayout->setColumnMinimumWidth(3, 126);
    motionHeaderLayout->setColumnMinimumWidth(4, 76);
    motionHeaderLayout->setColumnMinimumWidth(5, 40);
    motionHeaderLayout->addWidget(new QLabel(QString(), motorMotionHeader_), 0, 0);
    motionHeaderLayout->addWidget(makeCenteredHeader(QStringLiteral("Current"), motorMotionHeader_), 0, 1);
    motionHeaderLayout->addWidget(new QLabel(QString(), motorMotionHeader_), 0, 2);
    motionHeaderLayout->addWidget(makeCenteredHeader(QStringLiteral("Relative"), motorMotionHeader_), 0, 3);
    motionHeaderLayout->addWidget(makeCenteredHeader(QStringLiteral("Absolute"), motorMotionHeader_), 0, 4);
    motionHeaderLayout->addWidget(new QLabel(QString(), motorMotionHeader_), 0, 5);
    axisLayout->addWidget(motorMotionHeader_, 0, 0, 1, 6);

    motorSpeedHeader_ = new QWidget(axisGroup);
    auto* speedHeaderLayout = new QHBoxLayout(motorSpeedHeader_);
    speedHeaderLayout->setContentsMargins(0, 0, 0, 0);
    speedHeaderLayout->setSpacing(kMotorSpeedColumnSpacing);
    auto* speedHeaderSpacer = new QWidget(motorSpeedHeader_);
    speedHeaderSpacer->setFixedWidth(kMotorSpeedColumnsLeftOffset);
    speedHeaderLayout->addWidget(speedHeaderSpacer);
    auto* baseHeader = makeCenteredHeader(QStringLiteral("Start Speed/s"), motorSpeedHeader_);
    auto* speedHeader = makeCenteredHeader(QStringLiteral("Top Speed/s"), motorSpeedHeader_);
    auto* accelHeader = makeCenteredHeader(QStringLiteral("Ramp (s)"), motorSpeedHeader_);
    baseHeader->setFixedWidth(kMotorSpeedColumnWidth);
    speedHeader->setFixedWidth(kMotorSpeedColumnWidth);
    accelHeader->setFixedWidth(kMotorSpeedColumnWidth);
    speedHeaderLayout->addWidget(baseHeader);
    speedHeaderLayout->addWidget(speedHeader);
    speedHeaderLayout->addWidget(accelHeader);
    speedHeaderLayout->addStretch();
    axisLayout->addWidget(motorSpeedHeader_, 0, 0, 1, 6);
    motorSpeedHeader_->hide();

    int axisRow = 1;
    for (const auto& def : s7::axes)
    {
        MotorAxisUi axisUi;
        axisUi.name = QString::fromLatin1(def.name);
        axisUi.axis = def.axis;
        axisUi.pulsePerUnit = def.pulsePerUnit;
        axisUi.unit = motorDisplayUnit(QString::fromLatin1(def.unit));
        // Align limits with representable pulses so UI rounding cannot pass
        // a one-pulse-over-limit target to the controller.
        axisUi.softMin = std::ceil(def.softMin * def.pulsePerUnit) / def.pulsePerUnit;
        axisUi.softMax = std::floor(def.softMax * def.pulsePerUnit) / def.pulsePerUnit;

        auto* axisName = new QLabel("S7_" + axisUi.name, axisGroup);
        axisName->setObjectName("S7_" + axisUi.name);
        if (!def.calibrated) axisName->setStyleSheet("color:#986306;");
        axisName->setToolTip(QStringLiteral("A%1 %2\n%3\n%4\nSoft range: %5 to %6 %7")
            .arg(def.axis)
            .arg(QString::fromLatin1(def.channel))
            .arg(QString::fromLatin1(def.model))
            .arg(QString::fromLatin1(def.function))
            .arg(def.softMin, 0, 'f', 4)
            .arg(def.softMax, 0, 'f', 4)
            .arg(axisUi.unit));
        axisUi.nameLabel = axisName;
        axisUi.positionLabel = new QLabel(QStringLiteral("-"), axisGroup);
        axisUi.positionLabel->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
        axisUi.positionLabel->setFixedWidth(78);
        axisUi.unitLabel = new QLabel(axisUi.unit, axisGroup);
        axisUi.unitLabel->setAlignment(Qt::AlignCenter);
        axisUi.unitLabel->setFixedWidth(34);
        axisUi.statusLabel = new QLabel(QStringLiteral(""), axisGroup);
        axisUi.statusLabel->setVisible(false);
        axisUi.relativeMinusButton = makeCompactMotorButton(QStringLiteral("-"), axisGroup);
        axisUi.relativeSpin = makeSpin<QDoubleSpinBox>(axisGroup, 0.0, std::abs(def.softMax - def.softMin), def.defaultStep);
        configureMotorSpinBox(axisUi.relativeSpin, 4, 76);
        const int places = axisUi.unit == "°" ? 4 : (def.axis == 20 ? 2 : 1);
        axisUi.relativeSpin->setDecimals(places);
        axisUi.relativeSpin->setValue(def.defaultStep);
        axisUi.relativePlusButton = makeCompactMotorButton(QStringLiteral("+"), axisGroup);
        axisUi.absoluteSpin = makeSpin<QDoubleSpinBox>(axisGroup, def.softMin, def.softMax, def.defaultStep);
        configureMotorSpinBox(axisUi.absoluteSpin, 4, 76);
        axisUi.absoluteSpin->setDecimals(places);
        axisUi.absoluteSpin->setValue(0.0);
        axisUi.goButton = new QPushButton(QStringLiteral("Go"), axisGroup);
        axisUi.goButton->setFixedWidth(40);
        axisUi.speedUnitLabel = new QLabel(axisUi.unit, axisGroup);
        axisUi.speedUnitLabel->setAlignment(Qt::AlignCenter);
        axisUi.speedUnitLabel->setFixedWidth(34);
        axisUi.baseSpeedSpin = makeSpin<QDoubleSpinBox>(axisGroup, 0.0001, 1000000.0, (def.startPps / def.pulsePerUnit));
        configureMotorSpinBox(axisUi.baseSpeedSpin, 4, kMotorSpeedColumnWidth);
        axisUi.baseSpeedSpin->setValue((def.startPps / def.pulsePerUnit));
        axisUi.baseSpeedSpin->setToolTip(QStringLiteral("Stored RTB0 start speed in %1/s.").arg(axisUi.unit));
        axisUi.speedSpin = makeSpin<QDoubleSpinBox>(axisGroup, 0.0001, 1000000.0, (def.topPps / def.pulsePerUnit));
        configureMotorSpinBox(axisUi.speedSpin, 4, kMotorSpeedColumnWidth);
        axisUi.speedSpin->setValue((def.topPps / def.pulsePerUnit));
        axisUi.speedSpin->setToolTip(QStringLiteral("Stored RTB0 top speed in %1/s.").arg(axisUi.unit));
        axisUi.accelSpin = makeSpin<QDoubleSpinBox>(axisGroup, 0.01, 100.0, 0.01);
        configureMotorSpinBox(axisUi.accelSpin, 2, kMotorSpeedColumnWidth);
        axisUi.accelSpin->setValue((def.rampTicks / 100.0));
        axisUi.accelSpin->setToolTip(QStringLiteral("Stored RTB0 acceleration and deceleration in seconds. Checked at connection and before motion."));
        for (auto* spin : {axisUi.baseSpeedSpin, axisUi.speedSpin, axisUi.accelSpin})
            spin->setReadOnly(true);
        if (!def.calibrated)
        {
            // Show raw pps for uncalibrated tilt axes.
            axisUi.speedUnitLabel->setText("pps");
            axisUi.baseSpeedSpin->setValue(def.startPps);
            axisUi.speedSpin->setValue(def.topPps);
            axisUi.baseSpeedSpin->setToolTip("RTB0 start speed in pulses/s");
            axisUi.speedSpin->setToolTip("RTB0 top speed in pulses/s");
        }
        axisUi.speedSpin->setDecimals(def.calibrated ? places : 0);
        axisUi.baseSpeedSpin->setDecimals(def.calibrated ? places : 0);
        axisUi.speedUnitLabel->hide();
        auto* speedLayout = new QHBoxLayout();
        speedLayout->setContentsMargins(0, 0, 0, 0);
        speedLayout->setSpacing(kMotorSpeedColumnSpacing);
        speedLayout->addWidget(axisUi.baseSpeedSpin);
        speedLayout->addWidget(axisUi.speedSpin);
        speedLayout->addWidget(axisUi.accelSpin);
        auto* speedWidget = new QWidget(axisGroup);
        speedWidget->setLayout(speedLayout);
        speedWidget->setFixedWidth(kMotorSpeedColumnWidth * 3 + kMotorSpeedColumnSpacing * 2);
        speedWidget->hide();
        axisUi.speedWidget = speedWidget;

        axisLayout->addWidget(axisName, axisRow, 0);
        axisLayout->addWidget(axisUi.positionLabel, axisRow, 1);
        axisLayout->addWidget(axisUi.unitLabel, axisRow, 2);
        auto* relativeLayout = new QHBoxLayout();
        relativeLayout->setContentsMargins(0, 0, 0, 0);
        relativeLayout->setSpacing(0);
        relativeLayout->addWidget(axisUi.relativeMinusButton);
        relativeLayout->addWidget(axisUi.relativeSpin);
        relativeLayout->addWidget(axisUi.relativePlusButton);
        auto* relativeWidget = new QWidget(axisGroup);
        relativeWidget->setLayout(relativeLayout);
        relativeWidget->setFixedWidth(124);
        axisUi.relativeWidget = relativeWidget;
        axisLayout->addWidget(relativeWidget, axisRow, 3);
        axisLayout->addWidget(axisUi.absoluteSpin, axisRow, 4);
        axisLayout->addWidget(axisUi.goButton, axisRow, 5);
        axisLayout->addWidget(axisUi.speedUnitLabel, axisRow, 2);
        axisLayout->addWidget(axisUi.speedWidget, axisRow, 3, 1, 3);

        const QString axisKey = axisUi.name;
        connect(axisUi.relativeMinusButton, &QPushButton::clicked, this, [this, axisKey]() {
            moveMotorAxisRelative(axisKey, -1);
        });
        connect(axisUi.relativePlusButton, &QPushButton::clicked, this, [this, axisKey]() {
            moveMotorAxisRelative(axisKey, 1);
        });
        connect(axisUi.goButton, &QPushButton::clicked, this, [this, axisKey]() {
            moveMotorAxis(axisKey);
        });
        if (axisKey == QStringLiteral("R") && axisUi.speedSpin)
        {
            connect(axisUi.speedSpin, qOverload<double>(&QDoubleSpinBox::valueChanged), this, [this](double) {
                updateCtFlyDerivedParams();
            });
        }

        motorAxes_.insert(axisKey, axisUi);
        motorAxisNamesByNumber_.insert(axisUi.axis, axisKey);
        ++axisRow;
    }
    motorModeButton_ = new QPushButton(QStringLiteral("Speed"), axisGroup);
    motorStopAllButton_ = new QPushButton(QStringLiteral("Stop"), axisGroup);
    s7MotorMotionHeader_ = motorMotionHeader_;
    s7MotorSpeedHeader_ = motorSpeedHeader_;
    s7MotorModeButton_ = motorModeButton_;
    s7MotorStopAllButton_ = motorStopAllButton_;
    motorModeButton_->setObjectName("s7Speed");
    motorStopAllButton_->setStyleSheet(QStringLiteral("QPushButton { background: #b00020; color: white; font-weight: 600; }"));
    connect(motorModeButton_, &QPushButton::clicked, this, &MainWindow::toggleMotorSpeedMode);
    connect(motorStopAllButton_, &QPushButton::clicked, this, &MainWindow::stopAllMotorAxes);
    axisLayout->addWidget(motorModeButton_, axisRow, 0, 1, 3);
    axisLayout->addWidget(motorStopAllButton_, axisRow, 3, 1, 3);
    hardwareLayout->addWidget(axisGroup);
    s7AxisGroup_ = axisGroup;
    {
    auto* s5AxisGroup = new QGroupBox(QStringLiteral("S5 / ARIES / Table 0"), hardwareHost);
    s5AxisGroup->setObjectName("s5Axes");
    auto* s5AxisLayout = new QGridLayout(s5AxisGroup);
    s5AxisLayout->setContentsMargins(8, 8, 8, 8);
    s5AxisLayout->setHorizontalSpacing(4);
    s5AxisLayout->setVerticalSpacing(4);
    s5AxisLayout->setColumnMinimumWidth(0, 70);
    s5AxisLayout->setColumnMinimumWidth(1, 78);
    s5AxisLayout->setColumnMinimumWidth(2, 34);
    s5AxisLayout->setColumnMinimumWidth(3, 126);
    s5AxisLayout->setColumnMinimumWidth(4, 76);
    s5AxisLayout->setColumnMinimumWidth(5, 40);
    s5MotorMotionHeader_ = new QWidget(s5AxisGroup);
    auto* motionHeaderLayout = new QGridLayout(s5MotorMotionHeader_);
    motionHeaderLayout->setContentsMargins(0, 0, 0, 0);
    motionHeaderLayout->setHorizontalSpacing(4);
    motionHeaderLayout->setColumnMinimumWidth(0, 70);
    motionHeaderLayout->setColumnMinimumWidth(1, 78);
    motionHeaderLayout->setColumnMinimumWidth(2, 34);
    motionHeaderLayout->setColumnMinimumWidth(3, 126);
    motionHeaderLayout->setColumnMinimumWidth(4, 76);
    motionHeaderLayout->setColumnMinimumWidth(5, 40);
    motionHeaderLayout->addWidget(new QLabel(QString(), s5MotorMotionHeader_), 0, 0);
    motionHeaderLayout->addWidget(makeCenteredHeader(QStringLiteral("Current"), s5MotorMotionHeader_), 0, 1);
    motionHeaderLayout->addWidget(new QLabel(QString(), s5MotorMotionHeader_), 0, 2);
    motionHeaderLayout->addWidget(makeCenteredHeader(QStringLiteral("Relative"), s5MotorMotionHeader_), 0, 3);
    motionHeaderLayout->addWidget(makeCenteredHeader(QStringLiteral("Absolute"), s5MotorMotionHeader_), 0, 4);
    motionHeaderLayout->addWidget(new QLabel(QString(), s5MotorMotionHeader_), 0, 5);
    s5AxisLayout->addWidget(s5MotorMotionHeader_, 0, 0, 1, 6);

    s5MotorSpeedHeader_ = new QWidget(s5AxisGroup);
    auto* speedHeaderLayout = new QHBoxLayout(s5MotorSpeedHeader_);
    speedHeaderLayout->setContentsMargins(0, 0, 0, 0);
    speedHeaderLayout->setSpacing(kMotorSpeedColumnSpacing);
    auto* speedHeaderSpacer = new QWidget(s5MotorSpeedHeader_);
    speedHeaderSpacer->setFixedWidth(kMotorSpeedColumnsLeftOffset);
    speedHeaderLayout->addWidget(speedHeaderSpacer);
    auto* baseHeader = makeCenteredHeader(QStringLiteral("Start Speed/s"), s5MotorSpeedHeader_);
    auto* speedHeader = makeCenteredHeader(QStringLiteral("Top Speed/s"), s5MotorSpeedHeader_);
    auto* accelHeader = makeCenteredHeader(QStringLiteral("Ramp (s)"), s5MotorSpeedHeader_);
    baseHeader->setFixedWidth(kMotorSpeedColumnWidth);
    speedHeader->setFixedWidth(kMotorSpeedColumnWidth);
    accelHeader->setFixedWidth(kMotorSpeedColumnWidth);
    speedHeaderLayout->addWidget(baseHeader);
    speedHeaderLayout->addWidget(speedHeader);
    speedHeaderLayout->addWidget(accelHeader);
    speedHeaderLayout->addStretch();
    s5AxisLayout->addWidget(s5MotorSpeedHeader_, 0, 0, 1, 6);
    s5MotorSpeedHeader_->hide();

    int s5AxisRow = 1;
    for (const auto& def : s5::axes)
    {
        MotorAxisUi axisUi;
        axisUi.name = QString::fromLatin1(def.name);
        axisUi.axis = def.axis;
        axisUi.pulsePerUnit = def.pulsePerUnit;
        axisUi.unit = motorDisplayUnit(QString::fromLatin1(def.unit));
        // Align limits with representable pulses so UI rounding cannot pass
        // a one-pulse-over-limit target to the controller.
        axisUi.softMin = std::ceil(def.softMin * def.pulsePerUnit) / def.pulsePerUnit;
        axisUi.softMax = std::floor(def.softMax * def.pulsePerUnit) / def.pulsePerUnit;

        auto* axisName = new QLabel("S5_" + axisUi.name, s5AxisGroup);
        axisName->setObjectName("S5_" + axisUi.name);
        if (!def.calibrated) axisName->setStyleSheet("color:#986306;");
        axisName->setToolTip(QStringLiteral("A%1 %2\n%3\n%4\nSoft range: %5 to %6 %7")
            .arg(def.axis)
            .arg(QString::fromLatin1(def.channel))
            .arg(QString::fromLatin1(def.model))
            .arg(QString::fromLatin1(def.function))
            .arg(def.softMin, 0, 'f', 4)
            .arg(def.softMax, 0, 'f', 4)
            .arg(axisUi.unit));
        axisUi.nameLabel = axisName;
        axisUi.positionLabel = new QLabel(QStringLiteral("-"), s5AxisGroup);
        axisUi.positionLabel->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
        axisUi.positionLabel->setFixedWidth(78);
        axisUi.unitLabel = new QLabel(axisUi.unit, s5AxisGroup);
        axisUi.unitLabel->setAlignment(Qt::AlignCenter);
        axisUi.unitLabel->setFixedWidth(34);
        axisUi.statusLabel = new QLabel(QStringLiteral(""), s5AxisGroup);
        axisUi.statusLabel->setVisible(false);
        axisUi.relativeMinusButton = makeCompactMotorButton(QStringLiteral("-"), s5AxisGroup);
        axisUi.relativeSpin = makeSpin<QDoubleSpinBox>(s5AxisGroup, 0.0, std::abs(def.softMax - def.softMin), def.defaultStep);
        configureMotorSpinBox(axisUi.relativeSpin, 4, 76);
        const int places = axisUi.unit == "°" ? 4 : (def.axis == 20 ? 2 : 1);
        axisUi.relativeSpin->setDecimals(places);
        axisUi.relativeSpin->setValue(def.defaultStep);
        axisUi.relativePlusButton = makeCompactMotorButton(QStringLiteral("+"), s5AxisGroup);
        axisUi.absoluteSpin = makeSpin<QDoubleSpinBox>(s5AxisGroup, def.softMin, def.softMax, def.defaultStep);
        configureMotorSpinBox(axisUi.absoluteSpin, 4, 76);
        axisUi.absoluteSpin->setDecimals(places);
        axisUi.absoluteSpin->setValue(0.0);
        axisUi.goButton = new QPushButton(QStringLiteral("Go"), s5AxisGroup);
        axisUi.goButton->setFixedWidth(40);
        axisUi.speedUnitLabel = new QLabel(axisUi.unit, s5AxisGroup);
        axisUi.speedUnitLabel->setAlignment(Qt::AlignCenter);
        axisUi.speedUnitLabel->setFixedWidth(34);
        axisUi.baseSpeedSpin = makeSpin<QDoubleSpinBox>(s5AxisGroup, 0.0001, 1000000.0, (def.startPps / def.pulsePerUnit));
        configureMotorSpinBox(axisUi.baseSpeedSpin, 4, kMotorSpeedColumnWidth);
        axisUi.baseSpeedSpin->setValue((def.startPps / def.pulsePerUnit));
        axisUi.baseSpeedSpin->setToolTip(QStringLiteral("Stored RTB0 start speed in %1/s.").arg(axisUi.unit));
        axisUi.speedSpin = makeSpin<QDoubleSpinBox>(s5AxisGroup, 0.0001, 1000000.0, (def.topPps / def.pulsePerUnit));
        configureMotorSpinBox(axisUi.speedSpin, 4, kMotorSpeedColumnWidth);
        axisUi.speedSpin->setValue((def.topPps / def.pulsePerUnit));
        axisUi.speedSpin->setToolTip(QStringLiteral("Stored RTB0 top speed in %1/s.").arg(axisUi.unit));
        axisUi.accelSpin = makeSpin<QDoubleSpinBox>(s5AxisGroup, 0.01, 100.0, 0.01);
        configureMotorSpinBox(axisUi.accelSpin, 2, kMotorSpeedColumnWidth);
        axisUi.accelSpin->setValue((def.rampTicks / 100.0));
        axisUi.accelSpin->setToolTip(QStringLiteral("Stored RTB0 acceleration and deceleration in seconds. Checked at connection and before motion."));
        for (auto* spin : {axisUi.baseSpeedSpin, axisUi.speedSpin, axisUi.accelSpin})
            spin->setReadOnly(true);
        if (!def.calibrated)
        {
            // Show raw pps for uncalibrated tilt axes.
            axisUi.speedUnitLabel->setText("pps");
            axisUi.baseSpeedSpin->setValue(def.startPps);
            axisUi.speedSpin->setValue(def.topPps);
            axisUi.baseSpeedSpin->setToolTip("RTB0 start speed in pulses/s");
            axisUi.speedSpin->setToolTip("RTB0 top speed in pulses/s");
        }
        axisUi.speedSpin->setDecimals(def.calibrated ? places : 0);
        axisUi.baseSpeedSpin->setDecimals(def.calibrated ? places : 0);
        axisUi.speedUnitLabel->hide();
        auto* speedLayout = new QHBoxLayout();
        speedLayout->setContentsMargins(0, 0, 0, 0);
        speedLayout->setSpacing(kMotorSpeedColumnSpacing);
        speedLayout->addWidget(axisUi.baseSpeedSpin);
        speedLayout->addWidget(axisUi.speedSpin);
        speedLayout->addWidget(axisUi.accelSpin);
        auto* speedWidget = new QWidget(s5AxisGroup);
        speedWidget->setLayout(speedLayout);
        speedWidget->setFixedWidth(kMotorSpeedColumnWidth * 3 + kMotorSpeedColumnSpacing * 2);
        speedWidget->hide();
        axisUi.speedWidget = speedWidget;

        s5AxisLayout->addWidget(axisName, s5AxisRow, 0);
        s5AxisLayout->addWidget(axisUi.positionLabel, s5AxisRow, 1);
        s5AxisLayout->addWidget(axisUi.unitLabel, s5AxisRow, 2);
        auto* relativeLayout = new QHBoxLayout();
        relativeLayout->setContentsMargins(0, 0, 0, 0);
        relativeLayout->setSpacing(0);
        relativeLayout->addWidget(axisUi.relativeMinusButton);
        relativeLayout->addWidget(axisUi.relativeSpin);
        relativeLayout->addWidget(axisUi.relativePlusButton);
        auto* relativeWidget = new QWidget(s5AxisGroup);
        relativeWidget->setLayout(relativeLayout);
        relativeWidget->setFixedWidth(124);
        axisUi.relativeWidget = relativeWidget;
        s5AxisLayout->addWidget(relativeWidget, s5AxisRow, 3);
        s5AxisLayout->addWidget(axisUi.absoluteSpin, s5AxisRow, 4);
        s5AxisLayout->addWidget(axisUi.goButton, s5AxisRow, 5);
        s5AxisLayout->addWidget(axisUi.speedUnitLabel, s5AxisRow, 2);
        s5AxisLayout->addWidget(axisUi.speedWidget, s5AxisRow, 3, 1, 3);

        const QString axisKey = QStringLiteral("S5_") + axisUi.name;
        connect(axisUi.relativeMinusButton, &QPushButton::clicked, this, [this, axisKey]() {
            moveMotorAxisRelative(axisKey, -1);
        });
        connect(axisUi.relativePlusButton, &QPushButton::clicked, this, [this, axisKey]() {
            moveMotorAxisRelative(axisKey, 1);
        });
        connect(axisUi.goButton, &QPushButton::clicked, this, [this, axisKey]() {
            moveMotorAxis(axisKey);
        });
        if (axisKey == QStringLiteral("R") && axisUi.speedSpin)
        {
            connect(axisUi.speedSpin, qOverload<double>(&QDoubleSpinBox::valueChanged), this, [this](double) {
                updateCtFlyDerivedParams();
            });
        }

        motorAxes_.insert(axisKey, axisUi);
        motorAxisNamesByNumber_.insert(axisUi.axis, axisKey);
        ++s5AxisRow;
    }
    s5MotorModeButton_ = new QPushButton(QStringLiteral("Speed"), s5AxisGroup);
    s5MotorStopAllButton_ = new QPushButton(QStringLiteral("Stop"), s5AxisGroup);
    s5MotorModeButton_->setObjectName("s5Speed");
    s5MotorStopAllButton_->setStyleSheet(QStringLiteral("QPushButton { background: #b00020; color: white; font-weight: 600; }"));
    connect(s5MotorModeButton_, &QPushButton::clicked, this, &MainWindow::toggleMotorSpeedMode);
    connect(s5MotorStopAllButton_, &QPushButton::clicked, this, &MainWindow::stopAllMotorAxes);
    s5AxisLayout->addWidget(s5MotorModeButton_, s5AxisRow, 0, 1, 3);
    s5AxisLayout->addWidget(s5MotorStopAllButton_, s5AxisRow, 3, 1, 3);
    hardwareLayout->addWidget(s5AxisGroup);
    s5AxisGroup_ = s5AxisGroup;
    s5AxisGroup_->hide();
    for (const auto& def : s7::axes)
        activeMotorAxisKeys_.insert(QString::fromLatin1(def.name));
    }
    hardwareLayout->addStretch();
    hardwareScroll->setWidget(hardwareHost);
    mainLayout->addWidget(hardwareScroll, 2);

    auto* scroll = new QScrollArea(central);
    scroll->setWidgetResizable(true);
    scroll->setMinimumWidth(300);
    auto* settingsHost = new QWidget(scroll);
    auto* settingsLayout = new QVBoxLayout(settingsHost);
    settingsLayout->setContentsMargins(6, 6, 6, 6);
    settingsLayout->setSpacing(6);

    auto* reconQueueGroup = new QGroupBox(QStringLiteral("Recon Queue"), settingsHost);
    auto* reconQueueLayout = new QVBoxLayout(reconQueueGroup);
    reconQueueLayout->setContentsMargins(8, 8, 8, 8);
    reconQueueList_ = new QListWidget(reconQueueGroup);
    reconQueueList_->setMinimumHeight(80);
    reconQueueList_->setMaximumHeight(140);
    reconQueueLayout->addWidget(reconQueueList_);
    auto* reconQueueButtonLayout = new QHBoxLayout();
    reconQueueUpButton_ = new QPushButton(QStringLiteral("Up"), reconQueueGroup);
    reconQueueDownButton_ = new QPushButton(QStringLiteral("Down"), reconQueueGroup);
    reconQueueRemoveButton_ = new QPushButton(QStringLiteral("Remove"), reconQueueGroup);
    reconQueueCurrentButton_ = new QPushButton(QStringLiteral("Queue Current Recon"), reconQueueGroup);
    reconQueueImportButton_ = new QPushButton(QStringLiteral("Import Job"), reconQueueGroup);
    connect(reconQueueImportButton_, &QPushButton::clicked, this, [this]() {
        if (mosaicRunning_ || controller_.isBusy()) { appendLog("Finish active work before importing reconstruction jobs."); return; }
        const auto files = QFileDialog::getOpenFileNames(this, "Import reconstruction.json", {}, "JSON (*.json)");
        for (const auto &path : files) {
            QJsonObject job;
            if (!readJsonFile(path, &job) || job.value("TYPE").toString() != "CT_STREAM_RECON_JOB" ||
                job.value("STATUS").toString() != "queued") {
                appendLog("Import rejected: select a queued reconstruction.json: " + path); continue;
            }
            if (!hasSupportedReconMethod(job)) {
                appendLog("Unsupported reconstruction method. Queue a new OfflineFBP job from the projections: " + path);
                continue;
            }
            if (!reconQueuePaths_.contains(path)) reconQueuePaths_.append(path);
        }
        refreshReconQueue();
        startNextQueuedReconstruction();
    });
    reconQueueButtonLayout->addWidget(reconQueueUpButton_);
    reconQueueButtonLayout->addWidget(reconQueueDownButton_);
    reconQueueButtonLayout->addWidget(reconQueueRemoveButton_);
    reconQueueLayout->addLayout(reconQueueButtonLayout);
    reconQueueLayout->addWidget(reconQueueImportButton_);
    reconQueueLayout->addWidget(reconQueueCurrentButton_);
    settingsLayout->addWidget(reconQueueGroup);

    auto* ioGroup = new QGroupBox(QStringLiteral("IO"), settingsHost);
    auto* ioForm = new QFormLayout(ioGroup);
    watchDirEdit_ = new QLineEdit(ioGroup);
    auto* watchBrowse = new QPushButton(QStringLiteral("..."), ioGroup);
    connect(watchBrowse, &QPushButton::clicked, this, &MainWindow::browseWatchDir);
    connect(watchDirEdit_, &QLineEdit::editingFinished, this, [this]() {
        importScanManifestForUi(watchDirEdit_->text());
    });
    auto* watchLayout = new QHBoxLayout();
    watchLayout->addWidget(watchDirEdit_);
    watchLayout->addWidget(watchBrowse);
    auto* watchWidget = new QWidget(ioGroup);
    watchWidget->setLayout(watchLayout);
    ioForm->addRow(QStringLiteral("Watch Dir"), watchWidget);
    saveDirEdit_ = new QLineEdit(ioGroup);
    auto* saveBrowseBtn = new QPushButton(QStringLiteral("..."), ioGroup);
    connect(saveBrowseBtn, &QPushButton::clicked, this, &MainWindow::browseSaveDir);
    auto* saveLayout = new QHBoxLayout();
    saveLayout->addWidget(saveDirEdit_);
    saveLayout->addWidget(saveBrowseBtn);
    auto* saveWidget = new QWidget(ioGroup);
    saveWidget->setLayout(saveLayout);
    ioForm->addRow(QStringLiteral("Save Dir"), saveWidget);
    correctionModeCombo_ = makeCombo(ioGroup);
    correctionModeCombo_->addItems({ "None", "Flat", "Flat-Dark" });
    ioForm->addRow(QStringLiteral("Correction"), correctionModeCombo_);
    reconMethodCombo_ = makeCombo(ioGroup);
    reconMethodCombo_->addItems({ "RealTimeFBP", "OfflineFBP" });
    ioForm->addRow(QStringLiteral("Recon Method"), reconMethodCombo_);
    connect(reconMethodCombo_, &QComboBox::currentTextChanged,
        this, &MainWindow::updateReconMethodUiState);
    tomoPrefixEdit_ = new QLineEdit(ioGroup);
    flatPrefixEdit_ = new QLineEdit(ioGroup);
    darkPrefixEdit_ = new QLineEdit(ioGroup);
    // CT filenames are fixed by the current dataset format. Keep the legacy
    // widgets alive internally for now while removing them from the normal UI.
    tomoPrefixEdit_->hide();
    flatPrefixEdit_->hide();
    darkPrefixEdit_->hide();
    paddingSpin_ = makeSpin<QSpinBox>(ioGroup, 1, 10, 1);
    extCombo_ = makeCombo(ioGroup);
    extCombo_->addItems({ "tif", "tiff" });
    paddingSpin_->hide();
    extCombo_->hide();
    file0Edit_ = new QLineEdit(ioGroup);
    file180Edit_ = new QLineEdit(ioGroup);
    file0Edit_->hide();
    file180Edit_->hide();
    savePrefixEdit_ = new QLineEdit(ioGroup);
    saveDepthCombo_ = makeCombo(ioGroup);
    saveDepthCombo_->addItems({ "8bit", "16bit", "32bit" });
    saveFormatCombo_ = makeCombo(ioGroup);
    saveFormatCombo_->addItems({ "tif", "tiff" });
    tiffThreadsSpin_ = makeSpin<QSpinBox>(ioGroup, 1, 64, 1);
    ioForm->addRow(QStringLiteral("Save Prefix"), savePrefixEdit_);
    ioForm->addRow(QStringLiteral("Save Depth"), saveDepthCombo_);
    ioForm->addRow(QStringLiteral("Save Format"), saveFormatCombo_);
    ioForm->addRow(QStringLiteral("TIFF Threads"), tiffThreadsSpin_);
    settingsLayout->addWidget(ioGroup);

    auto* geoGroup = new QGroupBox(QStringLiteral("Geometry"), settingsHost);
    auto* geoForm = new QFormLayout(geoGroup);
    volWSpin_ = makeSpin<QSpinBox>(geoGroup, 1, 4096, 1);
    volHSpin_ = makeSpin<QSpinBox>(geoGroup, 1, 8192, 1);
    totalAnglesSpin_ = makeSpin<QSpinBox>(geoGroup, 1, 7200, 1);
    corAutoCheck_ = new QCheckBox(QStringLiteral("Auto COR"), geoGroup);
    corShiftSpin_ = makeSpin<QDoubleSpinBox>(geoGroup, -4000.0, 4000.0, 0.1);
    angleOffsetSpin_ = makeSpin<QDoubleSpinBox>(geoGroup, -180.0, 180.0, 0.1);
    volWSpin_->hide();
    volHSpin_->hide();
    totalAnglesSpin_->hide();
    geoForm->addRow(corAutoCheck_);
    geoForm->addRow(QStringLiteral("COR Shift"), corShiftSpin_);
    geoForm->addRow(QStringLiteral("Angle Offset"), angleOffsetSpin_);
    // Current CT format always performs COR during reconstruction. Keep the
    // controls internally for config/result serialization, but remove them
    // from the normal operator UI.
    corAutoCheck_->hide();
    corShiftSpin_->hide();
    settingsLayout->addWidget(geoGroup);

    auto* phaseGroup = new QGroupBox(QStringLiteral("Phase"), settingsHost);
    auto* phaseForm = new QFormLayout(phaseGroup);
    phaseEnableCheck_ = new QCheckBox(QStringLiteral("Enable Paganin"), phaseGroup);
    energySpin_ = makeSpin<QDoubleSpinBox>(phaseGroup, 0.0, 500.0, 0.1);
    distanceSpin_ = makeSpin<QDoubleSpinBox>(phaseGroup, 0.0, 10.0, 0.001);
    pixelSpin_ = makeSpin<QDoubleSpinBox>(phaseGroup, 0.0, 1000.0, 0.1);
    alphaSpin_ = makeSpin<QDoubleSpinBox>(phaseGroup, 0.0, 10000.0, 1.0);
    phaseForm->addRow(phaseEnableCheck_);
    phaseForm->addRow(QStringLiteral("Energy keV"), energySpin_);
    phaseForm->addRow(QStringLiteral("Distance m"), distanceSpin_);
    phaseForm->addRow(QStringLiteral("Pixel um"), pixelSpin_);
    phaseForm->addRow(QStringLiteral("Alpha Ratio"), alphaSpin_);
    settingsLayout->addWidget(phaseGroup);

    auto* preprocessGroup = new QGroupBox(QStringLiteral("Preprocess"), settingsHost);
    auto* preprocessForm = new QFormLayout(preprocessGroup);
    stripeEnableCheck_ = new QCheckBox(QStringLiteral("Ring Removal"), preprocessGroup);
    stripeStrengthSpin_ = makeSpin<QSpinBox>(preprocessGroup, 0, 100, 5);
    stripeSigmaSpin_ = makeSpin<QDoubleSpinBox>(preprocessGroup, StripeConfig::minSigma, StripeConfig::maxSigma, 0.5);
    stripeSigmaSpin_->setDecimals(1);
    stripeEnableCheck_->setObjectName(QStringLiteral("ringRemoval"));
    stripeStrengthSpin_->setObjectName(QStringLiteral("ringStrength"));
    stripeSigmaSpin_->setObjectName(QStringLiteral("ringSigma"));
    stripeEnableCheck_->setToolTip(QStringLiteral("单套步进、飞扫及手动离线队列去环。需要完整角度投影，每段平场至少 32 张。实时重建和 Mosaic 自动重建保持原处理。"));
    stripeStrengthSpin_->setToolTip(QStringLiteral("扣除估算列偏差的百分比。建议从 95 开始。真实同心结构较多时降低强度，并与关闭去环的切片对照。"));
    stripeSigmaSpin_->setToolTip(QStringLiteral("探测器水平方向的高斯标准差，单位为原始像素。建议从 5 开始。增大可抑制更宽的条纹，也更可能削弱真实结构。"));
    stripeStrengthSpin_->setEnabled(false);
    stripeSigmaSpin_->setEnabled(false);
    connect(stripeEnableCheck_, &QCheckBox::toggled, stripeStrengthSpin_, &QWidget::setEnabled);
    connect(stripeEnableCheck_, &QCheckBox::toggled, stripeSigmaSpin_, &QWidget::setEnabled);
    taperSpin_ = makeSpin<QSpinBox>(preprocessGroup, 0, 0, 1);
    taperSpin_->setToolTip(QStringLiteral("固定为0：当前验证方案只使用 EDGE_EXTEND=256，不使用投影 Taper。"));
    flatGapSpin_ = makeSpin<QSpinBox>(preprocessGroup, 0, 20000, 1);
    flatNumSpin_ = makeSpin<QSpinBox>(preprocessGroup, 1, 10000, 1);
    filterCombo_ = makeCombo(preprocessGroup);
    filterCombo_->addItems({ "shepp-logan", "ram-lak", "cosine", "hamming", "hann" });
    preprocessForm->addRow(stripeEnableCheck_);
    preprocessForm->addRow(QStringLiteral("Strength (%)"), stripeStrengthSpin_);
    preprocessForm->addRow(QStringLiteral("Sigma (px)"), stripeSigmaSpin_);
    preprocessForm->addRow(QStringLiteral("Taper"), taperSpin_);
    preprocessForm->addRow(QStringLiteral("Flat Gap"), flatGapSpin_);
    preprocessForm->addRow(QStringLiteral("Flat Num"), flatNumSpin_);
    preprocessForm->addRow(QStringLiteral("Filter"), filterCombo_);
    settingsLayout->addWidget(preprocessGroup);

    auto* computeGroup = new QGroupBox(QStringLiteral("Compute"), settingsHost);
    auto* computeForm = new QFormLayout(computeGroup);
    batchSpin_ = makeSpin<QSpinBox>(computeGroup, 1, 200, 1);
    zChunkSpin_ = makeSpin<QSpinBox>(computeGroup, 1, 1024, 1);
    autoZChunkButton_ = new QPushButton(QStringLiteral("Auto Z Chunk"), computeGroup);
    gpuSpin_ = makeSpin<QSpinBox>(computeGroup, 0, 8, 1);
    zBlockSpin_ = makeSpin<QSpinBox>(computeGroup, 1, 64, 1);
    connect(autoZChunkButton_, &QPushButton::clicked, this, &MainWindow::autoSelectZChunk);
    computeForm->addRow(QStringLiteral("Batch"), batchSpin_);
    computeForm->addRow(QStringLiteral("Z Chunk"), zChunkSpin_);
    computeForm->addRow(autoZChunkButton_);
    computeForm->addRow(QStringLiteral("GPU"), gpuSpin_);
    computeForm->addRow(QStringLiteral("Z Block Split"), zBlockSpin_);
    settingsLayout->addWidget(computeGroup);

    settingsLayout->addStretch();
    scroll->setWidget(settingsHost);

    auto* rightPanel = new QWidget(central);
    auto* rightLayout = new QVBoxLayout(rightPanel);

    auto* imageRow = new QWidget(rightPanel);
    auto* imageRowLayout = new QHBoxLayout(imageRow);
    imageRowLayout->setContentsMargins(0, 0, 0, 0);

    auto* cameraPanel = new QWidget(imageRow);
    cameraPanel->setStyleSheet("background-color:#1e1e1e;border-radius:6px;");
    auto* cameraPanelLayout = new QVBoxLayout(cameraPanel);
    auto* cameraTitle = new QLabel(QStringLiteral("ORCA Projection"), cameraPanel);
    cameraTitle->setAlignment(Qt::AlignCenter);
    cameraTitle->setStyleSheet("color:#4fa7ff;font-weight:bold;font-size:16px;margin-bottom:5px;");
    cameraPanelLayout->addWidget(cameraTitle);
    cameraPreviewView_ = new ZoomPanImageView(cameraPanel);
    cameraPreviewView_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    cameraPreviewView_->setMinimumSize(200, 240);
    cameraPanelLayout->addWidget(cameraPreviewView_, 1);
    cameraPixelLabel_ = new QLabel(QStringLiteral("Camera x=- y=- value=-"), cameraPanel);
    cameraPixelLabel_->setStyleSheet("color:#dddddd;background:#2a2a2a;padding:3px 6px;border-radius:3px;");
    cameraPanelLayout->addWidget(cameraPixelLabel_);
    auto* cameraHistogramTitle = new QLabel(QStringLiteral("Projection Contrast"), cameraPanel);
    cameraHistogramTitle->setStyleSheet("color:#fff;");
    cameraPanelLayout->addWidget(cameraHistogramTitle);
    cameraHistogramWidget_ = new ContrastHistogramWidget(cameraPanel);
    cameraHistogramWidget_->setMinimumHeight(120);
    cameraHistogramWidget_->setMaximumHeight(180);
    cameraPanelLayout->addWidget(cameraHistogramWidget_);
    imageRowLayout->addWidget(cameraPanel, 1);

    auto* reconPanel = new QWidget(imageRow);
    reconPanel->setStyleSheet("background-color:#1e1e1e;border-radius:6px;");
    auto* reconPanelLayout = new QVBoxLayout(reconPanel);
    auto* reconTitle = new QLabel(QStringLiteral("CT Reconstruction Slice"), reconPanel);
    reconTitle->setObjectName("rightImageTitle");
    reconTitle->setAlignment(Qt::AlignCenter);
    reconTitle->setStyleSheet("color:#4fa7ff;font-weight:bold;font-size:16px;margin-bottom:5px;");
    reconPanelLayout->addWidget(reconTitle);
    reconPreviewView_ = new ZoomPanImageView(reconPanel);
    reconPreviewView_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    reconPreviewView_->setMinimumSize(200, 240);
    reconPanelLayout->addWidget(reconPreviewView_, 1);
    reconPixelLabel_ = new QLabel(QStringLiteral("Recon x=- y=- value=-"), reconPanel);
    reconPixelLabel_->setStyleSheet("color:#dddddd;background:#2a2a2a;padding:3px 6px;border-radius:3px;");
    reconPanelLayout->addWidget(reconPixelLabel_);

    auto* reconHistogramTitle = new QLabel(QStringLiteral("Slice Contrast"), reconPanel);
    reconHistogramTitle->setObjectName("rightHistogramTitle");
    reconHistogramTitle->setStyleSheet("color:#fff;");
    reconPanelLayout->addWidget(reconHistogramTitle);
    reconHistogramWidget_ = new ContrastHistogramWidget(reconPanel);
    reconHistogramWidget_->setMinimumHeight(120);
    reconHistogramWidget_->setMaximumHeight(180);
    reconPanelLayout->addWidget(reconHistogramWidget_);
    imageRowLayout->addWidget(reconPanel, 1);
    rightLayout->addWidget(imageRow, 1);

    auto* controlContainer = new QWidget(rightPanel);
    auto* controlLayout = new QVBoxLayout(controlContainer);
    logEdit_ = new QTextEdit(controlContainer);
    logEdit_->setReadOnly(true);
    logEdit_->setMaximumHeight(150);
    controlLayout->addWidget(logEdit_);
    progressBar_ = new QProgressBar(controlContainer);
    controlLayout->addWidget(progressBar_);
    auto* buttonLayout = new QHBoxLayout();
    startButton_ = new QPushButton(QStringLiteral("Start Recon"), controlContainer);
    stopButton_ = new QPushButton(QStringLiteral("Stop"), controlContainer);
    saveButton_ = new QPushButton(QStringLiteral("Save Slices"), controlContainer);
    stopButton_->setEnabled(false);
    saveButton_->setEnabled(false);
    buttonLayout->addWidget(startButton_);
    buttonLayout->addWidget(stopButton_);
    buttonLayout->addWidget(saveButton_);
    controlLayout->addLayout(buttonLayout);
    rightLayout->addWidget(controlContainer);
    mainLayout->addWidget(rightPanel, 3);
    reconstructionTabs_ = new QTabWidget(central);
    reconstructionTabs_->setObjectName("reconstructionTabs");
    reconstructionTabs_->setFixedWidth(350);
    reconstructionTabs_->addTab(scroll, "CT Recon");
    mosaicReconstructionPage_ = createMosaicReconstructionPage();
    reconstructionTabs_->addTab(mosaicReconstructionPage_, "Mosaic Recon");
    mainLayout->addWidget(reconstructionTabs_);
    connect(reconstructionTabs_, &QTabWidget::currentChanged, this, [this](int index) {
        const bool mosaicRecon = reconstructionTabs_->widget(index) == mosaicReconstructionPage_;
        startButton_->setText(mosaicRecon ? "Start Mosaic Recon" : "Start Recon");
        reconPreviewFitInitialized_=false;
        renderPreviewWithCurrentWindow();
    });

    writeStartupTrace(QStringLiteral("MainWindow UI constructed; starting camera worker"));
    startCameraWorker();
#ifdef CT_HAS_DCAM
    setupGratingLink(cameraGroup);
#endif
    writeStartupTrace(QStringLiteral("Camera worker started; starting motor worker"));
    startMotorWorker();
    writeStartupTrace(QStringLiteral("BL13HB: scheduling automatic ARIES connection"));
    updateMotorUiEnabled();

    writeStartupTrace(QStringLiteral("Connecting UI signals"));
    connect(cameraSnapButton_, &QPushButton::clicked, this, &MainWindow::snapCameraFrame);
    connect(cameraLiveButton_, &QPushButton::clicked, this, &MainWindow::toggleCameraLivePreview);
    connect(cameraApplyRoiButton_, &QPushButton::clicked, this, &MainWindow::applyCameraRoi);
    connect(cameraResetRoiButton_, &QPushButton::clicked, this, &MainWindow::resetCameraRoiFullFrame);
    connect(cameraPreviewView_, &ZoomPanImageView::imagePositionHovered, this, &MainWindow::updateCameraPixelHover);
    connect(cameraPreviewView_, &ZoomPanImageView::imagePositionLeft, this, [this]() {
        if (cameraPixelLabel_) { cameraPixelLabel_->setText(QStringLiteral("Camera x=- y=- value=-")); }
    });
    connect(reconPreviewView_, &ZoomPanImageView::imagePositionHovered, this, &MainWindow::updateReconPixelHover);
    connect(reconPreviewView_, &ZoomPanImageView::imagePositionLeft, this, [this]() {
        if (reconPixelLabel_) { reconPixelLabel_->setText(QStringLiteral("Recon x=- y=- value=-")); }
    });
    connect(ctStartButton_, &QPushButton::clicked, this, &MainWindow::startCtAcquisition);
    connect(ctStopButton_, &QPushButton::clicked, this, &MainWindow::stopCtAcquisition);
    connect(ctTimingCalibrateButton_, &QPushButton::clicked, this, &MainWindow::startTimingCalibration);
    connect(ctModeTabs_, &QTabWidget::currentChanged, this, [this](int) {
        if (!ctRunning_)
        {
            ctContinuousTimingStats_ = {};
            ctContinuousTimingDriftLevel_ = 0;
        }
        updateCtModeUiState();
        updateCtFlyDerivedParams();
        updateCtTimeSeriesDerivedParams();
        updateContinuousTimingUi();
    });
#ifdef CT_HAS_DCAM
    // Debounce edits so changing a value and its unit only restarts Live once.
    auto* exposureTimer = new QTimer(this);
    exposureTimer->setSingleShot(true);
    exposureTimer->setInterval(400);
    auto scheduleExposure = [this, exposureTimer]() {
        if (cameraLiveRunning_ && !applyingConfig_) exposureTimer->start();
    };
    connect(cameraExposureSpin_, &QDoubleSpinBox::valueChanged, this, scheduleExposure);
    connect(cameraExposureUnitCombo_, &QComboBox::currentTextChanged, this, scheduleExposure);
    connect(exposureTimer, &QTimer::timeout, this, [this]() {
        if (cameraLiveRunning_ && !ctRunning_ && !timingCalibrationRunning_) stopCameraLivePreview(true);
    });
    connect(cameraLiveButton_, &QPushButton::clicked, exposureTimer, &QTimer::stop);
#endif
    connect(cameraExposureSpin_, qOverload<double>(&QDoubleSpinBox::valueChanged), this, [this](double) {
        invalidateTimingCalibration(QStringLiteral("Exposure changed."));
        updateCtFlyDerivedParams();
        updateCtTimeSeriesDerivedParams();
    });
    connect(cameraExposureUnitCombo_, &QComboBox::currentTextChanged, this, [this](const QString&) {
        invalidateTimingCalibration(QStringLiteral("Exposure unit changed."));
        updateCtFlyDerivedParams();
        updateCtTimeSeriesDerivedParams();
    });
    connect(cameraRoiXSpin_, qOverload<int>(&QSpinBox::valueChanged), this, [this](int) {
        invalidateTimingCalibration(QStringLiteral("ROI changed."));
    });
    connect(cameraRoiYSpin_, qOverload<int>(&QSpinBox::valueChanged), this, [this](int) {
        invalidateTimingCalibration(QStringLiteral("ROI changed."));
    });
    connect(cameraRoiWidthSpin_, qOverload<int>(&QSpinBox::valueChanged), this, [this](int) {
        invalidateTimingCalibration(QStringLiteral("ROI changed."));
        updateCtFlyDerivedParams();
        updateCtTimeSeriesDerivedParams();
    });
    connect(cameraRoiHeightSpin_, qOverload<int>(&QSpinBox::valueChanged), this, [this](int) {
        invalidateTimingCalibration(QStringLiteral("ROI changed."));
        updateCtFlyDerivedParams();
        updateCtTimeSeriesDerivedParams();
    });
    connect(ctProjectionNumSpin_, qOverload<int>(&QSpinBox::valueChanged), this, [this](int) {
        if (ctModeTabs_->currentIndex() == kCtTabTimeSeries) updateCtModeUiState();
        updateCtFlyDerivedParams();
        updateCtTimeSeriesDerivedParams();
    });
    connect(ctFlyAllowedBlurSpin_, qOverload<double>(&QDoubleSpinBox::valueChanged), this, [this](double) {
        updateCtFlyDerivedParams();
    });
    if (ctTimeSeriesRawFrameStrideSpin_)
    {
        connect(ctTimeSeriesRawFrameStrideSpin_, qOverload<int>(&QSpinBox::valueChanged), this, [this](int) {
            updateCtTimeSeriesDerivedParams();
            updateCtProgressUi();
        });
    }
    connect(reconQueueUpButton_, &QPushButton::clicked, this, [this]() { moveSelectedReconQueueJob(-1); });
    connect(reconQueueDownButton_, &QPushButton::clicked, this, [this]() { moveSelectedReconQueueJob(1); });
    connect(reconQueueRemoveButton_, &QPushButton::clicked, this, &MainWindow::removeSelectedReconQueueJob);
    connect(reconQueueCurrentButton_, &QPushButton::clicked, this, &MainWindow::enqueueCurrentReconJob);
    connect(startButton_, &QPushButton::clicked, this, &MainWindow::startReconstruction);
    connect(stopButton_, &QPushButton::clicked, this, &MainWindow::stopReconstruction);
    connect(saveButton_, &QPushButton::clicked, this, &MainWindow::saveSlices);
    connect(cameraHistogramWidget_, &ContrastHistogramWidget::windowChanged, this, [this](double vmin, double vmax) {
        // Signals emitted by programmatic updates are blocked below.  A
        // signal that reaches this handler therefore represents an explicit
        // user adjustment and switches the camera preview to manual hold.
        cameraPreviewAutoWindow_ = false;
        currentCameraPreviewWindow_.lower = vmin;
        currentCameraPreviewWindow_.upper = vmax;
        renderCameraPreviewWithCurrentWindow();
    });
    connect(reconHistogramWidget_, &ContrastHistogramWidget::windowChanged, this, [this](double vmin, double vmax) {
        currentReconPreviewWindow_.lower = vmin;
        currentReconPreviewWindow_.upper = vmax;
        renderPreviewWithCurrentWindow();
    });

    connect(&controller_, &ReconstructionController::logMessage, this, &MainWindow::appendLog);
    connect(&controller_, &ReconstructionController::progressUpdated, this, [this](int current, int total) {
        progressBar_->setMaximum(total);
        progressBar_->setValue(current);
    });
    connect(&controller_, &ReconstructionController::previewSliceReady, this, &MainWindow::updatePreviewSlice);
    connect(&controller_, &ReconstructionController::busyChanged, this, &MainWindow::setBusy);
    connect(&controller_, &ReconstructionController::reconstructionCompleted, this, [this](bool hasVolume) {
        appendLog(QStringLiteral("Reconstruction completed."));
        if (!hasVolume)
        {
            appendLog(QStringLiteral("Offline reconstruction saved slices during reconstruction; random volume browsing and Save button are disabled."));
        }
        saveButton_->setEnabled(hasVolume);
        finishQueuedReconstruction(true, QStringLiteral("Reconstruction completed."));
    });
    connect(&controller_, &ReconstructionController::reconstructionFailed, this, [this](const QString& error) {
        appendLog(QStringLiteral("Error: %1").arg(error));
        finishQueuedReconstruction(false, error);
    });
    connect(&controller_, &ReconstructionController::corComputed, this, [this](double shift) {
        corShiftSpin_->setValue(shift);
        updateActiveQueueCor(shift);
    });
    connect(&controller_, &ReconstructionController::volumeGeometryResolved, this, [this](int volW, int volH) {
        volWSpin_->setValue(volW);
        volHSpin_->setValue(volH);
    });
    connect(&controller_, &ReconstructionController::saveCompleted, this, [this]() {
        appendLog(QStringLiteral("Save completed."));
    });
    connect(&controller_, &ReconstructionController::saveFailed, this, [this](const QString& error) {
        appendLog(QStringLiteral("Save error: %1").arg(error));
    });

    ctProgressTimer_ = new QTimer(this);
    ctProgressTimer_->setInterval(1000);
    connect(ctProgressTimer_, &QTimer::timeout, this, &MainWindow::updateCtProgressUi);
    updateCtProgressUi();

    const QString sessionConfigFile = sessionConfigPath();
    writeStartupTrace(QStringLiteral("Preparing recon queue"));
    reconQueueRefreshTimer_ = new QTimer(this);
    reconQueueRefreshTimer_->setSingleShot(true);
    reconQueueRefreshTimer_->setInterval(300);
    connect(reconQueueRefreshTimer_, &QTimer::timeout, this, &MainWindow::refreshReconQueue);
    reconQueuePollTimer_ = new QTimer(this);
    reconQueuePollTimer_->setInterval(1000);
    connect(reconQueuePollTimer_, &QTimer::timeout, this, [this]() {
        refreshReconQueue();
        startNextQueuedReconstruction();
    });
    reconQueuePollTimer_->start();
    refreshReconQueue();
    writeStartupTrace(QStringLiteral("Loading session config"));
    AppConfig loadedConfig = AppConfig::defaults();
    QString loadError;
    if (AppConfig::tryLoadFromJsonFile(sessionConfigFile, &loadedConfig, &loadError, true))
    {
        applyConfig(loadedConfig);
        appendLog(QStringLiteral("Loaded session parameters from last_session.json."));
    }
    else
    {
        applyDefaults();
        if (QFileInfo::exists(sessionConfigFile))
        {
            appendLog(QStringLiteral("Failed to load last_session.json: %1").arg(loadError));
        }
    }
    QString timingCacheError;
    if (!timingProfileCache_.load(timingProfileCachePath(), &timingCacheError))
    {
        appendLog(QStringLiteral("Timing profile cache unavailable; starting empty: %1").arg(timingCacheError));
    }
    else if (restoreTimingProfileForCurrentUi(true))
    {
        appendLog(QStringLiteral("Timing profile cache loaded: %1 profile(s).").arg(timingProfileCache_.size()));
    }
    appendLog(QStringLiteral("App executable: %1").arg(QCoreApplication::applicationFilePath()));
    appendLog(QStringLiteral("Build stamp: %1 %2")
        .arg(QString::fromLatin1(__DATE__), QString::fromLatin1(__TIME__)));
    if (!ctRecoveryStatePath().isEmpty()) inspectInterruptedCtSession();
    writeStartupTrace(QStringLiteral("MainWindow ctor complete"));
    QTimer::singleShot(0, this, &MainWindow::startNextQueuedReconstruction);
    QTimer::singleShot(5000, this, [this]() {
        if (cameraWarmOpenComplete_)
        {
            return;
        }
        cameraWarmOpenComplete_ = true;
        cameraWarmOpenCompletedMs_ = QDateTime::currentMSecsSinceEpoch();
        writeStartupTrace(QStringLiteral("camera warm open fallback timeout; allowing recon queue"));
        if (reconStartDeferredForCameraWarmOpen_)
        {
            reconStartDeferredForCameraWarmOpen_ = false;
            QTimer::singleShot(static_cast<int>(kReconQueueCameraSettleMs), this, &MainWindow::startNextQueuedReconstruction);
        }
    });
#ifdef CT_HAS_DCAM
    QTimer::singleShot(0, this, &MainWindow::requestMotorConnect);
#endif
}

MainWindow::~MainWindow()
{
    shutdownWorkers();
}

void MainWindow::applyDefaults()
{
    applyConfig(AppConfig::defaults());
}

void MainWindow::applyConfig(const AppConfig& config)
{
    applyingConfig_ = true;
    sessionConfig_ = config;
    watchDirEdit_->setText(config.io.watchDir);
    saveDirEdit_->setText(config.io.saveDir);
    correctionModeCombo_->setCurrentText(toString(config.io.correctionMode));
    reconMethodCombo_->setCurrentText(toString(config.io.reconMethod));
    tomoPrefixEdit_->setText(config.io.tomoPrefix);
    flatPrefixEdit_->setText(config.io.flatPrefix);
    darkPrefixEdit_->setText(config.io.darkPrefix);
    paddingSpin_->setValue(config.io.inputPadding);
    extCombo_->setCurrentText(config.io.inputExt);
    file0Edit_->setText(config.io.filePattern0);
    file180Edit_->setText(config.io.filePattern180);
    savePrefixEdit_->setText(config.io.filePrefix);
    saveDepthCombo_->setCurrentText(toString(config.io.saveDepth));
    saveFormatCombo_->setCurrentText(config.io.saveFormat);
    tiffThreadsSpin_->setValue(config.io.tiffThreads);
    volWSpin_->setValue(config.geometry.volW);
    volHSpin_->setValue(config.geometry.volH);
    totalAnglesSpin_->setValue(config.geometry.totalAngles);
    corAutoCheck_->setChecked(config.geometry.corAuto);
    corShiftSpin_->setValue(config.geometry.corShift);
    angleOffsetSpin_->setValue(config.geometry.angleOffsetDeg);
    phaseEnableCheck_->setChecked(config.phase.enable);
    energySpin_->setValue(config.phase.energyKev);
    distanceSpin_->setValue(config.phase.distanceM);
    pixelSpin_->setValue(config.phase.pixelSizeUm);
    alphaSpin_->setValue(config.phase.alphaRatio);
    stripeEnableCheck_->setChecked(config.stripe.enable);
    stripeStrengthSpin_->setValue(config.stripe.strengthPercent);
    stripeSigmaSpin_->setValue(config.stripe.sigma);
    taperSpin_->setValue(0);
    flatGapSpin_->setValue(config.preprocess.flatGap);
    flatNumSpin_->setValue(config.preprocess.flatNum);
    filterCombo_->setCurrentText(toString(config.preprocess.filterType));
    batchSpin_->setValue(config.compute.batchSize);
    zChunkSpin_->setValue(config.compute.zChunkSize);
    gpuSpin_->setValue(config.compute.gpuIndex);
    zBlockSpin_->setValue(config.compute.zBlockSplit);
    cameraExposureSpin_->setValue(config.cameraUi.exposureValue);
    cameraExposureUnitCombo_->setCurrentText(config.cameraUi.exposureUnit);
    cameraRoiXSpin_->setValue(config.cameraUi.roiX);
    cameraRoiYSpin_->setValue(config.cameraUi.roiY);
    cameraRoiWidthSpin_->setValue(config.cameraUi.roiWidth);
    cameraRoiHeightSpin_->setValue(config.cameraUi.roiHeight);
    normalizeCameraRoi();
    cameraSnapPrefixEdit_->setText(config.cameraUi.snapPrefix);
    cameraSnapPaddingSpin_->setValue(config.cameraUi.snapPadding);
    cameraSnapIndexSpin_->setValue(config.cameraUi.snapIndex);
    cameraSaveDirEdit_->setText(config.cameraUi.saveDir);
    motorHostEdit_->setText(s7::host);
    motorPortSpin_->setValue(s7::port);
    applyMosaicConfig(config.mosaic);
    mosaicFormalProjectionCount_->setValue(config.ctAcquisitionUi.mosaicFormalProjectionCount);
    mosaicFormalScanMode_->setCurrentIndex(config.ctAcquisitionUi.mosaicFormalScanMode);
    mosaicFormalFlatGap_->setValue(config.ctAcquisitionUi.mosaicStepFlatGap);
    mosaicFormalFlyFlatCount_->setValue(config.ctAcquisitionUi.mosaicFlyFlatCount);
    ctBeginningAngleSpin_->setValue(config.ctAcquisitionUi.beginningAngleDeg);
    if (ctModeTabs_)
    {
        const int tabIndex = config.ctAcquisitionUi.modeIndex == 1
            ? kCtTabFly
            : (config.ctAcquisitionUi.modeIndex == 3 ? 4 : (config.ctAcquisitionUi.modeIndex == 2 ? kCtTabTimeSeries : kCtTabStep));
        ctModeTabs_->setCurrentIndex(tabIndex);
    }
    ctSavePathEdit_->setText(config.ctAcquisitionUi.savePath);
    ctProjectionNumSpin_->setValue(config.ctAcquisitionUi.projectionNum);
    ctStepFlatGapSpin_->setValue(config.ctAcquisitionUi.stepFlatGap);
    ctStepFlatMoveSpin_->setValue(config.ctAcquisitionUi.stepFlatMoveUm);
    ctStepFlatNumSpin_->setValue(config.ctAcquisitionUi.stepFlatNum);
    ctFlyFlatMoveSpin_->setValue(config.ctAcquisitionUi.flyFlatMoveUm);
    ctFlyFlatNumSpin_->setValue(config.ctAcquisitionUi.flyFlatNum);
    if (ctTimeSeriesRawFrameStrideSpin_)
    {
        ctTimeSeriesRawFrameStrideSpin_->setValue(config.ctAcquisitionUi.rawFrameStride);
    }
    ctTiffThreadsSpin_->setValue(config.ctAcquisitionUi.tiffThreads);
    if (ctFlyAllowedBlurSpin_)
    {
        ctFlyAllowedBlurSpin_->setValue(config.ctFly.allowedBlurPx);
    }
    // BL16U2 sessions use the same short keys for different hardware.
    // Never restore their targets, jog increments or ramp times.
    updateCtModeUiState();
    updateReconMethodUiState();
    updateCtFlyDerivedParams();
    applyingConfig_ = false;
    if (!restoreTimingProfileForCurrentUi(false))
    {
        timingCalibrationValid_ = false;
        timingCalibrationFromCache_ = false;
    }
}

AppConfig MainWindow::configFromUi() const
{
    AppConfig cfg = sessionConfig_;
    cfg.io.watchDir = watchDirEdit_->text();
    cfg.io.saveDir = saveDirEdit_->text();
    cfg.io.correctionMode = correctionModeFromString(correctionModeCombo_->currentText());
    cfg.io.reconMethod = reconMethodFromString(reconMethodCombo_->currentText());
    cfg.io.tomoPrefix = kCtTomoPrefix;
    cfg.io.flatPrefix = kCtFlatPrefix;
    cfg.io.darkPrefix = kCtDarkPrefix;
    cfg.io.inputPadding = kCtFilePadding;
    cfg.io.inputExt = kCtFileExtension;
    cfg.io.filePattern0 = numberedPath(QString(), kCtTomoPrefix, kCtFilePadding,
        kCtFirstFileIndex, kCtFileExtension);
    cfg.io.filePattern180 = kCtCor180FileName;
    cfg.io.filePrefix = savePrefixEdit_->text();
    cfg.io.saveDepth = saveDepthFromString(saveDepthCombo_->currentText());
    cfg.io.saveFormat = saveFormatCombo_->currentText();
    cfg.io.tiffThreads = tiffThreadsSpin_->value();
    // Geometry is a scan fact and is filled from the selected manifest or
    // from the actual camera frames when CT acquisition starts.
    cfg.geometry.volW = std::max(1, volWSpin_->value());
    cfg.geometry.volH = std::max(1, volHSpin_->value());
    cfg.geometry.totalAngles = std::max(1, totalAnglesSpin_->value());
    cfg.geometry.corAuto = true;
    cfg.geometry.corShift = 0.0f;
    cfg.geometry.angleOffsetDeg = static_cast<float>(angleOffsetSpin_->value());
    cfg.phase.enable = phaseEnableCheck_->isChecked();
    cfg.phase.energyKev = static_cast<float>(energySpin_->value());
    cfg.phase.distanceM = static_cast<float>(distanceSpin_->value());
    cfg.phase.pixelSizeUm = static_cast<float>(pixelSpin_->value());
    cfg.phase.alphaRatio = static_cast<float>(alphaSpin_->value());
    cfg.stripe.enable = stripeEnableCheck_->isChecked();
    cfg.stripe.strengthPercent = stripeStrengthSpin_->value();
    cfg.stripe.sigma = static_cast<float>(stripeSigmaSpin_->value());
    cfg.preprocess.method = PreprocessMethod::Log;
    cfg.preprocess.airValue = 1.0f;
    cfg.preprocess.edgeExtendPx = 256;
    cfg.preprocess.taperWidth = 0;
    cfg.preprocess.flatGap = flatGapSpin_->value();
    cfg.preprocess.flatNum = flatNumSpin_->value();
    cfg.preprocess.filterType = filterTypeFromString(filterCombo_->currentText());
    cfg.compute.batchSize = batchSpin_->value();
    cfg.compute.zChunkSize = zChunkSpin_->value();
    cfg.compute.gpuIndex = gpuSpin_->value();
    cfg.compute.zBlockSplit = zBlockSpin_->value();
    cfg.cameraUi.exposureValue = cameraExposureSpin_->value();
    cfg.cameraUi.exposureUnit = cameraExposureUnitCombo_->currentText();
    cfg.cameraUi.roiX = cameraRoiXSpin_->value();
    cfg.cameraUi.roiY = cameraRoiYSpin_->value();
    cfg.cameraUi.roiWidth = cameraRoiWidthSpin_->value();
    cfg.cameraUi.roiHeight = cameraRoiHeightSpin_->value();
    cfg.cameraUi.snapPrefix = cameraSnapPrefixEdit_->text();
    cfg.cameraUi.snapPadding = cameraSnapPaddingSpin_->value();
    cfg.cameraUi.snapIndex = cameraSnapIndexSpin_->value();
    cfg.cameraUi.saveDir = cameraSaveDirEdit_->text();
    cfg.ctAcquisitionUi.beginningAngleDeg = ctBeginningAngleSpin_->value();
    const int selectedTab = ctModeTabs_ ? ctModeTabs_->currentIndex() : kCtTabStep;
    cfg.ctAcquisitionUi.modeIndex = selectedTab == kCtTabFly
        ? 1
        : (selectedTab == 4 ? 3 : (selectedTab == kCtTabTimeSeries ? 2 : 0));
    cfg.mosaic = mosaicConfigFromUi();
    cfg.ctAcquisitionUi.mosaicFormalProjectionCount = mosaicFormalProjectionCount_->value();
    cfg.ctAcquisitionUi.mosaicFormalScanMode = mosaicFormalScanMode_->currentIndex();
    cfg.ctAcquisitionUi.mosaicStepFlatGap = mosaicFormalFlatGap_->value();
    cfg.ctAcquisitionUi.mosaicFlyFlatCount = mosaicFormalFlyFlatCount_->value();
    cfg.ctAcquisitionUi.savePath = ctSavePathEdit_->text();
    cfg.ctAcquisitionUi.projectionNum = ctProjectionNumSpin_->value();
    cfg.ctAcquisitionUi.stepFlatGap = ctStepFlatGapSpin_->value();
    cfg.ctAcquisitionUi.stepFlatMoveUm = ctStepFlatMoveSpin_->value();
    cfg.ctAcquisitionUi.stepFlatNum = ctStepFlatNumSpin_->value();
    cfg.ctAcquisitionUi.flyFlatMoveUm = ctFlyFlatMoveSpin_->value();
    cfg.ctAcquisitionUi.flyFlatNum = ctFlyFlatNumSpin_->value();
    cfg.ctAcquisitionUi.flyLeadAngleDeg = ctFlyDerivedLeadAngleDeg_;
    cfg.ctAcquisitionUi.rawFrameStride = ctTimeSeriesRawFrameStrideSpin_
        ? ctTimeSeriesRawFrameStrideSpin_->value()
        : cfg.ctAcquisitionUi.rawFrameStride;
    cfg.ctAcquisitionUi.tiffThreads = ctTiffThreadsSpin_->value();
    cfg.kohzuUi.host = motorHostEdit_->text().trimmed();
    cfg.kohzuUi.port = motorPortSpin_->value();
    cfg.ctFly.allowedBlurPx = ctFlyAllowedBlurSpin_ ? ctFlyAllowedBlurSpin_->value() : cfg.ctFly.allowedBlurPx;
    cfg.motorAxes.clear();
    for (auto it = motorAxes_.cbegin(); it != motorAxes_.cend(); ++it)
    {
        MotorAxisConfig motorCfg;
        motorCfg.hasRelativeStep = true;
        motorCfg.relativeStep = it->relativeSpin ? it->relativeSpin->value() : 0.0;
        motorCfg.hasAbsoluteTarget = true;
        motorCfg.absoluteTarget = it->absoluteSpin ? it->absoluteSpin->value() : 0.0;
        motorCfg.hasBaseSpeed = true;
        motorCfg.baseSpeed = it->baseSpeedSpin ? it->baseSpeedSpin->value() : 0.0;
        motorCfg.speed = it->speedSpin ? it->speedSpin->value() : 0.0;
        motorCfg.accel = it->accelSpin ? it->accelSpin->value() : 0.0;
        cfg.motorAxes.insert(it.key(), motorCfg);
    }
    return cfg;
}

bool MainWindow::saveSessionConfig()
{
    if (qEnvironmentVariableIsSet("CT_UI_SMOKE")) return true;
    sessionConfig_ = configFromUi();
    const bool saved = sessionConfig_.saveToJsonFile(sessionConfigPath());
    if (!saved)
    {
        appendLog(QStringLiteral("Failed to save session parameters to last_session.json."));
    }
    return saved;
}

QString MainWindow::sessionConfigPath() const
{
    return QDir(QCoreApplication::applicationDirPath()).filePath(QStringLiteral("last_session.json"));
}

QString MainWindow::timingProfileCachePath() const
{
    return QDir(qEnvironmentVariable("CT_UI_SMOKE", QCoreApplication::applicationDirPath()))
        .filePath(QStringLiteral("timing_profiles.json"));
}

QString MainWindow::ctRecoveryStatePath() const
{
    if (qEnvironmentVariableIsSet("CT_UI_SMOKE")) {
        const auto root=qEnvironmentVariable("CT_UI_SMOKE");
        if (root.isEmpty() || !qEnvironmentVariableIsSet("CT_MOSAIC_TEST_RECOVER")) return {};
        return QDir(root).filePath("simulated_recovery_state.json");
    }
    return QDir(QCoreApplication::applicationDirPath()).filePath(QStringLiteral("ct_recovery_state.json"));
}

void MainWindow::writeCtRecoveryState(const QString& state, const QString& detail)
{
    if (ctRecoveryStatePath().isEmpty()) return;
    QJsonObject stateObject;
    stateObject[QStringLiteral("STATE")] = state;
    stateObject[QStringLiteral("DETAIL")] = detail;
    // Keep a paused experiment address through the separate Kohzu STOPPED
    // and RECOVERED callbacks. A new acquisition supersedes this address.
    if (state=="COMPLETED" || (state=="RUNNING" && !mosaicFormalMode_))
        interruptedMosaicManifest_.clear();
    else if (mosaicFormalMode_ && !mosaicRoot_.isEmpty())
        interruptedMosaicManifest_=QDir(mosaicRoot_).absoluteFilePath("mosaic_manifest.json");
    if (!interruptedMosaicManifest_.isEmpty()) stateObject["MOSAIC_MANIFEST"]=interruptedMosaicManifest_;
    stateObject[QStringLiteral("UPDATED_AT")] = QDateTime::currentDateTime().toString(Qt::ISODateWithMs);
    if (!writeJsonFileAtomic(ctRecoveryStatePath(), stateObject))
    {
        appendLog(QStringLiteral("CT recovery state write failed: %1").arg(ctRecoveryStatePath()));
    }
}

void MainWindow::inspectInterruptedCtSession()
{
    QJsonObject state;
    QString error;
    if (!readJsonFile(ctRecoveryStatePath(), &state, &error))
    {
        if (QFileInfo::exists(ctRecoveryStatePath()))
        {
            appendLog(QStringLiteral("CT recovery state unreadable: %1").arg(error));
        }
        return;
    }
    const QString value = state.value(QStringLiteral("STATE")).toString();
    const auto path=state.value("MOSAIC_MANIFEST").toString();
    if ((value=="RUNNING" || value=="STOPPING" || value=="RECOVERED" || value=="STOPPED") &&
        !path.isEmpty() && QFileInfo(path).isFile() && QFileInfo(path).fileName()=="mosaic_manifest.json") {
        interruptedMosaicManifest_=path;
        ctSavePathEdit_->setText(QFileInfo(path).absolutePath());
        mosaicReconManifestEdit_->setText(path);
        appendLog(QStringLiteral("上次 Mosaic 实验暂停或中断，已定位到 %1。请在 Mosaic 页面检查后继续。").arg(path));
    }
    if (value == QStringLiteral("RUNNING") || value == QStringLiteral("STOPPING"))
    {
        ctRecoveryPending_ = true;
        appendLog(QStringLiteral("Previous CT session was interrupted at %1. Hardware recovery is required before a new CT.")
            .arg(state.value(QStringLiteral("UPDATED_AT")).toString()));
    }
}

TimingProfileKey MainWindow::timingProfileKeyFromUi() const
{
    TimingProfileKey key;
    key.cameraIdentity = QStringLiteral("Hamamatsu C13440-20CU/DCAM");
    const PvcamTimingCalibrationSettings settings = timingCalibrationSettingsFromUi();
    PvcamCaptureSettings exposureSettings;
    exposureSettings.exposureValue = settings.exposureValue;
    exposureSettings.exposureUnit = settings.exposureUnit;
    key.exposureMs = exposureMsFromSettings(exposureSettings);
    const auto plan = orca::plan(key.exposureMs, settings.roiWidth, settings.roiHeight);
    key.readoutMode = plan.readoutName();
    key.triggerMode = plan.triggerName();
    key.roiX = cameraRoiXSpin_ ? cameraRoiXSpin_->value() : 0;
    key.roiY = cameraRoiYSpin_ ? cameraRoiYSpin_->value() : 0;
    key.roiWidth = cameraRoiWidthSpin_ ? cameraRoiWidthSpin_->value() : camera::extent;
    key.roiHeight = cameraRoiHeightSpin_ ? cameraRoiHeightSpin_->value() : camera::extent;
    return key;
}

bool MainWindow::restoreTimingProfileForCurrentUi(bool logHit)
{
    const TimingProfileKey key = timingProfileKeyFromUi();
    const TimingProfile* profile = timingProfileCache_.find(key);
    if (profile == nullptr)
    {
        return false;
    }
#ifdef CT_HAS_DCAM
    // Older profiles lack the row timing required for a rolling-shutter plan.
    if (profile->timingSource != "dcam_camera_timestamp" || profile->bitDepth != 16
        || profile->readoutPort != "USB3" || profile->cameraPartNumber != "C13440-20CU"
        || profile->actualExposureMs <= 0.0 || profile->analysis.droppedFrames
        || (profile->readout.pulseUs && !orca::validPulsePeriod(
            qRound64(profile->analysis.fittedPeriodMs * 1e6), profile->readout.pulseUs))
        || !profile->readout.matches(orca::plan(key.exposureMs, key.roiWidth, key.roiHeight)))
        return false;
#endif
    timingCalibrationSettings_ = timingCalibrationSettingsFromUi();
    timingCalibrationResult_ = {};
    timingCalibrationResult_.readout = profile->readout;
    timingCalibrationResult_.ok = profile->analysis.valid;
    timingCalibrationResult_.message = QStringLiteral("Timing restored from cached profile.");
    timingCalibrationResult_.timingSource = profile->timingSource;
    timingCalibrationResult_.exposureMs = profile->actualExposureMs > 0
        ? profile->actualExposureMs : key.exposureMs;
    timingCalibrationResult_.roiX = key.roiX;
    timingCalibrationResult_.roiY = key.roiY;
    timingCalibrationResult_.roiWidth = key.roiWidth;
    timingCalibrationResult_.roiHeight = key.roiHeight;
    timingCalibrationResult_.bitDepth = profile->bitDepth;
    timingCalibrationResult_.metadataVersion = profile->metadataVersion;
    timingCalibrationResult_.cameraName = profile->cameraName;
    timingCalibrationResult_.cameraPartNumber = profile->cameraPartNumber;
    timingCalibrationResult_.cameraSerial = profile->cameraSerial;
    timingCalibrationResult_.readoutMode = profile->key.readoutMode;
    timingCalibrationResult_.readoutPort = profile->readoutPort;
    timingCalibrationResult_.readoutSpeed = profile->readoutSpeed;
    timingCalibrationResult_.gain = profile->gain;
    timingCalibrationResult_.triggerMode = profile->key.triggerMode;
    timingCalibrationResult_.binningX = profile->key.binningX;
    timingCalibrationResult_.binningY = profile->key.binningY;
    timingCalibrationResult_.analysis = profile->analysis;
    timingCalibrationFromCache_ = true;
    if (logHit)
    {
        appendLog(QStringLiteral("Timing cache hit: %1 fps, period=%2 ms, ROI=%3x%4, exposure=%5 ms.")
            .arg(profile->analysis.rawFrameRateFps, 0, 'f', 3)
            .arg(profile->analysis.fittedPeriodMs, 0, 'f', 6)
            .arg(key.roiWidth)
            .arg(key.roiHeight)
            .arg(key.exposureMs, 0, 'f', 3));
    }
    handleTimingCalibrationResult(timingCalibrationResult_);
    if (timingProfileCache_.markUsed(key, QDateTime::currentDateTime().toString(Qt::ISODateWithMs)))
    {
        QString error;
        if (!timingProfileCache_.saveAtomic(timingProfileCachePath(), &error))
        {
            appendLog(QStringLiteral("Failed to update timing_profiles.json last-used time: %1").arg(error));
        }
    }
    return timingCalibrationValid_;
}

void MainWindow::storeTimingProfile(const PvcamTimingCalibrationResult& result)
{
    if (!result.ok || !result.analysis.valid)
    {
        return;
    }
    TimingProfile profile;
    profile.key = timingProfileKeyFromUi();
    profile.cameraName = result.cameraName;
    profile.cameraPartNumber = result.cameraPartNumber;
    profile.cameraSerial = result.cameraSerial;
    profile.bitDepth = result.bitDepth;
    profile.metadataVersion = result.metadataVersion;
    profile.timingSource = result.timingSource;
    profile.actualExposureMs = result.exposureMs;
    profile.readout = result.readout;
    profile.readoutPort = result.readoutPort;
    profile.readoutSpeed = result.readoutSpeed;
    profile.gain = result.gain;
    profile.analysis = result.analysis;
    profile.calibratedAt = QDateTime::currentDateTime().toString(Qt::ISODateWithMs);
    profile.lastUsedAt = profile.calibratedAt;
    timingProfileCache_.upsert(std::move(profile));
    QString error;
    if (!timingProfileCache_.saveAtomic(timingProfileCachePath(), &error))
    {
        appendLog(QStringLiteral("Failed to save timing_profiles.json: %1").arg(error));
    }
}

void MainWindow::setBusy(bool busy)
{
    writeStartupTrace(QStringLiteral("setBusy enter: %1").arg(busy));
    if (startButton_)
    {
        startButton_->setEnabled(!busy);
    }
    if (stopButton_)
    {
        stopButton_->setEnabled(busy);
        stopButton_->setText(QStringLiteral("Stop"));
    }
    if (saveButton_)
    {
        saveButton_->setEnabled(!busy && controller_.hasVolume());
    }
    writeStartupTrace(QStringLiteral("setBusy exit: %1").arg(busy));
}

PvcamTimingCalibrationSettings MainWindow::timingCalibrationSettingsFromUi() const
{
    PvcamTimingCalibrationSettings settings;
    settings.exposureValue = cameraExposureSpin_ ? cameraExposureSpin_->value() : 10.0;
    settings.exposureUnit = cameraExposureUnitCombo_
        ? cameraExposureUnitFromText(cameraExposureUnitCombo_->currentText())
        : PvcamExposureUnit::Milliseconds;
    settings.roiX = cameraRoiXSpin_ ? cameraRoiXSpin_->value() : 0;
    settings.roiY = cameraRoiYSpin_ ? cameraRoiYSpin_->value() : 0;
    settings.roiWidth = cameraRoiWidthSpin_ ? cameraRoiWidthSpin_->value() : camera::extent;
    settings.roiHeight = cameraRoiHeightSpin_ ? cameraRoiHeightSpin_->value() : camera::extent;
    settings.warmupFrames = 3;
    settings.sampleFrames = 10;
    settings.ringFrameCount = 64;
    return settings;
}

bool MainWindow::timingCalibrationMatchesCurrentUi() const
{
    if (!timingCalibrationValid_)
    {
        return false;
    }
    const PvcamTimingCalibrationSettings current = timingCalibrationSettingsFromUi();
    PvcamCaptureSettings currentExposure;
    currentExposure.exposureValue = current.exposureValue;
    currentExposure.exposureUnit = current.exposureUnit;
    PvcamCaptureSettings calibratedExposure;
    calibratedExposure.exposureValue = timingCalibrationSettings_.exposureValue;
    calibratedExposure.exposureUnit = timingCalibrationSettings_.exposureUnit;
    return std::abs(exposureMsFromSettings(currentExposure) - exposureMsFromSettings(calibratedExposure)) < 1e-9
        && current.roiX == timingCalibrationSettings_.roiX
        && current.roiY == timingCalibrationSettings_.roiY
        && current.roiWidth == timingCalibrationSettings_.roiWidth
        && current.roiHeight == timingCalibrationSettings_.roiHeight;
}

void MainWindow::invalidateTimingCalibration(const QString& reason)
{
    const bool wasValid = timingCalibrationValid_;
    timingCalibrationValid_ = false;
    timingCalibrationFromCache_ = false;
    timingInvalidReason_ = reason;
    if (ctTimingStatusValueLabel_)
    {
        ctTimingStatusValueLabel_->setText(timingCalibrationResult_.analysis.valid
            ? QStringLiteral("Stale")
            : QStringLiteral("Not measured"));
        ctTimingStatusValueLabel_->setStyleSheet(QStringLiteral("color:#9a6700;"));
    }
    if (ctTimingExposureValueLabel_)
    {
        PvcamCaptureSettings current;
        current.exposureValue = cameraExposureSpin_ ? cameraExposureSpin_->value() : 0.0;
        current.exposureUnit = cameraExposureUnitCombo_
            ? cameraExposureUnitFromText(cameraExposureUnitCombo_->currentText())
            : PvcamExposureUnit::Milliseconds;
        ctTimingExposureValueLabel_->setText(QStringLiteral("%1 ms").arg(exposureMsFromSettings(current), 0, 'f', 4));
    }
    if (ctTimingRoiValueLabel_)
    {
        ctTimingRoiValueLabel_->setText(QStringLiteral("%1 x %2 @ (%3, %4)")
            .arg(cameraRoiWidthSpin_ ? cameraRoiWidthSpin_->value() : 0)
            .arg(cameraRoiHeightSpin_ ? cameraRoiHeightSpin_->value() : 0)
            .arg(cameraRoiXSpin_ ? cameraRoiXSpin_->value() : 0)
            .arg(cameraRoiYSpin_ ? cameraRoiYSpin_->value() : 0));
    }
    if (ctTimingReadoutValueLabel_ && ctTimingSourceValueLabel_)
    {
        ctTimingReadoutValueLabel_->setText(QStringLiteral("-"));
        ctTimingReadoutValueLabel_->setToolTip(QString());
        ctTimingSourceValueLabel_->setText(QStringLiteral("-"));
    }
    if (!applyingConfig_ && !timingCalibrationRunning_ && !ctRunning_
        && restoreTimingProfileForCurrentUi(true))
    {
        return;
    }
    if (wasValid)
    {
        appendLog(QStringLiteral("Camera timing invalidated: %1 Fly and 2D are disabled.").arg(reason));
    }
    if (ctModeTabs_ && !ctRunning_)
    {
        const int currentTab = ctModeTabs_->currentIndex();
        if (currentTab == kCtTabFly || currentTab == kCtTabTimeSeries)
        {
            ctModeTabs_->setCurrentIndex(kCtTabTiming);
        }
    }
    updateCtModeUiState();
    updateCtFlyDerivedParams();
    updateCtTimeSeriesDerivedParams();
}

void MainWindow::startTimingCalibration()
{
    if (gratingActive_) return;
    if (mosaicRunning_) return;
    if (timingCalibrationRunning_ || ctRunning_ || !cameraWorker_)
    {
        return;
    }
    if (cameraSnapSaveInProgress_)
    {
        appendLog(QStringLiteral("Timing calibration cannot start while Snap is running."));
        return;
    }
    if (cameraLiveRunning_)
    {
        timingCalibrationPendingAfterLiveStop_ = true;
        timingRestoreLiveAfterFinish_ = true;
        if (ctTimingStatusValueLabel_)
        {
            ctTimingStatusValueLabel_->setText(QStringLiteral("Stopping Live"));
        }
        stopCameraLivePreview(false);
        return;
    }

    normalizeCameraRoi();
    timingCalibrationSettings_ = timingCalibrationSettingsFromUi();
    timingCalibrationRunning_ = true;
    timingCalibrationValid_ = false;
    timingCalibrationFromCache_ = false;
    timingInvalidReason_.clear();
    if (ctTimingStatusValueLabel_)
    {
        ctTimingStatusValueLabel_->setText(QStringLiteral("Measuring"));
        ctTimingStatusValueLabel_->setStyleSheet(QStringLiteral("color:#005fb8;"));
    }
    if (ctTimingSourceValueLabel_) { ctTimingSourceValueLabel_->setText(QStringLiteral("Probing camera")); }
    if (ctTimingCalibrateButton_) { ctTimingCalibrateButton_->setEnabled(false); }
    cameraSnapButton_->setEnabled(false);
    cameraLiveButton_->setEnabled(false);
    cameraApplyRoiButton_->setEnabled(false);
    cameraResetRoiButton_->setEnabled(false);
    cameraExposureSpin_->setEnabled(false);
    cameraExposureUnitCombo_->setEnabled(false);
    cameraRoiXSpin_->setEnabled(false);
    cameraRoiYSpin_->setEnabled(false);
    cameraRoiWidthSpin_->setEnabled(false);
    cameraRoiHeightSpin_->setEnabled(false);
    updateCtModeUiState();
    appendLog(QStringLiteral("Starting ORCA timing calibration."));
    QMetaObject::invokeMethod(cameraWorker_, "calibrateContinuousTiming", Qt::QueuedConnection,
        Q_ARG(ct::PvcamTimingCalibrationSettings, timingCalibrationSettings_));
}

void MainWindow::handleTimingCalibrationResult(const PvcamTimingCalibrationResult& result)
{
    if (shuttingDown_)
    {
        return;
    }
    timingCalibrationRunning_ = false;
    timingCalibrationResult_ = result;
    timingCalibrationValid_ = result.ok;
    if (timingCalibrationValid_ && !timingCalibrationMatchesCurrentUi())
    {
        timingCalibrationValid_ = false;
        timingInvalidReason_ = QStringLiteral("Camera controls changed during calibration.");
    }

    if (ctTimingStatusValueLabel_)
    {
        ctTimingStatusValueLabel_->setText(timingCalibrationValid_
            ? (timingCalibrationFromCache_ ? QStringLiteral("Cached")
                : (result.analysis.stable ? QStringLiteral("Ready") : QStringLiteral("Ready (warning)")))
            : QStringLiteral("Failed"));
        ctTimingStatusValueLabel_->setStyleSheet(!timingCalibrationValid_
            ? QStringLiteral("color:#b00020;")
            : (timingCalibrationFromCache_ || result.analysis.stable
                ? QStringLiteral("color:#1b7f3a;") : QStringLiteral("color:#9a6700;")));
    }
    if (ctTimingSourceValueLabel_)
    {
        ctTimingSourceValueLabel_->setText(result.timingSource == QStringLiteral("embedded_hardware_metadata")
            ? QStringLiteral("Embedded hardware metadata v%1").arg(result.metadataVersion)
            : (result.timingSource == QStringLiteral("dcam_camera_timestamp")
                ? QStringLiteral("DCAM camera timestamp") : QStringLiteral("-")));
    }
    if (ctTimingExposureValueLabel_)
    {
        ctTimingExposureValueLabel_->setText(QStringLiteral("%1 ms").arg(result.exposureMs, 0, 'f', 4));
    }
    if (ctTimingRoiValueLabel_)
    {
        ctTimingRoiValueLabel_->setText(QStringLiteral("%1 x %2 @ (%3, %4)")
            .arg(result.roiWidth).arg(result.roiHeight).arg(result.roiX).arg(result.roiY));
    }
    if (ctTimingReadoutValueLabel_)
    {
        const auto& timing = result.readout;
        const double span = timing.estimatedRowSpanMs(result.roiY, result.roiHeight);
        ctTimingReadoutValueLabel_->setText(timing.lineUs > 0.0
            ? QStringLiteral("%1 | rows ~%2 ms").arg(result.readoutMode).arg(span, 0, 'f', 3)
            : result.readoutMode);
        ctTimingReadoutValueLabel_->setToolTip(timing.lineUs > 0.0
            ? QStringLiteral("Line interval %1 us. Estimated first-to-last row delay %2 ms. %3")
                .arg(timing.lineUs, 0, 'f', 4).arg(span, 0, 'f', 4)
                .arg(timing.pulseUs ? QStringLiteral("Master pulse %1 us.").arg(timing.pulseUs)
                                    : QStringLiteral("Internal timing."))
            : QString());
    }
    if (ctTimingSamplesValueLabel_)
    {
        ctTimingSamplesValueLabel_->setText(QStringLiteral("%1 warm-up + %2 measured")
            .arg(timingCalibrationSettings_.warmupFrames)
            .arg(result.analysis.sampleCount));
    }
    if (ctTimingPeriodValueLabel_)
    {
        ctTimingPeriodValueLabel_->setText(result.analysis.valid
            ? QStringLiteral("%1 ms").arg(result.analysis.fittedPeriodMs, 0, 'f', 6)
            : QStringLiteral("-"));
    }
    if (ctTimingRateValueLabel_)
    {
        ctTimingRateValueLabel_->setText(result.analysis.valid
            ? QStringLiteral("%1 fps").arg(result.analysis.rawFrameRateFps, 0, 'f', 3)
            : QStringLiteral("-"));
    }
    if (ctTimingMaxDeviationValueLabel_)
    {
        ctTimingMaxDeviationValueLabel_->setText(result.analysis.valid
            ? QStringLiteral("%1 ms").arg(result.analysis.maxPeriodDeviationMs, 0, 'f', 6)
            : QStringLiteral("-"));
    }
    if (ctTimingDriftValueLabel_)
    {
        ctTimingDriftValueLabel_->setText(result.analysis.valid
            ? QStringLiteral("%1 ms (%2%)")
                .arg(result.analysis.meanDriftMs, 0, 'f', 6)
                .arg(result.analysis.meanDriftPercent, 0, 'f', 4)
            : QStringLiteral("-"));
    }
    if (ctTimingFitResidualValueLabel_)
    {
        ctTimingFitResidualValueLabel_->setText(result.analysis.valid
            ? QStringLiteral("%1 ms").arg(result.analysis.maxFitResidualMs, 0, 'f', 6)
            : QStringLiteral("-"));
    }
    if (ctTimingExposureRangeValueLabel_)
    {
        ctTimingExposureRangeValueLabel_->setText(result.analysis.exposureTimingAvailable
            ? QStringLiteral("%1 - %2 ms")
                .arg(result.analysis.minExposureMs, 0, 'f', 6)
                .arg(result.analysis.maxExposureMs, 0, 'f', 6)
            : QStringLiteral("Unavailable"));
    }
    if (ctTimingRangeValueLabel_)
    {
        ctTimingRangeValueLabel_->setText(result.analysis.valid
            ? QStringLiteral("%1 - %2 ms")
                .arg(result.analysis.minPeriodMs, 0, 'f', 6)
                .arg(result.analysis.maxPeriodMs, 0, 'f', 6)
            : QStringLiteral("-"));
    }
    if (ctTimingFramesValueLabel_)
    {
        ctTimingFramesValueLabel_->setText(result.analysis.valid
            ? QStringLiteral("%1 - %2")
                .arg(result.analysis.firstFrameNumber)
                .arg(result.analysis.lastFrameNumber)
            : QStringLiteral("-"));
    }
    if (ctTimingDroppedValueLabel_)
    {
        ctTimingDroppedValueLabel_->setText(result.analysis.valid
            ? QString::number(result.analysis.droppedFrames)
            : QStringLiteral("-"));
    }

    cameraSnapButton_->setEnabled(!ctRunning_);
    cameraLiveButton_->setEnabled(!ctRunning_);
    cameraApplyRoiButton_->setEnabled(!ctRunning_);
    cameraResetRoiButton_->setEnabled(!ctRunning_);
    cameraExposureSpin_->setEnabled(!ctRunning_);
    cameraExposureUnitCombo_->setEnabled(!ctRunning_);
    cameraRoiXSpin_->setEnabled(!ctRunning_);
    cameraRoiYSpin_->setEnabled(!ctRunning_);
    cameraRoiWidthSpin_->setEnabled(!ctRunning_);
    cameraRoiHeightSpin_->setEnabled(!ctRunning_);
    if (ctTimingCalibrateButton_)
    {
        ctTimingCalibrateButton_->setEnabled(!ctRunning_);
        ctTimingCalibrateButton_->setText(timingCalibrationFromCache_
            ? QStringLiteral("Re-test Timing") : QStringLiteral("Calibrate Timing"));
    }
    updateCtModeUiState();
    updateCtFlyDerivedParams();
    updateCtTimeSeriesDerivedParams();

    if (timingCalibrationValid_ && !timingCalibrationFromCache_)
    {
        storeTimingProfile(result);
    }

    const bool startSmokeAcquisition = ctSmokeWaitingForTiming_;
    const bool restoreLive = timingRestoreLiveAfterFinish_ && !startSmokeAcquisition;
    timingRestoreLiveAfterFinish_ = false;
    if (restoreLive && !ctRunning_ && !cameraLiveRunning_)
    {
        QTimer::singleShot(0, this, &MainWindow::toggleCameraLivePreview);
    }
    if (startSmokeAcquisition)
    {
        ctSmokeWaitingForTiming_ = false;
        if (!timingCalibrationValid_)
        {
            appendLog(QStringLiteral("CT smoke autostart stopped: Timing calibration failed: %1")
                .arg(result.message.isEmpty() ? timingInvalidReason_ : result.message));
            return;
        }
        if (ctSmokeTargetTab_ == kCtTabTiming)
        {
            appendLog(QStringLiteral("CT smoke Timing-only calibration completed."));
            return;
        }
        if (ctModeTabs_)
        {
            ctModeTabs_->setCurrentIndex(ctSmokeTargetTab_);
        }
        ctSmokeAcquisitionStarted_ = true;
        QTimer::singleShot(0, this, &MainWindow::startCtAcquisition);
    }
}

void MainWindow::updateCtModeUiState()
{
    const int modeIndex = ctModeTabs_ ? ctModeTabs_->currentIndex() : kCtTabStep;
    const bool controlsEnabled = !gratingActive_ && !ctRunning_ && !mosaicRunning_ && !timingCalibrationRunning_;
    const bool timingReady = timingCalibrationValid_ && timingCalibrationMatchesCurrentUi();
    const bool stepMode = modeIndex == kCtTabStep || modeIndex == 4;
    const bool timingMode = modeIndex == kCtTabTiming;
    const bool flyMode = modeIndex == kCtTabFly;
    const bool timeSeriesMode = modeIndex == kCtTabTimeSeries;

    // Timing is a temporary calibration page for 2D as well; retain its
    // requested frame count there. CT modes retain their existing limit.
    if (ctProjectionNumSpin_)
        ctProjectionNumSpin_->setMaximum(timeSeriesMode || timingMode
            ? std::numeric_limits<int>::max() : 20000);

    // Show the capacity that will actually be used before acquisition starts.
    // The live pool callback replaces this estimate during acquisition.
    if (ctBufferLabel_ && !ctRunning_)
    {
        const int previewCapacity = timeSeriesMode
            ? timeSeriesPoolCapacity(ctProjectionNumSpin_->value())
            : kCtFramePoolCapacity;
        const qint64 frameBytes = static_cast<qint64>(std::max(1, cameraRoiWidthSpin_ ? cameraRoiWidthSpin_->value() : 1))
            * static_cast<qint64>(std::max(1, cameraRoiHeightSpin_ ? cameraRoiHeightSpin_->value() : 1)) * 2;
        const double capacityGiB = static_cast<double>(previewCapacity) * static_cast<double>(frameBytes)
            / (1024.0 * 1024.0 * 1024.0);
        ctBufferLabel_->setText(QStringLiteral("0 / %1 frames, 0.0 / %2 GiB")
            .arg(previewCapacity)
            .arg(capacityGiB, 0, 'f', 1));
    }

    if (ctModeTabs_)
    {
        ctModeTabs_->setTabEnabled(kCtTabStep, true);
        ctModeTabs_->setTabEnabled(kCtTabTiming, !ctRunning_);
        ctModeTabs_->setTabEnabled(kCtTabFly, timingReady);
        ctModeTabs_->setTabEnabled(kCtTabTimeSeries, timingReady);
    }
    if (ctStartButton_)
    {
        ctStartButton_->setEnabled(controlsEnabled && !ctHardwareStopPending_ && !ctRecoveryPending_
            && !timingMode
            && (stepMode || ((flyMode || timeSeriesMode) && timingReady)));
    }
    if (ctTimingCalibrateButton_)
    {
        ctTimingCalibrateButton_->setEnabled(controlsEnabled && !ctRunning_);
    }
    if (ctBeginningAngleSpin_)
    {
        ctBeginningAngleSpin_->setEnabled(controlsEnabled && (stepMode || flyMode));
    }
    if (ctStepFlatGapSpin_)
    {
        ctStepFlatGapSpin_->setEnabled(controlsEnabled && stepMode);
    }
    if (ctStepFlatMoveSpin_)
    {
        ctStepFlatMoveSpin_->setEnabled(controlsEnabled && stepMode);
    }
    if (ctStepFlatNumSpin_)
    {
        ctStepFlatNumSpin_->setEnabled(controlsEnabled && stepMode);
    }
    if (ctFlyFlatMoveSpin_)
    {
        ctFlyFlatMoveSpin_->setEnabled(controlsEnabled && flyMode);
    }
    if (ctFlyFlatNumSpin_)
    {
        ctFlyFlatNumSpin_->setEnabled(controlsEnabled && flyMode);
    }
    if (ctTimeSeriesRawFrameStrideSpin_)
    {
        ctTimeSeriesRawFrameStrideSpin_->setEnabled(controlsEnabled && timeSeriesMode);
    }
}

void MainWindow::updateCtFlyDerivedParams()
{
    if (!ctFlySpeedLabel_)
    {
        return;
    }

    PvcamCaptureSettings cameraSettings;
    cameraSettings.exposureValue = cameraExposureSpin_ ? cameraExposureSpin_->value() : 1.0;
    cameraSettings.exposureUnit = cameraExposureUnitCombo_
        ? cameraExposureUnitFromText(cameraExposureUnitCombo_->currentText())
        : PvcamExposureUnit::Milliseconds;
    const double exposureMs = exposureMsFromSettings(cameraSettings);
    const double radiusPx = static_cast<double>(cameraRoiWidthSpin_ ? cameraRoiWidthSpin_->value() : 0) * 0.5;
    const double allowedBlurPx = ctFlyAllowedBlurSpin_ ? ctFlyAllowedBlurSpin_->value() : 1.0;
    const double totalAngleDeg = ctFlyTotalAngleSpin_ ? ctFlyTotalAngleSpin_->value() : 180.0;
    const int projectionCount = ctProjectionNumSpin_ ? ctProjectionNumSpin_->value() : 1;

    QStringList problems;
    FlyTimingPlan plan;
    double leadAngleDeg = kCtFlyLeadMarginDeg;
    double firstKeepDelayS = 0.0;
    double estimatedBlurPx = 0.0;
    double rowSpanMs = 0.0;
    double actualExposureMs = exposureMs;
    const bool timingReady = timingCalibrationValid_ && timingCalibrationMatchesCurrentUi();
    if (!timingReady)
    {
        problems.append(QStringLiteral("Run Timing calibration for the current Exposure and ROI."));
    }
    else
    {
        const auto& calibration = timingCalibrationResult_;
        if (calibration.exposureMs > 0) actualExposureMs = calibration.exposureMs;
        if (calibration.readout.lineUs > 0)
            rowSpanMs = calibration.readout.estimatedRowSpanMs(calibration.roiY, calibration.roiHeight);
        plan = makeFlyTimingPlan(totalAngleDeg, projectionCount, allowedBlurPx, radiusPx,
            actualExposureMs, calibration.analysis.fittedPeriodMs, rowSpanMs);
        if (!plan.valid)
        {
            problems.append(plan.error);
        }
    }

    if (plan.valid)
    {
        const auto rIt = motorAxes_.constFind(QStringLiteral("R"));
        double rStartSpeed = std::min(1.0, plan.flySpeedDegPerSec);
        double rAccelTimeS = 1.5;
        if (rIt != motorAxes_.constEnd())
        {
            if (rIt->baseSpeedSpin)
            {
                rStartSpeed = std::min(rIt->baseSpeedSpin->value(), plan.flySpeedDegPerSec * 0.5);
            }
            if (rIt->accelSpin)
            {
                rAccelTimeS = std::max(0.01, rIt->accelSpin->value());
            }
        }
        const double accelDistanceDeg = 0.5 * (std::max(0.0, rStartSpeed) + plan.flySpeedDegPerSec) * rAccelTimeS;
        leadAngleDeg = std::min(90.0, std::max(kCtFlyLeadMarginDeg, accelDistanceDeg + kCtFlyLeadMarginDeg));
        firstKeepDelayS = rAccelTimeS
            + std::max(0.0, leadAngleDeg - accelDistanceDeg) / std::max(1e-9, plan.flySpeedDegPerSec);
        const double radToDeg = 180.0 / std::acos(-1.0);
        estimatedBlurPx = std::tan((plan.flySpeedDegPerSec * (actualExposureMs + rowSpanMs) / 1000.0) / radToDeg) * radiusPx;
        if (rIt != motorAxes_.constEnd() && rIt->speedSpin && plan.flySpeedDegPerSec > rIt->speedSpin->value())
        {
            problems.append(QStringLiteral("Derived speed exceeds current R Top Speed/s (%1 deg/s).")
                .arg(rIt->speedSpin->value(), 0, 'f', 4));
        }
        if (leadAngleDeg >= 90.0)
        {
            problems.append(QStringLiteral("Derived lead reached the 90 deg safety clamp."));
        }
    }

    ctFlyRawFrameStride_ = plan.valid ? plan.rawFrameStride : 1;
    ctFlyDerivedSpeedDegPerSec_ = plan.valid ? plan.flySpeedDegPerSec : 0.0;
    ctFlyDerivedLeadAngleDeg_ = leadAngleDeg;
    ctFlyDerivedScanTimeS_ = plan.valid ? plan.scanTimeS : 0.0;
    ctFlyDerivedFrameIntervalMs_ = plan.valid ? plan.projectionIntervalMs : 0.0;
    ctFlyFirstKeepDelayMs_ = firstKeepDelayS * 1000.0;
    ctFlyRadiusLabel_->setText(radiusPx > 0.0 ? QStringLiteral("%1 px").arg(radiusPx, 0, 'f', 1) : QStringLiteral("-"));
    ctFlySpeedLabel_->setText(plan.valid ? QString::number(plan.flySpeedDegPerSec, 'f', 6) : QStringLiteral("-"));
    ctFlyLeadAngleLabel_->setText(plan.valid
        ? QStringLiteral("%1 (margin %2)").arg(leadAngleDeg, 0, 'f', 4).arg(kCtFlyLeadMarginDeg, 0, 'f', 1)
        : QStringLiteral("-"));
    ctFlyScanTimeLabel_->setText(plan.valid ? formatDurationSeconds(plan.scanTimeS) : QStringLiteral("-"));
    ctFlyFrameIntervalLabel_->setText(plan.valid
        ? QStringLiteral("%1 ms").arg(plan.projectionIntervalMs, 0, 'f', 6)
        : QStringLiteral("-"));
    if (ctFlyRawStrideLabel_)
    {
        ctFlyRawStrideLabel_->setText(plan.valid
            ? QStringLiteral("Every %1 raw frame(s)").arg(plan.rawFrameStride)
            : QStringLiteral("-"));
    }
    if (ctFlyValidationLabel_)
    {
        if (problems.isEmpty() && plan.valid)
        {
            ctFlyValidationLabel_->setText(QStringLiteral("Plan: raw %1 ms, stride %2, edge motion %3 px, first keep delay %4 s. "
                "Exposure %5 ms + rows ~%6 ms. Estimated row skew %7 deg.")
                .arg(timingCalibrationResult_.analysis.fittedPeriodMs, 0, 'f', 6)
                .arg(plan.rawFrameStride)
                .arg(estimatedBlurPx, 0, 'f', 3)
                .arg(firstKeepDelayS, 0, 'f', 3)
                .arg(actualExposureMs, 0, 'f', 4)
                .arg(rowSpanMs, 0, 'f', 3)
                .arg(plan.flySpeedDegPerSec * rowSpanMs / 1000.0, 0, 'f', 5));
            ctFlyValidationLabel_->setStyleSheet(QStringLiteral("color:#1b7f3a;"));
        }
        else
        {
            ctFlyValidationLabel_->setText(problems.join(QStringLiteral(" ")));
            ctFlyValidationLabel_->setStyleSheet(QStringLiteral("color:#b00020;"));
        }
    }
}

void MainWindow::updateCtTimeSeriesDerivedParams()
{
    if (!ctTimeSeriesRawFrameStrideSpin_)
    {
        return;
    }
    const bool timingReady = timingCalibrationValid_ && timingCalibrationMatchesCurrentUi();
    TimeSeriesTimingPlan plan;
    if (timingReady)
    {
        plan = makeTimeSeriesTimingPlan(ctTimeSeriesRawFrameStrideSpin_->value(),
            timingCalibrationResult_.analysis.fittedPeriodMs);
    }
    ctTimeSeriesRawFrameStride_ = plan.valid ? plan.rawFrameStride : 1;
    ctTimeSeriesActualIntervalMs_ = plan.valid ? plan.actualIntervalMs : 0.0;
    const int frameCount = ctProjectionNumSpin_ ? ctProjectionNumSpin_->value() : 0;
    PvcamCaptureSettings cameraSettings;
    cameraSettings.exposureValue = cameraExposureSpin_ ? cameraExposureSpin_->value() : 1.0;
    cameraSettings.exposureUnit = cameraExposureUnitCombo_
        ? cameraExposureUnitFromText(cameraExposureUnitCombo_->currentText())
        : PvcamExposureUnit::Milliseconds;
    const double exposureMs = exposureMsFromSettings(cameraSettings);
    const double durationMs = plan.valid && frameCount > 0
        ? static_cast<double>(std::max(0, frameCount - 1)) * plan.actualIntervalMs + exposureMs
        : 0.0;
    const qint64 frameBytes = static_cast<qint64>(cameraRoiWidthSpin_ ? cameraRoiWidthSpin_->value() : 0)
        * static_cast<qint64>(cameraRoiHeightSpin_ ? cameraRoiHeightSpin_->value() : 0) * 2;
    const double dataGiB = static_cast<double>(std::max(0, frameCount)) * static_cast<double>(frameBytes)
        / (1024.0 * 1024.0 * 1024.0);

    if (ctTimeSeriesActualIntervalLabel_)
    {
        ctTimeSeriesActualIntervalLabel_->setText(plan.valid
            ? QStringLiteral("%1 ms").arg(plan.actualIntervalMs, 0, 'f', 6)
            : QStringLiteral("-"));
    }
    if (ctTimeSeriesActualRateLabel_)
    {
        ctTimeSeriesActualRateLabel_->setText(plan.valid
            ? QStringLiteral("%1 fps").arg(plan.actualFrameRateFps, 0, 'f', 3)
            : QStringLiteral("-"));
    }
    if (ctTimeSeriesDurationLabel_)
    {
        ctTimeSeriesDurationLabel_->setText(plan.valid ? formatDurationSeconds(durationMs / 1000.0) : QStringLiteral("-"));
    }
    if (ctTimeSeriesDataSizeLabel_)
    {
        ctTimeSeriesDataSizeLabel_->setText(plan.valid ? QStringLiteral("%1 GiB").arg(dataGiB, 0, 'f', 2) : QStringLiteral("-"));
    }
    if (ctTimeSeriesValidationLabel_)
    {
        ctTimeSeriesValidationLabel_->setText(plan.valid
            ? QStringLiteral("OK: save FrameNr F0 + k x %1; skip %2 raw frame(s) between saved frames; actual interval %3 ms.")
                .arg(plan.rawFrameStride)
                .arg(std::max(0, plan.rawFrameStride - 1))
                .arg(plan.actualIntervalMs, 0, 'f', 6)
            : QStringLiteral("Run Timing calibration for the current Exposure and ROI."));
        ctTimeSeriesValidationLabel_->setStyleSheet(plan.valid
            ? QStringLiteral("color:#1b7f3a;")
            : QStringLiteral("color:#b00020;"));
    }
}

void MainWindow::updateContinuousTimingUi()
{
    if (!ctFrameTimingLabel_)
    {
        return;
    }
    const int selectedMode = ctModeTabs_ ? ctModeTabs_->currentIndex() : kCtTabStep;
    const bool continuousMode = ctRunning_
        ? (ctSettings_.mode == CtAcquisitionMode::FlyScan
            || ctSettings_.mode == CtAcquisitionMode::TimeSeries2D)
        : (selectedMode == kCtTabFly || selectedMode == kCtTabTimeSeries);
    if (!continuousMode)
    {
        ctFrameTimingLabel_->setText(QStringLiteral("-"));
        ctFrameTimingLabel_->setStyleSheet(QString());
        return;
    }

    const ContinuousTimingStats& stats = ctContinuousTimingStats_;
    if (!stats.valid && !stats.frameLossDetected && !stats.invalidTimestampDetected)
    {
        ctFrameTimingLabel_->setText(QStringLiteral("Waiting for hardware timestamps..."));
        ctFrameTimingLabel_->setStyleSheet(QStringLiteral("color:#555555;"));
        return;
    }

    const double calibratedFps = stats.baselinePeriodMs > 0.0
        ? 1000.0 / stats.baselinePeriodMs
        : 0.0;
    const double maxAngleErrorDeg = ctSettings_.mode == CtAcquisitionMode::FlyScan
        ? ctSettings_.flySpeedDegPerSec * stats.maxAbsPhaseErrorMs / 1000.0
        : 0.0;
    QString secondLine = QStringLiteral("Max interval %1 ms | Phase %2 / max %3 ms | Duplicates %4 | Drops %5")
        .arg(stats.maxIntervalDeviationMs, 0, 'f', 4)
        .arg(stats.currentPhaseErrorMs, 0, 'f', 4)
        .arg(stats.maxAbsPhaseErrorMs, 0, 'f', 4)
        .arg(stats.duplicateNotifications)
        .arg(stats.deviceDroppedFrames);
    if (ctSettings_.mode == CtAcquisitionMode::FlyScan)
    {
        secondLine += QStringLiteral(" | Max angle %1 deg").arg(maxAngleErrorDeg, 0, 'f', 6);
    }
    ctFrameTimingLabel_->setText(QStringLiteral("Cal %1 fps | Run %2 fps | Drift %3%\n%4")
        .arg(calibratedFps, 0, 'f', 3)
        .arg(stats.rollingFrameRateFps, 0, 'f', 3)
        .arg(stats.rollingDriftPercent, 0, 'f', 3)
        .arg(secondLine));

    if (stats.frameLossDetected || stats.invalidTimestampDetected || stats.keptStrideViolationDetected)
    {
        ctFrameTimingLabel_->setStyleSheet(QStringLiteral("color:#b00020; font-weight:600;"));
    }
    else if (std::abs(stats.rollingDriftPercent) > 1.0)
    {
        ctFrameTimingLabel_->setStyleSheet(QStringLiteral("color:#b00020;"));
    }
    else if (std::abs(stats.rollingDriftPercent) > 0.2)
    {
        ctFrameTimingLabel_->setStyleSheet(QStringLiteral("color:#9a6700;"));
    }
    else
    {
        ctFrameTimingLabel_->setStyleSheet(QStringLiteral("color:#1b7f3a;"));
    }
}

int MainWindow::estimateCtTotalFrames() const
{
    const int projections = std::max(0, ctSettings_.projectionCount);
    if (ctSettings_.mode == CtAcquisitionMode::TimeSeries2D)
    {
        return projections;
    }
    int frames = projections;
    if (ctSettings_.autoCor)
    {
        frames += 1;
    }
    if (ctSettings_.flatCount > 0)
    {
        int flatGroups = 2;
        if (ctSettings_.mode == CtAcquisitionMode::StepAndShoot
            && ctSettings_.flatGap > 0
            && projections > 1)
        {
            flatGroups += (projections - 1) / ctSettings_.flatGap;
        }
        frames += flatGroups * ctSettings_.flatCount;
    }
    return std::max(0, frames);
}

double MainWindow::estimateAxisMoveSeconds(const QString& axisName, double distanceUnits) const
{
    const auto it = motorAxes_.find(axisName);
    if (it == motorAxes_.end())
    {
        return 0.0;
    }
    const double distance = std::abs(distanceUnits);
    const double topSpeed = it->speedSpin ? std::max(1e-9, it->speedSpin->value()) : 1.0;
    const double accelTime = it->accelSpin ? std::max(0.0, it->accelSpin->value()) : 0.0;
    constexpr double kCommandSettleSeconds = 0.08;
    return distance / topSpeed + accelTime + kCommandSettleSeconds;
}

double MainWindow::estimateCtAcquisitionSeconds(int totalFrames) const
{
    if (totalFrames <= 0)
    {
        return 0.0;
    }
    const int projections = std::max(0, ctSettings_.projectionCount);
    const double exposureS = std::max(0.001, exposureMsFromSettings(ctSettings_.camera)) / 1000.0;
    constexpr double kPreparedFrameOverheadS = 0.04;
    if (ctSettings_.mode == CtAcquisitionMode::TimeSeries2D)
    {
        const double intervalS = std::max(0.001, ctSettings_.timeSeriesFrameIntervalMs) / 1000.0;
        return projections > 0
            ? (static_cast<double>(std::max(0, projections - 1)) * intervalS + exposureS)
            : 0.0;
    }
    const int corFrames = ctSettings_.autoCor ? 1 : 0;
    const int flatFrames = std::max(0, totalFrames - projections - corFrames);

    if (ctSettings_.mode == CtAcquisitionMode::FlyScan)
    {
        const double scanS = ctSettings_.flyScanTimeS > 0.0
            ? ctSettings_.flyScanTimeS
            : (std::max(0.0, ctSettings_.flyFrameIntervalMs) * static_cast<double>(projections) / 1000.0);
        const double referenceFrameS = static_cast<double>(flatFrames) * (exposureS + kPreparedFrameOverheadS);
        const int flatGroups = ctSettings_.flatCount > 0 ? 2 : 0;
        const double yMoveS = static_cast<double>(flatGroups) * 2.0
            * estimateAxisMoveSeconds(QStringLiteral("Y"), ctSettings_.flatMoveDistanceUm);
        const double flySweepS = ctSettings_.flySpeedDegPerSec > 0.0
            ? ((180.0 + 2.0 * std::max(0.0, ctSettings_.flyLeadAngleDeg)) / ctSettings_.flySpeedDegPerSec
                + estimateAxisMoveSeconds(QStringLiteral("R"), 0.0))
            : scanS;
        return std::max(scanS, flySweepS) + referenceFrameS + yMoveS;
    }

    int flatGroups = 0;
    if (ctSettings_.flatCount > 0)
    {
        flatGroups = 2;
        if (ctSettings_.flatGap > 0 && projections > 1)
        {
            flatGroups += (projections - 1) / ctSettings_.flatGap;
        }
    }
    const double angleStep = projections > 0 ? 180.0 / static_cast<double>(projections) : 0.0;
    const int smallRMoveCount = projections;
    const double rSmallMoveS = static_cast<double>(smallRMoveCount)
        * estimateAxisMoveSeconds(QStringLiteral("R"), angleStep);
    const double rInitialMoveS = estimateAxisMoveSeconds(QStringLiteral("R"), 0.0);
    const double yMoveS = static_cast<double>(flatGroups) * 2.0
        * estimateAxisMoveSeconds(QStringLiteral("Y"), ctSettings_.flatMoveDistanceUm);
    const double cameraS = static_cast<double>(totalFrames) * (exposureS + kPreparedFrameOverheadS);
    return cameraS + rInitialMoveS + rSmallMoveS + yMoveS;
}

void MainWindow::updateCtProgressUi()
{
    if (!ctProgressBar_ || !ctTimingLabel_)
    {
        return;
    }

    const qint64 nowMs = QDateTime::currentMSecsSinceEpoch();
    const double elapsedS = ctAcquisitionStartedMs_ > 0
        ? static_cast<double>(std::max<qint64>(0, (ctCompletedMs_ > 0 && !ctRunning_) ? (ctCompletedMs_ - ctAcquisitionStartedMs_) : (nowMs - ctAcquisitionStartedMs_))) / 1000.0
        : 0.0;
    const int totalFrames = std::max(0, ctEstimatedTotalFrames_);
    const int savedFrames = std::max(0, ctFrameSavedCount_);
    const double frameRatio = totalFrames > 0
        ? std::clamp(static_cast<double>(savedFrames) / static_cast<double>(totalFrames), 0.0, 1.0)
        : 0.0;
    const double timeRatio = ctEstimatedTotalSeconds_ > 0.0
        ? std::clamp(elapsedS / ctEstimatedTotalSeconds_, 0.0, 1.0)
        : 0.0;
    double progressRatio = std::max(frameRatio, timeRatio);
    if (ctRunning_)
    {
        progressRatio = std::min(progressRatio, 0.99);
    }

    ctProgressBar_->setValue(static_cast<int>(std::llround(progressRatio * static_cast<double>(ctProgressBar_->maximum()))));

    double remainingS = 0.0;
    const QString frameText = totalFrames > 0
        ? QStringLiteral("Frames %1/%2").arg(savedFrames).arg(totalFrames)
        : QStringLiteral("Frames %1").arg(savedFrames);
    if (ctRunning_)
    {
        if (savedFrames >= 3 && totalFrames > savedFrames)
        {
            remainingS = (elapsedS / static_cast<double>(savedFrames)) * static_cast<double>(totalFrames - savedFrames);
        }
        else if (ctEstimatedTotalSeconds_ > 0.0)
        {
            remainingS = std::max(0.0, ctEstimatedTotalSeconds_ - elapsedS);
        }
        ctTimingLabel_->setText(QStringLiteral("%1 | Elapsed %2 / remaining %3")
            .arg(frameText, formatClockDuration(elapsedS), formatClockDuration(remainingS)));
    }
    else if (ctCompletedMs_ > 0)
    {
        ctTimingLabel_->setText(QStringLiteral("%1 | Elapsed %2 / remaining 0:00")
            .arg(frameText, formatClockDuration(elapsedS)));
    }
    else
    {
        ctTimingLabel_->setText(QStringLiteral("Elapsed 0:00 / remaining --"));
    }
}

void MainWindow::appendLog(const QString& text)
{
    if (isRoutineMotorLog(text))
    {
        return;
    }
    const QDateTime now = QDateTime::currentDateTime();
    const QString uiText = QStringLiteral("[%1] %2").arg(now.toString(QStringLiteral("HH:mm:ss.zzz")), text);
    logEdit_->append(uiText);
    recentLogLines_.append(uiText);
    while (recentLogLines_.size() > 200)
    {
        recentLogLines_.removeFirst();
    }

    QFile file(QDir(qEnvironmentVariable("CT_UI_SMOKE",QCoreApplication::applicationDirPath()))
                   .filePath(QStringLiteral("ct_workstation_run.log")));
    if (file.open(QIODevice::WriteOnly | QIODevice::Append | QIODevice::Text))
    {
        QTextStream stream(&file);
        stream << now.toString(Qt::ISODateWithMs) << " " << text << '\n';
    }
}

void MainWindow::browseWatchDir()
{
    const QString path = QFileDialog::getExistingDirectory(this, QStringLiteral("Select Input Directory"), watchDirEdit_->text());
    if (!path.isEmpty())
    {
        watchDirEdit_->setText(path);
        importScanManifestForUi(path);
    }
}

void MainWindow::importScanManifestForUi(const QString& path)
{
    const QString manifestPath = manifestPathForProjectionDir(QDir::fromNativeSeparators(path.trimmed()));
    QJsonObject manifest;
    QString error;
    if (!readJsonFile(manifestPath, &manifest, &error))
    {
        appendLog(QStringLiteral("Scan import skipped: %1").arg(error));
        return;
    }
    if (manifest.value(QStringLiteral("TYPE")).toString() != QStringLiteral("CT_STREAM_SCAN_MANIFEST")
        || !manifest.value(QStringLiteral("COMPLETED")).toBool(false))
    {
        appendLog(QStringLiteral("Scan import rejected: completed CT scan_manifest.json is required."));
        return;
    }
    const QJsonObject acq = manifest.value(QStringLiteral("ACQUISITION")).toObject();
    const int width = acq.value(QStringLiteral("IMAGE_WIDTH")).toInt();
    const int height = acq.value(QStringLiteral("IMAGE_HEIGHT")).toInt();
    const int angles = acq.value(QStringLiteral("PROJECTION_COUNT")).toInt();
    if (width <= 0 || height <= 0 || angles <= 0)
    {
        appendLog(QStringLiteral("Scan import rejected: manifest geometry is invalid."));
        return;
    }
    applyingConfig_ = true;
    volWSpin_->setValue(width);
    volHSpin_->setValue(height);
    totalAnglesSpin_->setValue(angles);
    angleOffsetSpin_->setValue(acq.value(QStringLiteral("BEGINNING_ANGLE_DEG")).toDouble(angleOffsetSpin_->value()));
    corAutoCheck_->setChecked(true);
    corShiftSpin_->setValue(0.0);
    applyingConfig_ = false;
    appendLog(QStringLiteral("Imported CT scan facts: %1x%2, %3 projections; Save Dir kept unchanged.")
        .arg(width).arg(height).arg(angles));
}

void MainWindow::browseSaveDir()
{
    const QString path = QFileDialog::getExistingDirectory(this, QStringLiteral("Select Reconstruction Folder"),
        saveDirEdit_->text());
    if (!path.isEmpty())
    {
        saveDirEdit_->setText(path);
    }
}

void MainWindow::browseCameraSaveDir()
{
    const QString path = QFileDialog::getExistingDirectory(this, QStringLiteral("Select Camera Output Directory"), cameraSaveDirEdit_->text());
    if (!path.isEmpty())
    {
        cameraSaveDirEdit_->setText(path);
    }
}

void MainWindow::browseCtSavePath()
{
    const QString path = QFileDialog::getExistingDirectory(this, QStringLiteral("Select CT Save Path"), ctSavePathEdit_->text());
    if (!path.isEmpty())
    {
        ctSavePathEdit_->setText(path);
    }
}

void MainWindow::startCameraWorker()
{
    cameraWorker_ = new PvcamCameraWorker();
    cameraWorker_->moveToThread(&cameraThread_);
    connect(cameraWorker_, &PvcamCameraWorker::cameraStateChanged, this, [this](const QString& state) {
        if (shuttingDown_) { return; }
        cameraStateLabel_->setText(state);
        if (!timingCalibrationRunning_
            && (state.contains(QStringLiteral("Error"), Qt::CaseInsensitive)
                || state.contains(QStringLiteral("unavailable"), Qt::CaseInsensitive)))
        {
            invalidateTimingCalibration(QStringLiteral("Camera session is not ready."));
        }
        if (!cameraWarmOpenComplete_
            && (state.contains(QStringLiteral("Ready"), Qt::CaseInsensitive)
                || state.contains(QStringLiteral("Error"), Qt::CaseInsensitive)
                || state.contains(QStringLiteral("unavailable"), Qt::CaseInsensitive)))
        {
            cameraWarmOpenComplete_ = true;
            cameraWarmOpenCompletedMs_ = QDateTime::currentMSecsSinceEpoch();
            writeStartupTrace(QStringLiteral("camera warm open complete: %1").arg(state));
            if (reconStartDeferredForCameraWarmOpen_)
            {
                reconStartDeferredForCameraWarmOpen_ = false;
                QTimer::singleShot(static_cast<int>(kReconQueueCameraSettleMs), this, &MainWindow::startNextQueuedReconstruction);
            }
        }
    });
    connect(cameraWorker_, &PvcamCameraWorker::frameReady, this, [this](const CameraFrame& frame) {
#ifdef CT_HAS_DCAM
        if (cameraWorker_) cameraWorker_->previewConsumed();
#endif
        if (ctRunning_ && !ctStopRequested_ && ctWaitingForFrame_)
        {
            enqueueCtFrame(frame);
            return;
        }
        if (mosaicPreviewMode_ && mosaicPreviewCapturePending_)
        {
            if (mosaicPreviewImageWidth_ > 0 && (mosaicPreviewImageWidth_ != frame.width || mosaicPreviewImageHeight_ != frame.height)) {
                abortMosaic(QStringLiteral("Preview frame dimensions changed during acquisition.")); return;
            }
            mosaicPreviewImageWidth_ = frame.width;
            mosaicPreviewImageHeight_ = frame.height;
            mosaicPreviewRecord_["ACTUAL_IMAGE_WIDTH"] = frame.width;
            mosaicPreviewRecord_["ACTUAL_IMAGE_HEIGHT"] = frame.height;
        }
        updateCameraFrame(frame);
    });
    connect(cameraWorker_, &PvcamCameraWorker::logMessage, this, &MainWindow::appendLog);
    connect(cameraWorker_, &PvcamCameraWorker::timingCalibrationFinished,
        this, &MainWindow::handleTimingCalibrationResult);
    connect(cameraWorker_, &PvcamCameraWorker::continuousStatsChanged, this,
        [this](qint64 rawFrames, qint64 keptFrames, qint64 discardedFrames,
            qint64 deviceDroppedFrames, int poolInUse, int poolPeak) {
            ctContinuousRawFrames_ = rawFrames;
            ctContinuousDiscardedFrames_ = discardedFrames;
            ctContinuousDeviceDroppedFrames_ = deviceDroppedFrames;
            ctFramePoolInUse_ = poolInUse;
            ctFramePoolPeak_ = std::max(ctFramePoolPeak_, poolPeak);
            if (ctRunning_ && (ctSettings_.mode == CtAcquisitionMode::FlyScan
                || ctSettings_.mode == CtAcquisitionMode::TimeSeries2D))
            {
                ctFrameSavedCount_ = ctContinuousFrameBaseCount_ + static_cast<int>(keptFrames);
                if (ctSettings_.mode == CtAcquisitionMode::TimeSeries2D)
                {
                    ctProjectionIndex_ = static_cast<int>(keptFrames);
                    ctStatusLabel_->setText(QStringLiteral("2D %1/%2")
                        .arg(std::min(ctProjectionIndex_, ctSettings_.projectionCount))
                        .arg(ctSettings_.projectionCount));
                }
                else
                {
                    ctStatusLabel_->setText(QStringLiteral("Fly Tomo %1/%2")
                        .arg(std::min(static_cast<int>(keptFrames), ctSettings_.projectionCount))
                        .arg(ctSettings_.projectionCount));
                }
                updateCtProgressUi();
            }
            if (ctBufferLabel_)
            {
                const double inUseGiB = static_cast<double>(poolInUse) * static_cast<double>(ctWriterFrameBytes_)
                    / (1024.0 * 1024.0 * 1024.0);
                const int activeFramePoolCapacity = std::max(1, ctSettings_.camera.framePoolCapacity);
                const double capacityGiB = static_cast<double>(activeFramePoolCapacity) * static_cast<double>(ctWriterFrameBytes_)
                    / (1024.0 * 1024.0 * 1024.0);
                ctBufferLabel_->setText(QStringLiteral("%1 / %2 frames, peak %3, %4 / %5 GiB")
                    .arg(poolInUse)
                    .arg(activeFramePoolCapacity)
                    .arg(ctFramePoolPeak_)
                    .arg(inUseGiB, 0, 'f', 1)
                    .arg(capacityGiB, 0, 'f', 1));
            }
        });
    connect(cameraWorker_, &PvcamCameraWorker::continuousRingStatsChanged, this,
        [this](int estimatedUnread, int capacity, int peakEstimatedUnread) {
            ctPvcamRingEstimatedUnread_ = estimatedUnread;
            ctPvcamRingCapacity_ = capacity;
            ctPvcamRingPeakEstimatedUnread_ = std::max(ctPvcamRingPeakEstimatedUnread_, peakEstimatedUnread);
            const qint64 nowMs = QDateTime::currentMSecsSinceEpoch();
            if (ctPvcamRingLabel_ && (ctPvcamRingLastUiUpdateMs_ == 0
                || nowMs - ctPvcamRingLastUiUpdateMs_ >= 100))
            {
                ctPvcamRingLastUiUpdateMs_ = nowMs;
                ctPvcamRingLabel_->setText(QStringLiteral("estimated unread %1 / %2 | peak %3")
                    .arg(estimatedUnread)
                    .arg(capacity)
                    .arg(ctPvcamRingPeakEstimatedUnread_));
            }
        });
    connect(cameraWorker_, &PvcamCameraWorker::continuousTimingStatsChanged, this,
        [this](const ContinuousTimingStats& stats) {
            if (!ctRunning_ || (ctSettings_.mode != CtAcquisitionMode::FlyScan
                && ctSettings_.mode != CtAcquisitionMode::TimeSeries2D))
            {
                return;
            }
            ctContinuousTimingStats_ = stats;
            ctContinuousDeviceDroppedFrames_ = stats.deviceDroppedFrames;
            if (stats.valid)
            {
                const double absDrift = std::abs(stats.rollingDriftPercent);
                const int driftLevel = absDrift > 1.0 ? 2 : (absDrift > 0.2 ? 1 : 0);
                if (driftLevel != ctContinuousTimingDriftLevel_)
                {
                    if (driftLevel > 0)
                    {
                        appendLog(QStringLiteral("Continuous timing warning: rolling drift=%1%, rolling=%2 ms, baseline=%3 ms.")
                            .arg(stats.rollingDriftPercent, 0, 'f', 4)
                            .arg(stats.rollingPeriodMs, 0, 'f', 6)
                            .arg(stats.baselinePeriodMs, 0, 'f', 6));
                    }
                    else if (ctContinuousTimingDriftLevel_ > 0)
                    {
                        appendLog(QStringLiteral("Continuous timing recovered: rolling drift=%1%.")
                            .arg(stats.rollingDriftPercent, 0, 'f', 4));
                    }
                    ctContinuousTimingDriftLevel_ = driftLevel;
                }
            }
            updateContinuousTimingUi();
            if (stats.frameLossDetected && ctStatusLabel_)
            {
                ctStatusLabel_->setText(QStringLiteral("Failed: device frame lost"));
                ctStatusLabel_->setStyleSheet(QStringLiteral("color:#b00020; font-weight:600;"));
            }
        });
    connect(cameraWorker_, &PvcamCameraWorker::continuousIntervalStrategyResolved, this, [this](const QString& strategy, const QString& reason) {
        if (!ctRunning_)
        {
            return;
        }
        ctContinuousIntervalStrategy_ = strategy;
        ctContinuousIntervalFallbackReason_ = reason;
    });
    connect(cameraWorker_, &PvcamCameraWorker::captureFinished, this, [this](bool ok, const QString& message) {
        if (shuttingDown_) { return; }
        if (mosaicPreviewMode_ && mosaicPreviewCapturePending_)
        {
            finishMosaicPreviewCapture(ok, message);
            return;
        }
        if (ctRunning_)
        {
            if (ctSettings_.mode == CtAcquisitionMode::TimeSeries2D && ctTimeSeriesCapturing_)
            {
                if (!ctContinuousCaptureActive_)
                {
                    appendLog(QStringLiteral("Ignoring stale camera completion while 2D continuous capture is starting: %1")
                        .arg(message));
                    return;
                }
                ctContinuousCaptureActive_ = false;
                ctContinuousStartPending_ = false;
                ctTimeSeriesCapturing_ = false;
                ctWaitingForFrame_ = false;
                ctWaitingForCaptureFinish_ = false;
                ctFlyScanFinishedMs_ = QDateTime::currentMSecsSinceEpoch();
                if (ctCurrentFrameBatchStartedMs_ > 0)
                {
                    ctFrameCaptureMs_ += std::max<qint64>(0, ctFlyScanFinishedMs_ - ctCurrentFrameBatchStartedMs_);
                    ctCurrentFrameBatchStartedMs_ = 0;
                    ++ctFrameBatchCount_;
                }
                appendLog(QStringLiteral("ORCA 2D time series capture %1: %2")
                    .arg(ok ? QStringLiteral("ok") : QStringLiteral("failed"), message));
                if (!ok && !ctStopRequested_)
                {
                    ctPendingFinishErrorMessage_ = QStringLiteral("ORCA 2D time series failed: %1").arg(message);
                }
                if (ctWriter_ && ctWriterFinishRequestedMs_ <= 0)
                {
                    ctWriterFinishRequestedMs_ = QDateTime::currentMSecsSinceEpoch();
                    QMetaObject::invokeMethod(ctWriter_, "finish", Qt::QueuedConnection);
                }
                return;
            }
            if (ctSettings_.mode == CtAcquisitionMode::FlyScan && ctFlyScanCapturing_)
            {
                if (!ctContinuousCaptureActive_)
                {
                    appendLog(QStringLiteral("Ignoring stale camera completion while Fly continuous capture is starting: %1")
                        .arg(message));
                    return;
                }
                ctContinuousCaptureActive_ = false;
                ctContinuousStartPending_ = false;
                ctFlyScanCapturing_ = false;
                ctWaitingForFrame_ = false;
                ctWaitingForCaptureFinish_ = false;
                ctFlyScanFinishedMs_ = QDateTime::currentMSecsSinceEpoch();
                if (ctCurrentFrameBatchStartedMs_ > 0)
                {
                    ctFrameCaptureMs_ += std::max<qint64>(0, ctFlyScanFinishedMs_ - ctCurrentFrameBatchStartedMs_);
                    ctCurrentFrameBatchStartedMs_ = 0;
                    ++ctFrameBatchCount_;
                }
                appendLog(QStringLiteral("ORCA fly scan capture %1: %2")
                    .arg(ok ? QStringLiteral("ok") : QStringLiteral("failed"), message));
                if (!ok)
                {
                    if (ctPendingFinishErrorMessage_.isEmpty() && !ctStopRequested_)
                        ctPendingFinishErrorMessage_ = QStringLiteral("ORCA fly scan failed: %1").arg(message);
                    if (!ctStopRequested_ && kohzuController_)
                    {
                        QMetaObject::invokeMethod(kohzuController_, "stopAllAxes", Qt::QueuedConnection);
                    }
                    if (ctWriter_ && ctWriterFinishRequestedMs_ <= 0)
                    {
                        ctWriterFinishRequestedMs_ = QDateTime::currentMSecsSinceEpoch();
                        QMetaObject::invokeMethod(ctWriter_, "finish", Qt::QueuedConnection);
                    }
                    return;
                }
                if (!ctPendingFinishErrorMessage_.isEmpty()) {
                    if (ctWriter_ && ctWriterFinishRequestedMs_ <= 0) {
                        ctWriterFinishRequestedMs_ = QDateTime::currentMSecsSinceEpoch();
                        QMetaObject::invokeMethod(ctWriter_, "finish", Qt::QueuedConnection);
                    }
                    return;
                }
                if (ctStopRequested_) return;
                ctFlyRestartingPreparedAfterScan_ = true;
                ctPreparedStartedMs_ = QDateTime::currentMSecsSinceEpoch();
                QMetaObject::invokeMethod(cameraWorker_, "beginPreparedCapture", Qt::QueuedConnection,
                    Q_ARG(ct::PvcamCaptureSettings, ctSettings_.camera));
                return;
            }
            if (!ok && !ctReplayRunning_)
            {
                finishCtAcquisition(false, QStringLiteral("ORCA capture failed outside prepared CT path: %1").arg(message));
            }
            return;
        }
        const bool shouldRestartLive = cameraRestartLiveAfterStop_;
        cameraRestartLiveAfterStop_ = false;
        cameraLiveRunning_ = false;
        const bool completedSingleSnap = pendingSingleSnapIndex_ >= 0;
        const int completedSingleSnapIndex = pendingSingleSnapIndex_;
        pendingSingleSnapIndex_ = -1;
        cameraSnapButton_->setEnabled(true);
        cameraLiveButton_->setEnabled(true);
        cameraLiveButton_->setText(QStringLiteral("Open Live"));
        cameraApplyRoiButton_->setEnabled(true);
        cameraResetRoiButton_->setEnabled(true);
        if (ok && completedSingleSnap)
        {
            cameraSnapIndexSpin_->setValue(std::min(cameraSnapIndexSpin_->maximum(), completedSingleSnapIndex + 1));
        }
        appendLog(QStringLiteral("ORCA capture %1: %2").arg(ok ? QStringLiteral("ok") : QStringLiteral("failed"), message));
        if (timingCalibrationPendingAfterLiveStop_)
        {
            timingCalibrationPendingAfterLiveStop_ = false;
            if (ok)
            {
                QTimer::singleShot(0, this, &MainWindow::startTimingCalibration);
            }
            else
            {
                timingRestoreLiveAfterFinish_ = false;
                invalidateTimingCalibration(QStringLiteral("Failed to stop Live before timing calibration."));
            }
            return;
        }
        if (shouldRestartLive && ok)
        {
            toggleCameraLivePreview();
        }
    });
    connect(cameraWorker_, &PvcamCameraWorker::preparedCaptureReady, this, [this](bool ok, const QString& message) {
        if (shuttingDown_ || !ctRunning_ || ctReplayRunning_) { return; }
        if (!ok)
        {
            finishCtAcquisition(false, QStringLiteral("ORCA CT prepared setup failed: %1").arg(message));
            return;
        }
        ctPreparedReadyMs_ = QDateTime::currentMSecsSinceEpoch();
        if (ctPreparedStartedMs_ > 0)
        {
            ctPreparedSetupMs_ += std::max<qint64>(0, ctPreparedReadyMs_ - ctPreparedStartedMs_);
        }
        appendLog(message);
        if (ctSettings_.mode == CtAcquisitionMode::FlyScan && ctFlyRestartingPreparedAfterScan_)
        {
            ctFlyRestartingPreparedAfterScan_ = false;
            QTimer::singleShot(0, this, &MainWindow::advanceCtFlyAcquisition);
            return;
        }
        if (ctSettings_.mode == CtAcquisitionMode::FlyScan)
        {
            startCtFlyInitialMove();
        }
        else
        {
            startCtInitialMotorMove();
        }
    });
    connect(cameraWorker_, &PvcamCameraWorker::preparedFrameBatchFinished, this, [this](bool ok, const QString& message) {
        if (shuttingDown_ || !ctRunning_ || ctReplayRunning_) { return; }
        if (!ok)
        {
            finishCtAcquisition(false, QStringLiteral("ORCA CT prepared capture failed: %1").arg(message));
            return;
        }
        if (ctCurrentFrameBatchStartedMs_ > 0)
        {
            ctFrameCaptureMs_ += std::max<qint64>(0, QDateTime::currentMSecsSinceEpoch() - ctCurrentFrameBatchStartedMs_);
            ctCurrentFrameBatchStartedMs_ = 0;
            ++ctFrameBatchCount_;
        }
        ctWaitingForCaptureFinish_ = false;
        if (ctSettings_.mode == CtAcquisitionMode::FlyScan)
        {
            QTimer::singleShot(0, this, &MainWindow::advanceCtFlyAcquisition);
        }
        else
        {
            QTimer::singleShot(0, this, &MainWindow::advanceCtAcquisition);
        }
    });
    connect(cameraWorker_, &PvcamCameraWorker::continuousCaptureStarted, this, [this](bool ok, const QString& message) {
        if (shuttingDown_ || !ctRunning_)
        {
            return;
        }
        if (ctSettings_.mode == CtAcquisitionMode::TimeSeries2D && ctTimeSeriesCapturing_)
        {
            if (!ctContinuousStartPending_)
            {
                appendLog(QStringLiteral("Ignoring stale 2D continuous start notification: %1").arg(message));
                return;
            }
            ctContinuousStartPending_ = false;
            ctContinuousCaptureActive_ = ok;
            appendLog(message);
            if (!ok)
            {
                ctPendingFinishErrorMessage_ = QStringLiteral("ORCA 2D continuous start failed: %1").arg(message);
                if (ctWriter_ && ctWriterFinishRequestedMs_ <= 0)
                {
                    ctWriterFinishRequestedMs_ = QDateTime::currentMSecsSinceEpoch();
                    QMetaObject::invokeMethod(ctWriter_, "finish", Qt::QueuedConnection);
                }
            }
            return;
        }
        if (ctSettings_.mode != CtAcquisitionMode::FlyScan || !ctFlyScanCapturing_)
        {
            return;
        }
        if (!ctContinuousStartPending_)
        {
            appendLog(QStringLiteral("Ignoring stale Fly continuous start notification: %1").arg(message));
            return;
        }
        ctContinuousStartPending_ = false;
        ctContinuousCaptureActive_ = ok;
        appendLog(message);
        if (!ok)
        {
            finishCtAcquisition(false, QStringLiteral("ORCA fly continuous start failed: %1").arg(message));
            return;
        }
        startCtFlyScanMotorSweep();
    });
    cameraThread_.start();
    // Continuous DCAM polling must win a scheduling race against TIFF
    // compression. The writer is bounded and non-blocking; letting the camera
    // thread run at high priority prevents a transient CPU burst from filling
    // the hardware ring and turning into a frame-number gap.
    cameraThread_.setPriority(QThread::HighPriority);
    cameraWarmOpenComplete_ = true;
    cameraWarmOpenCompletedMs_ = QDateTime::currentMSecsSinceEpoch();
    appendLog(QStringLiteral("ORCA warm open deferred; camera will open on Live/Snap/CT."));
    writeStartupTrace(QStringLiteral("DCAM warmOpen deferred until first camera use"));

    ctWriter_ = new CtTiffWriter();
    ctWriter_->moveToThread(&ctWriterThread_);
    ctContinuousRouter_ = new ContinuousFrameRouter(this);
    connect(ctContinuousRouter_, &ContinuousFrameRouter::previewFrameReady, this,
        [this](const CameraFrame& frame) {
            if (ctRunning_ && (ctSettings_.mode == CtAcquisitionMode::FlyScan
                || ctSettings_.mode == CtAcquisitionMode::TimeSeries2D))
            {
                updateCameraFrameForCtPreview(frame);
            }
        }, Qt::QueuedConnection);
    connect(ctContinuousRouter_, &ContinuousFrameRouter::frameBatchFinished, this,
        &MainWindow::handleContinuousFrameBatch, Qt::QueuedConnection);
    connect(ctWriter_, &CtTiffWriter::logMessage, this, &MainWindow::appendLog);
    connect(ctWriter_, &CtTiffWriter::queueChanged, this, [this](int queued, int saved) {
        const double elapsedSeconds = ctWriterStartedMs_ > 0
            ? std::max(0.001, static_cast<double>(QDateTime::currentMSecsSinceEpoch() - ctWriterStartedMs_) / 1000.0)
            : 0.001;
        const double mibPerSecond = (static_cast<double>(saved) * static_cast<double>(ctWriterFrameBytes_))
            / (1024.0 * 1024.0) / elapsedSeconds;
        const double queuedGiB = (static_cast<double>(queued) * static_cast<double>(ctWriterFrameBytes_))
            / (1024.0 * 1024.0 * 1024.0);
        const double capacityGiB = (static_cast<double>(ctWriterQueueCapacity_) * static_cast<double>(ctWriterFrameBytes_))
            / (1024.0 * 1024.0 * 1024.0);
        if (ctWriterLabel_)
        {
            ctWriterLabel_->setText(QStringLiteral("%1 threads, %2 MiB/s, queue %3, saved %4")
                .arg(std::max(0, ctWriterThreads_))
                .arg(mibPerSecond, 0, 'f', 1)
                .arg(queued)
                .arg(saved));
        }
        if (ctBufferLabel_ && ctSettings_.mode == CtAcquisitionMode::StepAndShoot)
        {
            ctBufferLabel_->setText(QStringLiteral("%1 / %2 frames, %3 / %4 GiB")
                .arg(queued)
                .arg(std::max(0, ctWriterQueueCapacity_))
                .arg(queuedGiB, 0, 'f', 1)
                .arg(capacityGiB, 0, 'f', 1));
        }
    });
    connect(ctWriter_, &CtTiffWriter::beamAlert, this, [this](const QString &dir,const QString &reason,bool stop) {
        if (!ctRunning_ || !mosaicFormalMode_ || dir!=ctSettings_.savePath) return;
        appendLog(QFileInfo(dir).fileName()+" "+reason);
        if (stop && !ctStopRequested_ && !ctWriterFinishRequestedMs_) {
            ctPendingFinishErrorMessage_=reason;
            stopCtAcquisition();
        }
    },Qt::QueuedConnection);
    connect(ctWriter_, &CtTiffWriter::beamFinished, this, [this](const QString &dir,const QJsonObject &report) {
        if (!ctRunning_ || !mosaicFormalMode_ || dir!=ctSettings_.savePath) return;
        mosaicBeamReport_=report;
        // Zero received images can mean a camera timeout, stop or writer
        // error. It supplies no evidence about the beam.
        if (report["STATUS"]!="OK" && report["STATUS"]!="EMPTY" && ctPendingFinishErrorMessage_.isEmpty())
            ctPendingFinishErrorMessage_=BeamQuality::describe(report);
    },Qt::QueuedConnection);
    connect(ctWriter_, &CtTiffWriter::finished, this, [this](bool ok, const QString& message) {
        appendLog(message);
        if (ctRunning_)
        {
            mosaicWriterPending_=false;
            const bool hasCaptureError = !ctPendingFinishErrorMessage_.isEmpty();
            finishCtAcquisition(ok && !ctStopRequested_ && !hasCaptureError,
                ctStopRequested_ && !hasCaptureError
                    ? QStringLiteral("CT acquisition stopped by user.")
                    : (hasCaptureError ? ctPendingFinishErrorMessage_ : message));
        }
    });
    ctWriterThread_.start();
}

#ifdef CT_HAS_DCAM
void MainWindow::setupGratingLink(QGroupBox* cameraGroup)
{
    gratingLink_ = new GratingLink(this);
    connect(gratingButton_, &QPushButton::clicked, this, &MainWindow::toggleGratingLink);
    connect(gratingLink_, &GratingLink::status, gratingStatus_, &QLabel::setText);
    connect(gratingLink_, &GratingLink::prepareCamera, this, [this] {
        QMetaObject::invokeMethod(cameraWorker_, "beginPreparedCapture", Qt::QueuedConnection,
            Q_ARG(ct::PvcamCaptureSettings, gratingSettings_));
    });
    connect(cameraWorker_, &PvcamCameraWorker::preparedCaptureReady, gratingLink_, &GratingLink::prepared);
    connect(gratingLink_, &GratingLink::expose, cameraWorker_,
        &PvcamCameraWorker::captureGratingFrame, Qt::QueuedConnection);
    connect(cameraWorker_, &PvcamCameraWorker::gratingFrameFinished, this,
        [this](const CameraFrame& frame, const QString& error) {
            if (shuttingDown_ || !gratingActive_) return;
            gratingLink_->captured(frame, error);
            if (error.isEmpty()) updateCameraFrame(frame);
        });
    connect(gratingLink_, &GratingLink::saved, this, [this](int index, const QString& path) {
        cameraSnapIndexSpin_->setValue(index + 1);
        appendLog("Grating TIFF: " + path);
    });
    connect(gratingLink_, &GratingLink::finished, this, [this,cameraGroup](bool ok, const QString& detail) {
        if (shuttingDown_) return;
        gratingStatus_->setText(ok ? detail : QStringLiteral("联动已停止 · 查看日志"));
        gratingStatus_->setToolTip(detail);
        appendLog("Grating: " + detail);
        gratingButton_->setEnabled(false);
        cameraWorker_->stopCapture(); // atomic; close handles on the worker thread
        auto* worker = cameraWorker_;
        QMetaObject::invokeMethod(worker, [this,worker,cameraGroup] {
            worker->endPreparedCapture();
            QMetaObject::invokeMethod(this, [this,cameraGroup] {
                if (shuttingDown_) return;
                cameraGroup->setEnabled(true);
                gratingButton_->setEnabled(true);
                lockForGrating(false);
            }, Qt::QueuedConnection);
        }, Qt::QueuedConnection);
    });
    connect(gratingLink_, &GratingLink::status, cameraGroup, [cameraGroup] { cameraGroup->setEnabled(false); });
}

void MainWindow::lockForGrating(bool locked)
{
    gratingActive_ = locked;
    gratingButton_->setText(locked ? QStringLiteral("取消联动") : QStringLiteral("光栅联动"));
    ctModeTabs_->setEnabled(!locked);
    updateCtModeUiState();
    updateMotorUiEnabled();
}

void MainWindow::toggleGratingLink()
{
    if (gratingActive_) return gratingLink_->cancel("Cancelled in XStream");
    if (!cameraWorker_ || cameraLiveRunning_ || cameraRestartLiveAfterStop_
        || !cameraLiveButton_->isEnabled() || cameraSnapSaveInProgress_ || pendingSingleSnapIndex_ >= 0
        || timingCalibrationPendingAfterLiveStop_ || timingCalibrationRunning_ || ctRunning_
        || mosaicRunning_ || mosaicChecking_ || mosaicRecoveringJobs_ || ctRecoveryPending_ || ctHardwareStopPending_
        || std::any_of(motorAxes_.cbegin(),motorAxes_.cend(),[](const auto& a){return a.active;})) {
        gratingStatus_->setText(QStringLiteral("请先关闭 Live，等待其他操作结束"));
        return;
    }
    normalizeCameraRoi();
    auto& s = gratingSettings_;
    s.frameCount = s.framePoolCapacity = s.queueCapacity = 1;
    s.exposureValue = cameraExposureSpin_->value();
    s.exposureUnit = cameraExposureUnitFromText(cameraExposureUnitCombo_->currentText());
    s.roiX = cameraRoiXSpin_->value();
    s.roiY = cameraRoiYSpin_->value();
    s.roiWidth = cameraRoiWidthSpin_->value();
    s.roiHeight = cameraRoiHeightSpin_->value();
    GratingLink::Options opts{cameraSaveDirEdit_->text().trimmed(), cameraSnapPrefixEdit_->text(),
        cameraSnapPaddingSpin_->value(), cameraSnapIndexSpin_->value(), s.roiX, s.roiY, s.roiWidth,
        s.roiHeight, exposureMsFromSettings(s)};
    QString error;
    if (!gratingLink_->listen(opts, &error)) {
        appendLog("Grating: " + error);
        gratingStatus_->setText(QStringLiteral("无法启用 · 查看日志"));
        return;
    }
    gratingStatus_->setToolTip(QStringLiteral("本机 127.0.0.1:42321 · 在光栅尺窗口开始扫描"));
    lockForGrating(true);
    appendLog("Grating ready on 127.0.0.1:42321. Waiting for the local scanner.");
}
#endif

void MainWindow::snapCameraFrame()
{
    if (gratingActive_) return;
    if (mosaicRunning_) return;
    if (!cameraWorker_)
    {
        appendLog(QStringLiteral("ORCA worker is unavailable."));
        return;
    }

    if (cameraLiveRunning_)
    {
        if (cameraSnapSaveInProgress_)
        {
            appendLog(QStringLiteral("ORCA snap is still saving; wait for it to finish before taking another snap."));
            return;
        }
        if (lastCameraSaveFrame_.empty())
        {
            appendLog(QStringLiteral("No ORCA live frame is available yet; wait for the first preview frame before Snap."));
            return;
        }
        const QString outputDir = cameraSaveDirEdit_->text();
        QDir().mkpath(outputDir);
        if (!QFileInfo(outputDir).isDir())
        {
            appendLog(QStringLiteral("ORCA snap failed: output directory is unavailable."));
            return;
        }
        const int snapIndex = cameraSnapIndexSpin_->value();
        const QString framePath = cameraSnapPathForIndex(
            outputDir,
            cameraSnapPrefixEdit_->text(),
            cameraSnapPaddingSpin_->value(),
            snapIndex);
        const cv::Mat frameToSave = lastCameraSaveFrame_.clone();
        cameraSnapSaveInProgress_ = true;
        cameraSnapButton_->setEnabled(false);
        appendLog(QStringLiteral("Saving ORCA live snap in background: %1.").arg(framePath));
        if (cameraSnapThread_.joinable()) cameraSnapThread_.join();
        cameraSnapThread_ = std::thread([this, framePath, frameToSave, snapIndex]() {
            QString writeError;
            const bool ok = writeImageFile(framePath, frameToSave, &writeError);
            QMetaObject::invokeMethod(this, [this, ok, writeError, framePath, snapIndex]() {
                if (shuttingDown_) { return; }
                cameraSnapSaveInProgress_ = false;
                cameraSnapButton_->setEnabled(true);
                if (ok)
                {
                    cameraSnapIndexSpin_->setValue(std::min(cameraSnapIndexSpin_->maximum(), snapIndex + 1));
                }
                appendLog(ok
                    ? QStringLiteral("ORCA live snap saved: %1.").arg(framePath)
                    : QStringLiteral("ORCA snap failed: could not save %1: %2.").arg(framePath, writeError));
            }, Qt::QueuedConnection);
        });
        return;
    }

    lastRawCameraFrame_.release();
    lastCameraSaveFrame_.release();
    lastCameraHoverFrame_.release();
    cameraPreviewScaleX_ = 1.0;
    cameraPreviewScaleY_ = 1.0;
    currentCameraPreviewWindow_ = {};
    cameraPreviewAutoWindow_ = true;
    cameraPreviewFrameCount_ = 0;
    lastCameraPreviewRenderMs_ = 0;
    lastCameraHoverFrame_.release();
    cameraPreviewScaleX_ = 1.0;
    cameraPreviewScaleY_ = 1.0;
    cameraHistogramWidget_->resetWindow();
    cameraPreviewFitInitialized_ = false;
    cameraPreviewView_->setImage(QPixmap());
    cameraPreviewView_->resetTransform();
    cameraSnapButton_->setEnabled(false);
    cameraLiveButton_->setEnabled(false);
    cameraApplyRoiButton_->setEnabled(false);
    cameraResetRoiButton_->setEnabled(false);
    const QString outputDir = cameraSaveDirEdit_->text();
    QDir().mkpath(outputDir);
    if (!QFileInfo(outputDir).isDir())
    {
        appendLog(QStringLiteral("ORCA snap failed: output directory is unavailable."));
        cameraSnapButton_->setEnabled(true);
        cameraLiveButton_->setEnabled(true);
        cameraApplyRoiButton_->setEnabled(true);
        cameraResetRoiButton_->setEnabled(true);
        return;
    }
    normalizeCameraRoi();
    const int snapIndex = cameraSnapIndexSpin_->value();
    const QString framePath = cameraSnapPathForIndex(
        outputDir,
        cameraSnapPrefixEdit_->text(),
        cameraSnapPaddingSpin_->value(),
        snapIndex);
    pendingSingleSnapIndex_ = snapIndex;

    PvcamCaptureSettings settings;
    settings.frameCount = 1;
    settings.exposureValue = cameraExposureSpin_->value();
    settings.exposureUnit = cameraExposureUnitFromText(cameraExposureUnitCombo_->currentText());
    settings.roiX = cameraRoiXSpin_->value();
    settings.roiY = cameraRoiYSpin_->value();
    settings.roiWidth = cameraRoiWidthSpin_->value();
    settings.roiHeight = cameraRoiHeightSpin_->value();
    settings.queueCapacity = 1;
    settings.saveRaw = true;
    settings.outputDir = outputDir;
    settings.filePrefix = cameraSnapPrefixEdit_->text();
    settings.filePadding = cameraSnapPaddingSpin_->value();
    settings.singleFramePath = framePath;

    appendLog(QStringLiteral("Snapping one ORCA frame to %1: ROI x=%2 y=%3 w=%4 h=%5.")
        .arg(framePath)
        .arg(settings.roiX)
        .arg(settings.roiY)
        .arg(settings.roiWidth)
        .arg(settings.roiHeight));
    QMetaObject::invokeMethod(
        cameraWorker_,
        "startCapture",
        Qt::QueuedConnection,
        Q_ARG(ct::PvcamCaptureSettings, settings));
}

void MainWindow::toggleCameraLivePreview()
{
    if (gratingActive_) return;
    if (mosaicRunning_) return;
    ++liveRestoreGeneration_;
    if (!cameraWorker_)
    {
        appendLog(QStringLiteral("ORCA worker is unavailable."));
        return;
    }

    if (cameraLiveRunning_)
    {
        stopCameraLivePreview(false);
        return;
    }

    lastRawCameraFrame_.release();
    lastCameraSaveFrame_.release();
    lastCameraHoverFrame_.release();
    cameraPreviewScaleX_ = 1.0;
    cameraPreviewScaleY_ = 1.0;
    currentCameraPreviewWindow_ = {};
    cameraPreviewAutoWindow_ = true;
    cameraPreviewFrameCount_ = 0;
    lastCameraPreviewRenderMs_ = 0;
    lastCameraHoverFrame_.release();
    cameraPreviewScaleX_ = 1.0;
    cameraPreviewScaleY_ = 1.0;
    cameraHistogramWidget_->resetWindow();
    cameraPreviewFitInitialized_ = false;
    cameraPreviewView_->setImage(QPixmap());
    cameraPreviewView_->resetTransform();
    cameraSnapButton_->setEnabled(true);
    cameraLiveButton_->setEnabled(true);
    cameraLiveButton_->setText(QStringLiteral("Close Live"));
    cameraApplyRoiButton_->setEnabled(true);
    cameraResetRoiButton_->setEnabled(true);
    cameraLiveRunning_ = true;
    normalizeCameraRoi();
#ifdef CT_HAS_DCAM
    cameraWorker_->prepareLiveRequest();
#endif

    PvcamCaptureSettings settings;
    settings.frameCount = 1;
    settings.exposureValue = cameraExposureSpin_->value();
    settings.exposureUnit = cameraExposureUnitFromText(cameraExposureUnitCombo_->currentText());
    settings.roiX = cameraRoiXSpin_->value();
    settings.roiY = cameraRoiYSpin_->value();
    settings.roiWidth = cameraRoiWidthSpin_->value();
    settings.roiHeight = cameraRoiHeightSpin_->value();
    settings.queueCapacity = 1;
    settings.saveRaw = false;
    settings.previewOnly = true;
    settings.outputDir = cameraSaveDirEdit_->text();
    settings.previewIntervalMs = previewIntervalForRoi(settings.roiWidth, settings.roiHeight);

    appendLog(QStringLiteral("Opening ORCA live preview: exposure=%1 %2, ROI x=%3 y=%4 w=%5 h=%6, UI interval=%7 ms.")
        .arg(settings.exposureValue)
        .arg(cameraExposureUnitCombo_->currentText())
        .arg(settings.roiX)
        .arg(settings.roiY)
        .arg(settings.roiWidth)
        .arg(settings.roiHeight)
        .arg(settings.previewIntervalMs));
    QMetaObject::invokeMethod(
        cameraWorker_,
        "startCapture",
        Qt::QueuedConnection,
        Q_ARG(ct::PvcamCaptureSettings, settings));
}

void MainWindow::stopCameraLivePreview(bool restartAfterStop)
{
    ++liveRestoreGeneration_;
    if (!cameraWorker_)
    {
        return;
    }
    const bool wasLiveRunning = cameraLiveRunning_;
    cameraRestartLiveAfterStop_ = restartAfterStop;
    cameraLiveRunning_ = false;
    cameraLiveButton_->setText(QStringLiteral("Open Live"));
    cameraLiveButton_->setEnabled(false);
    cameraSnapButton_->setEnabled(false);
    cameraApplyRoiButton_->setEnabled(false);
    cameraResetRoiButton_->setEnabled(false);
    if (wasLiveRunning)
    {
#ifdef CT_HAS_DCAM
        if (restartAfterStop) {
            cameraWorker_->requestLiveRestart();
            return;
        }
#endif
        QMetaObject::invokeMethod(cameraWorker_, "stopCapture", Qt::DirectConnection);
    }
}

void MainWindow::normalizeCameraRoi()
{
    const int x = camera::offset(cameraRoiXSpin_->value());
    const int y = camera::offset(cameraRoiYSpin_->value());
    const int width = camera::size(cameraRoiWidthSpin_->value(), x);
    const int height = camera::size(cameraRoiHeightSpin_->value(), y);
    cameraRoiXSpin_->setValue(x);
    cameraRoiYSpin_->setValue(y);
    cameraRoiWidthSpin_->setValue(width);
    cameraRoiHeightSpin_->setValue(height);
}

void MainWindow::applyCameraRoi()
{
    if (mosaicRunning_) return;
    normalizeCameraRoi();
    appendLog(QStringLiteral("Applied ORCA ROI x=%1 y=%2 w=%3 h=%4.")
        .arg(cameraRoiXSpin_->value()).arg(cameraRoiYSpin_->value())
        .arg(cameraRoiWidthSpin_->value()).arg(cameraRoiHeightSpin_->value()));
    if (cameraLiveRunning_)
    {
        stopCameraLivePreview(true);
    }
}

void MainWindow::resetCameraRoiFullFrame()
{
    if (mosaicRunning_) return;
    cameraRoiXSpin_->setValue(0);
    cameraRoiYSpin_->setValue(0);
    cameraRoiWidthSpin_->setValue(camera::extent);
    cameraRoiHeightSpin_->setValue(camera::extent);
    applyCameraRoi();
}

void MainWindow::updateCameraFrame(const CameraFrame& frame)
{
    if (shuttingDown_ || frame.image.empty())
    {
        return;
    }

    ++cameraPreviewFrameCount_;
    lastCameraSaveFrame_ = frame.image.clone();
    lastCameraHoverFrame_ = frame.image;
    const cv::Mat previewMat = makeCameraPreviewMat(frame.image);
    previewMat.convertTo(lastRawCameraFrame_, CV_32F);
    cameraPreviewScaleX_ = frame.image.cols > 0
        ? static_cast<double>(lastRawCameraFrame_.cols) / static_cast<double>(frame.image.cols)
        : 1.0;
    cameraPreviewScaleY_ = frame.image.rows > 0
        ? static_cast<double>(lastRawCameraFrame_.rows) / static_cast<double>(frame.image.rows)
        : 1.0;

    const PreviewWindow estimatedWindow = PreviewSliceRenderer::estimateRobustWindow(lastRawCameraFrame_);
    if (cameraPreviewAutoWindow_ && estimatedWindow.isValid())
    {
        const QSignalBlocker blocker(cameraHistogramWidget_);
        cameraHistogramWidget_->updateData(lastRawCameraFrame_);
        cameraHistogramWidget_->setWindow(estimatedWindow, false);
        currentCameraPreviewWindow_ = estimatedWindow;
    }
    else if (cameraHistogramWidget_)
    {
        const QSignalBlocker blocker(cameraHistogramWidget_);
        cameraHistogramWidget_->updateData(lastRawCameraFrame_);
        if (!currentCameraPreviewWindow_.isValid())
        {
            currentCameraPreviewWindow_ = cameraHistogramWidget_->window();
        }
        else
        {
            // Keep the user-selected window across incoming frames.  The
            // histogram data is refreshed, but its automatic sanitization
            // must not replace the render window while manual mode is held.
            cameraHistogramWidget_->setWindow(currentCameraPreviewWindow_, false);
        }
    }

    if (cameraPreviewFrameCount_ == 1)
    {
        appendLog(QStringLiteral("ORCA preview first frame: %1x%2, bitDepth=%3, cvType=%4, stride=%5.")
            .arg(frame.width)
            .arg(frame.height)
            .arg(frame.bitDepth)
            .arg(frame.cvType)
            .arg(frame.strideBytes));
    }

    const qint64 nowMs = frame.timestampMs > 0 ? frame.timestampMs : lastCameraPreviewRenderMs_ + 33;
    if (cameraPreviewFrameCount_ == 1 || nowMs - lastCameraPreviewRenderMs_ >= 33)
    {
        lastCameraPreviewRenderMs_ = nowMs;
        renderCameraPreviewWithCurrentWindow();
    }
}

void MainWindow::updateCameraFrameForCtPreview(const CameraFrame& frame)
{
    if (shuttingDown_ || frame.image.empty())
    {
        return;
    }

    ++cameraPreviewFrameCount_;
    lastCameraHoverFrame_ = frame.image;
    const qint64 nowMs = frame.timestampMs > 0
        ? frame.timestampMs
        : QDateTime::currentMSecsSinceEpoch();
    constexpr qint64 kCtPreviewIntervalMs = 50;
    if (cameraPreviewFrameCount_ > 1
        && lastCameraPreviewRenderMs_ > 0
        && nowMs - lastCameraPreviewRenderMs_ < kCtPreviewIntervalMs)
    {
        return;
    }
    lastCameraPreviewRenderMs_ = nowMs;
    const cv::Mat previewMat = makeCameraPreviewMat(frame.image);
    previewMat.convertTo(lastRawCameraFrame_, CV_32F);
    cameraPreviewScaleX_ = frame.image.cols > 0
        ? static_cast<double>(lastRawCameraFrame_.cols) / static_cast<double>(frame.image.cols)
        : 1.0;
    cameraPreviewScaleY_ = frame.image.rows > 0
        ? static_cast<double>(lastRawCameraFrame_.rows) / static_cast<double>(frame.image.rows)
        : 1.0;

    const PreviewWindow estimatedWindow = PreviewSliceRenderer::estimateRobustWindow(lastRawCameraFrame_);
    if (cameraPreviewAutoWindow_ && estimatedWindow.isValid())
    {
        currentCameraPreviewWindow_ = estimatedWindow;
    }
    if (cameraHistogramWidget_)
    {
        const QSignalBlocker blocker(cameraHistogramWidget_);
        cameraHistogramWidget_->updateData(lastRawCameraFrame_);
        if (cameraPreviewAutoWindow_)
        {
            cameraHistogramWidget_->setWindow(currentCameraPreviewWindow_, false);
            currentCameraPreviewWindow_ = cameraHistogramWidget_->window();
        }
        else if (currentCameraPreviewWindow_.isValid())
        {
            cameraHistogramWidget_->setWindow(currentCameraPreviewWindow_, false);
        }
        currentCameraPreviewWindow_ = cameraHistogramWidget_->window();
    }

    if (cameraPreviewFrameCount_ == 1)
    {
        appendLog(QStringLiteral("CT preview first frame: %1x%2, bitDepth=%3, cvType=%4, stride=%5.")
            .arg(frame.width)
            .arg(frame.height)
            .arg(frame.bitDepth)
            .arg(frame.cvType)
            .arg(frame.strideBytes));
    }

    renderCameraPreviewWithCurrentWindow();
}

void MainWindow::renderCameraPreviewWithCurrentWindow()
{
    if (lastRawCameraFrame_.empty())
    {
        return;
    }
    if (!currentCameraPreviewWindow_.isValid())
    {
        currentCameraPreviewWindow_ = PreviewSliceRenderer::estimateRobustWindow(lastRawCameraFrame_);
    }
    if (cameraPreviewAutoWindow_ && previewWindowProducesClippedImage(lastRawCameraFrame_, currentCameraPreviewWindow_))
    {
        const PreviewWindow recoveredWindow = PreviewSliceRenderer::estimateRobustWindow(lastRawCameraFrame_);
        if (recoveredWindow.isValid())
        {
            currentCameraPreviewWindow_ = recoveredWindow;
            if (cameraHistogramWidget_)
            {
                const QSignalBlocker blocker(cameraHistogramWidget_);
                cameraHistogramWidget_->updateData(lastRawCameraFrame_);
                cameraHistogramWidget_->setWindow(currentCameraPreviewWindow_, false);
                currentCameraPreviewWindow_ = cameraHistogramWidget_->window();
            }
        }
    }
    if (!currentCameraPreviewWindow_.isValid())
    {
        appendLog(QStringLiteral("ORCA preview render skipped: invalid display window."));
        return;
    }

    const QImage image = PreviewSliceRenderer::renderFloatSlice(lastRawCameraFrame_, currentCameraPreviewWindow_);
    if (!image.isNull())
    {
        cameraPreviewView_->setImage(QPixmap::fromImage(image));
        if (!cameraPreviewFitInitialized_)
        {
            cameraPreviewView_->fitWindow();
            cameraPreviewFitInitialized_ = true;
        }
        if (cameraPreviewFrameCount_ == 1)
        {
            appendLog(QStringLiteral("ORCA preview rendered first frame: %1x%2.")
                .arg(image.width())
                .arg(image.height()));
        }
    }
    else
    {
        appendLog(QStringLiteral("ORCA preview render failed: QImage is null."));
    }
}

void MainWindow::updateCameraPixelHover(int previewX, int previewY)
{
    if (!cameraPixelLabel_)
    {
        return;
    }
    const cv::Mat& source = !lastCameraHoverFrame_.empty() ? lastCameraHoverFrame_ : lastRawCameraFrame_;
    if (source.empty())
    {
        cameraPixelLabel_->setText(QStringLiteral("Camera x=- y=- value=-"));
        return;
    }
    const int sourceX = std::clamp(static_cast<int>(std::floor(static_cast<double>(previewX) / std::max(1e-9, cameraPreviewScaleX_))),
        0, source.cols - 1);
    const int sourceY = std::clamp(static_cast<int>(std::floor(static_cast<double>(previewY) / std::max(1e-9, cameraPreviewScaleY_))),
        0, source.rows - 1);
    cameraPixelLabel_->setText(QStringLiteral("Camera x=%1 y=%2 value=%3")
        .arg(sourceX)
        .arg(sourceY)
        .arg(pixelValueText(source, sourceX, sourceY)));
}

void MainWindow::updateReconPixelHover(int x, int y)
{

    if (!reconPixelLabel_)
    {
        return;
    }
    if (lastRawReconPreviewSlice_.empty())
    {
        reconPixelLabel_->setText(QStringLiteral("Recon x=- y=- value=-"));
        return;
    }
    const int sourceX = std::clamp(x, 0, lastRawReconPreviewSlice_.cols - 1);
    const int sourceY = std::clamp(y, 0, lastRawReconPreviewSlice_.rows - 1);
    reconPixelLabel_->setText(QStringLiteral("Recon x=%1 y=%2 value=%3")
        .arg(sourceX)
        .arg(sourceY)
        .arg(pixelValueText(lastRawReconPreviewSlice_, sourceX, sourceY)));
}

void MainWindow::startReconstruction()
{
    if (reconstructionTabs_ && reconstructionTabs_->widget(reconstructionTabs_->currentIndex()) == mosaicReconstructionPage_) {
        startMosaicReconstruction();
        return;
    }
    if (mosaicRunning_) { appendLog("Finish Mosaic acquisition before starting reconstruction."); return; }

    if (reconMethodCombo_->currentText() != QStringLiteral("RealTimeFBP")) {
        enqueueCurrentReconJob();
        return;
    }
    saveSessionConfig();
    progressBar_->setValue(0);
    lastRawReconPreviewSlice_.release();
    reconHistogramWidget_->resetWindow();
    currentReconPreviewWindow_ = reconHistogramWidget_->window();
    reconPreviewFitInitialized_ = false;
    reconPreviewView_->setImage(QPixmap());
    reconPreviewView_->resetTransform();
    appendLog(QStringLiteral("Starting reconstruction..."));
    controller_.startReconstruction(configFromUi());
}

void MainWindow::startCtAcquisition()
{
    if (gratingActive_) return;
    if (ctModeTabs_->currentIndex() == 4 && !mosaicLaunchingTile_)
    {
        startMosaicAcquisition();
        return;
    }

    if (ctRunning_)
    {
        appendLog(QStringLiteral("CT acquisition is already running."));
        return;
    }
    if (ctHardwareStopPending_ || (ctRecoveryPending_ && !ctRecoveryConfirmed_))
    {
        appendLog(QStringLiteral("CT acquisition blocked: previous interrupted session has not been confirmed idle. Wait for CT recovery or reconnect Kohzu."));
        return;
    }
    if (!cameraWorker_ || !ctWriter_)
    {
        appendLog(QStringLiteral("CT acquisition failed: camera or writer is unavailable."));
        return;
    }
    const int requestedModeIndex = ctModeTabs_ ? ctModeTabs_->currentIndex() : 0;
    const bool requestedFlyMode = mosaicFormalMode_
        ? mosaicFormalRecord_.value("SCAN_MODE").toString() == "FlyScan"
        : requestedModeIndex == kCtTabFly;
    const bool requestedTimeSeriesMode = !mosaicFormalMode_ && requestedModeIndex == kCtTabTimeSeries;
    if (requestedModeIndex == kCtTabTiming)
    {
        appendLog(QStringLiteral("CT acquisition is unavailable on the Timing page. Run calibration, then select Fly or 2D."));
        return;
    }
    if ((requestedFlyMode || requestedTimeSeriesMode)
        && !(timingCalibrationValid_ && timingCalibrationMatchesCurrentUi()))
    {
        appendLog(QStringLiteral("CT acquisition failed: Timing calibration is required for the current Exposure and ROI."));
        if (ctModeTabs_)
        {
            ctModeTabs_->setCurrentIndex(kCtTabTiming);
        }
        return;
    }
    if (requestedFlyMode && !qEnvironmentVariableIsSet("CT_UI_SMOKE"))
    {
        appendLog("S7 Fly is unavailable with the stored positioning profile.");
        return;
    }
    if (!requestedTimeSeriesMode && std::any_of(motorAxes_.cbegin(), motorAxes_.cend(),
        [](const auto& axis) { return axis.active; }))
    {
        appendLog("S7: wait for all motors to stop before CT.");
        return;
    }
    if (!requestedTimeSeriesMode && motorConnected_ && !qEnvironmentVariableIsSet("CT_UI_SMOKE")
        && (!motorArmed_ || !motorAxes_["R"].profileOk || !motorAxes_["Y"].profileOk
            || !motorAxes_["R"].hasPosition || !motorAxes_["Y"].hasPosition))
    {
        appendLog("S7: enable motion after checking R/Y readbacks and RTB0.");
        return;
    }
    if (!requestedTimeSeriesMode && !motorConnected_)
    {
        appendLog(QStringLiteral("CT acquisition failed: Kohzu is not connected."));
        return;
    }
    const QString savePath = ctSavePathEdit_->text().trimmed();
    if (savePath.isEmpty())
    {
        appendLog(QStringLiteral("CT acquisition failed: Save Path is empty."));
        return;
    }
    if (directoryHasAnyEntries(savePath))
    {
        appendLog(QStringLiteral("CT acquisition failed: Save Path must be empty or absent to avoid overwriting existing CT data: %1").arg(savePath));
        return;
    }
    if (!requestedTimeSeriesMode)
    {
        const QString defaultReconDir = QDir(savePath).filePath(kCtDefaultReconDirName);
        if (QFileInfo::exists(defaultReconDir) && directoryHasAnyEntries(defaultReconDir))
        {
            appendLog(QStringLiteral("CT acquisition failed: default Recon directory already exists and is not empty; choose a new sample directory or clear Recon: %1")
                .arg(defaultReconDir));
            return;
        }
    }
    QDir().mkpath(savePath);
    if (!requestedTimeSeriesMode && !mosaicRunning_)
    {
        QDir().mkpath(QDir(savePath).filePath(kCtDefaultReconDirName));
    }
    if (!QFileInfo(savePath).isDir())
    {
        appendLog(QStringLiteral("CT acquisition failed: Save Path is unavailable."));
        return;
    }
    if (!requestedTimeSeriesMode && (!motorAxes_.contains(QStringLiteral("R")) || !motorAxes_.contains(QStringLiteral("Y"))))
    {
        appendLog(QStringLiteral("CT acquisition failed: R/Y axes are unavailable."));
        return;
    }
    updateCtFlyDerivedParams();

    // The derived Fly speed is constrained by the configured R-axis top
    // speed.  updateCtFlyDerivedParams() already exposes this as a red
    // validation warning, but the acquisition path must enforce it before
    // arming DCAM or sending WTB/APS.  Otherwise short exposures or very
    // small projection counts can produce multi-megapulse/s tables that the
    // ARIES controller rejects with WTB 607.
    if (requestedFlyMode)
    {
        const auto rIt = motorAxes_.constFind(QStringLiteral("R"));
        const double configuredTopSpeed = rIt != motorAxes_.constEnd() && rIt->speedSpin
            ? rIt->speedSpin->value()
            : 0.0;
        if (rIt == motorAxes_.constEnd() || configuredTopSpeed <= 0.0)
        {
            appendLog(QStringLiteral("CT acquisition failed: R Top Speed/s is not configured."));
            return;
        }
        if (ctFlyDerivedSpeedDegPerSec_ > configuredTopSpeed * (1.0 + 1e-9))
        {
            appendLog(QStringLiteral("CT acquisition failed: derived Fly speed %1 deg/s exceeds R Top Speed/s %2 deg/s; WTB was not sent.")
                .arg(ctFlyDerivedSpeedDegPerSec_, 0, 'f', 6)
                .arg(configuredTopSpeed, 0, 'f', 6));
            return;
        }
    }

    const MotorAxisUi* rAxis = requestedTimeSeriesMode ? nullptr : &motorAxes_[QStringLiteral("R")];
    const MotorAxisUi* yAxis = requestedTimeSeriesMode ? nullptr : &motorAxes_[QStringLiteral("Y")];
    ctSettings_ = {};
    ctSettings_.mode = requestedTimeSeriesMode
        ? CtAcquisitionMode::TimeSeries2D
        : (requestedFlyMode
        ? CtAcquisitionMode::FlyScan
        : CtAcquisitionMode::StepAndShoot);
    ctSettings_.savePath = savePath;
    ctSettings_.beginningAngleDeg = ctBeginningAngleSpin_->value();
    ctSettings_.logicalBeginningAngleDeg = ctSettings_.beginningAngleDeg;
    ctSettings_.reverseAngle = mosaicFormalMode_ && mosaicFormalTileReverse_;
    if (ctSettings_.reverseAngle)
        ctSettings_.beginningAngleDeg += 180.0;
    ctSettings_.projectionCount = ctProjectionNumSpin_->value();
    ctSettings_.flatGap = requestedFlyMode ? 0 : ctStepFlatGapSpin_->value();
    ctSettings_.flatMoveDistanceUm = requestedFlyMode ? ctFlyFlatMoveSpin_->value() : ctStepFlatMoveSpin_->value();
    ctSettings_.flatCount = requestedFlyMode ? ctFlyFlatNumSpin_->value() : ctStepFlatNumSpin_->value();
    if (mosaicRunning_) {
        ctSettings_.flatGap = requestedFlyMode ? 0 : mosaicSnapshot_.ctAcquisitionUi.stepFlatGap;
        ctSettings_.flatMoveDistanceUm = mosaicSnapshot_.ctAcquisitionUi.stepFlatMoveUm;
        ctSettings_.flatCount = mosaicSnapshot_.ctAcquisitionUi.stepFlatNum;
    }
    ctSettings_.flySpeedDegPerSec = std::max(1e-6, ctFlyDerivedSpeedDegPerSec_);
    ctSettings_.flyLeadAngleDeg = std::max(0.0, ctFlyDerivedLeadAngleDeg_);
    ctSettings_.flyFrameIntervalMs = ctFlyDerivedFrameIntervalMs_;
    ctSettings_.flyScanTimeS = ctFlyDerivedScanTimeS_;
    ctSettings_.timeSeriesRawFrameStride = ctTimeSeriesRawFrameStrideSpin_
        ? ctTimeSeriesRawFrameStrideSpin_->value()
        : 1;
    ctSettings_.timeSeriesFrameIntervalMs = ctTimeSeriesActualIntervalMs_;
    if (requestedFlyMode || requestedTimeSeriesMode)
    {
        ctSettings_.rawFramePeriodMs = timingCalibrationResult_.analysis.fittedPeriodMs;
        ctSettings_.rawFrameRateFps = timingCalibrationResult_.analysis.rawFrameRateFps;
        ctSettings_.rawFrameStride = requestedFlyMode ? ctFlyRawFrameStride_ : ctTimeSeriesRawFrameStride_;
        ctSettings_.timingSource = timingCalibrationResult_.timingSource;
        ctSettings_.camera.calibratedReadout = timingCalibrationResult_.readout;
        ctSettings_.camera.calibratedExposureMs = timingCalibrationResult_.exposureMs;
    }
    ctSettings_.autoCor = !requestedTimeSeriesMode;
    if (ctSettings_.mode == CtAcquisitionMode::FlyScan)
    {
        ctSettings_.flatGap = 0;
    }
    if (ctSettings_.mode == CtAcquisitionMode::TimeSeries2D)
    {
        ctSettings_.flatGap = 0;
        ctSettings_.flatMoveDistanceUm = 0.0;
        ctSettings_.flatCount = 0;
    }
    ctSettings_.padding = kCtFilePadding;
    ctSettings_.tomoPrefix = kCtTomoPrefix;
    ctSettings_.flatPrefix = kCtFlatPrefix;
    ctSettings_.timeSeriesPrefix = QStringLiteral("Frame_");
    ctSettings_.extension = kCtFileExtension;
    ctSettings_.tiffThreads = ctTiffThreadsSpin_->value();
    ctSettings_.camera.frameCount = 1;
    ctSettings_.camera.exposureValue = cameraExposureSpin_->value();
    ctSettings_.camera.exposureUnit = cameraExposureUnitFromText(cameraExposureUnitCombo_->currentText());
    ctSettings_.camera.roiX = cameraRoiXSpin_->value();
    ctSettings_.camera.roiY = cameraRoiYSpin_->value();
    ctSettings_.camera.roiWidth = cameraRoiWidthSpin_->value();
    ctSettings_.camera.roiHeight = cameraRoiHeightSpin_->value();
    ctSettings_.camera.queueCapacity = 1;
    ctSettings_.camera.framePoolCapacity = requestedTimeSeriesMode
        ? timeSeriesPoolCapacity(ctSettings_.projectionCount)
        : kCtFramePoolCapacity;
    ctSettings_.camera.ringFrameCount = 192;
    ctSettings_.camera.baselineRawFramePeriodMs = ctSettings_.rawFramePeriodMs;
    ctSettings_.camera.saveRaw = false;
    ctSettings_.camera.previewOnly = false;
    ctSettings_.camera.enqueueFrames = false;
    ctSettings_.camera.outputDir = savePath;
    ctSettings_.camera.previewIntervalMs = 0;
    if (ctSettings_.mode == CtAcquisitionMode::TimeSeries2D)
    {
        ctSettings_.camera.frameCount = std::max(1, ctSettings_.projectionCount);
    }
    ctSettings_.camera.frameIntervalMs = 0.0;
    ctSettings_.camera.firstKeepDelayMs = ctSettings_.mode == CtAcquisitionMode::FlyScan
        ? ctFlyFirstKeepDelayMs_
        : 0.0;
    ctSettings_.camera.rawFrameStride = std::max(1, ctSettings_.rawFrameStride);
    ctSettings_.camera.waitForFrameGate = ctSettings_.mode == CtAcquisitionMode::FlyScan;
    ctSettings_.camera.allowFrameIntervalDecimation = false;
    if (ctSettings_.mode == CtAcquisitionMode::FlyScan)
    {
        if (ctSettings_.flySpeedDegPerSec <= 0.0 || ctSettings_.flyScanTimeS <= 0.0
            || ctSettings_.flyFrameIntervalMs <= 0.0 || ctSettings_.rawFrameStride <= 0)
        {
            appendLog(QStringLiteral("CT acquisition failed: FlyScan timing plan is invalid. Run Timing calibration again."));
            return;
        }
    }
    if (ctSettings_.mode == CtAcquisitionMode::TimeSeries2D)
    {
        if (ctSettings_.projectionCount <= 0)
        {
            appendLog(QStringLiteral("2D acquisition failed: Projection Num must be positive."));
            return;
        }
        if (ctSettings_.timeSeriesFrameIntervalMs <= 0.0 || ctSettings_.rawFrameStride <= 0)
        {
            appendLog(QStringLiteral("2D acquisition failed: integer-stride timing plan is invalid. Run Timing calibration again."));
            return;
        }
    }
    ctSettings_.reconConfig = mosaicFormalMode_ ? mosaicSnapshot_ : configFromUi();
    if (mosaicRunning_) ctSettings_.reconConfig.io.saveDepth = SaveDepth::Bit32;
    if (mosaicRunning_)
    {
        ctSettings_.reconConfig.preprocess.edgeExtendPx = 256;
        ctSettings_.reconConfig.preprocess.taperWidth = 0;
        ctSettings_.reconConfig.stripe.enable = false;
    }
    if (ctSettings_.reconConfig.io.reconMethod == ReconMethod::RealTimeFBP)
    {
        ctSettings_.reconConfig.io.reconMethod = ReconMethod::OfflineFBP;
    }
    ctSettings_.reconConfig.geometry.corAuto = ctSettings_.mode != CtAcquisitionMode::TimeSeries2D;
    ctSettings_.reconConfig.geometry.corShift = 0.0f;
    ctSettings_.reconConfig.io.watchDir = savePath;
    ctSettings_.reconConfig.io.saveDir = QDir(savePath).filePath(kCtDefaultReconDirName);
    ctSettings_.reconConfig.io.tomoPrefix = ctSettings_.tomoPrefix;
    ctSettings_.reconConfig.io.flatPrefix = ctSettings_.flatPrefix;
    ctSettings_.reconConfig.io.inputPadding = ctSettings_.padding;
    ctSettings_.reconConfig.io.inputExt = ctSettings_.extension;
    ctSettings_.reconConfig.io.filePattern0 = numberedPath(QString(), ctSettings_.tomoPrefix,
        ctSettings_.padding, kCtFirstFileIndex, ctSettings_.extension);
    ctSettings_.reconConfig.io.filePattern180 = kCtCor180FileName;
    ctSettings_.reconConfig.geometry.totalAngles = ctSettings_.projectionCount;
    ctSettings_.reconConfig.geometry.volW = ctSettings_.camera.roiWidth;
    ctSettings_.reconConfig.geometry.volH = ctSettings_.camera.roiHeight;
    ctSettings_.reconConfig.geometry.angleOffsetDeg = static_cast<float>(ctSettings_.logicalBeginningAngleDeg);
    if (mosaicFormalMode_)
    {
        ctSettings_.reconConfig.geometry.corAuto = true;
        ctSettings_.reconConfig.io.saveDepth = SaveDepth::Bit32;
        ctSettings_.reconConfig.io.correctionMode = ctSettings_.flatCount ? CorrectionMode::Flat : CorrectionMode::None;
        ctSettings_.reconConfig.preprocess.edgeExtendPx = 256;
        ctSettings_.reconConfig.preprocess.taperWidth = 0;
    }
    if (rAxis && yAxis)
    {
        ctSettings_.rAxis = rAxis->axis;
        ctSettings_.yAxis = yAxis->axis;
        ctSettings_.rPulsePerDeg = rAxis->pulsePerUnit;
        ctSettings_.yPulsePerUm = yAxis->pulsePerUnit;

        const double direction = ctSettings_.reverseAngle ? -1.0 : 1.0;
        const double startCheckAngle = ctSettings_.mode == CtAcquisitionMode::FlyScan
            ? ctSettings_.beginningAngleDeg - direction * ctSettings_.flyLeadAngleDeg
            : ctSettings_.beginningAngleDeg;
        const double endAngle = ctSettings_.mode == CtAcquisitionMode::FlyScan
            ? ctSettings_.beginningAngleDeg + direction * (180.0 + ctSettings_.flyLeadAngleDeg)
            : ctSettings_.beginningAngleDeg + direction * 180.0;
        if (startCheckAngle < rAxis->softMin || startCheckAngle > rAxis->softMax
            || endAngle < rAxis->softMin || endAngle > rAxis->softMax)
        {
            appendLog(QStringLiteral("CT acquisition failed: R range %1..%2 %3 exceeds soft limit [%4, %5].")
                .arg(startCheckAngle, 0, 'f', 4)
                .arg(endAngle, 0, 'f', 4)
                .arg(rAxis->unit)
                .arg(rAxis->softMin, 0, 'f', 4)
                .arg(rAxis->softMax, 0, 'f', 4));
            return;
        }
        const double yFlatTarget = yAxis->currentValue + ctSettings_.flatMoveDistanceUm;
        if (ctSettings_.flatCount > 0 && (yFlatTarget < yAxis->softMin || yFlatTarget > yAxis->softMax))
        {
            appendLog(QStringLiteral("CT acquisition failed: flat Y target %1 %2 exceeds soft limit [%3, %4].")
                .arg(yFlatTarget, 0, 'f', 4)
                .arg(yAxis->unit)
                .arg(yAxis->softMin, 0, 'f', 4)
                .arg(yAxis->softMax, 0, 'f', 4));
            return;
        }
    }

    ctRestoreLiveAfterFinish_ = cameraLiveRunning_;
    if (cameraLiveRunning_)
    {
        appendLog(QStringLiteral("ORCA Live is running; closing it before CT acquisition and will restore it afterwards."));
        stopCameraLivePreview(false);
    }

    ctManifestPath_ = QDir(savePath).filePath(QStringLiteral("scan_manifest.json"));
    ctFlatGroups_.clear();
    ctFlyFrames_.clear();
    ctCor180Frame_ = {};
    ctTimeSeriesFrames_.clear();
    ctProjectionIndex_ = 0;
    ctFlatIndex_ = 0;
    actualCtImageWidth_ = 0;
    actualCtImageHeight_ = 0;
    actualCtImageSizeKnown_ = false;
    ctFlatFramesRemaining_ = 0;
    ctFlatAfterProjectionCount_ = 0;
    ctLastFlatAfterProjectionCount_ = -1;
    ctCurrentAngleDeg_ = ctSettings_.beginningAngleDeg;
    ctYIsOutForFlat_ = false;
    ctFinalFlatDone_ = false;
    ctStopRequested_ = false;
    ctWaitingForFrame_ = false;
    ctWaitingForCaptureFinish_ = false;
    ctWaitingForMotor_ = false;
    ctPendingFrameIsFlat_ = false;
    ctPendingFrameKind_ = CtFrameKind::Tomo;
    ctPendingFrameBatchRemaining_ = 0;
    ctProjectionNeedsMove_ = false;
    ctReverseFirstProjectionPending_ = ctSettings_.reverseAngle;
    ctCorReferencePending_ = false;
    ctCorReferenceCaptured_ = false;
    ctFlyScanRequested_ = false;
    ctFlyScanCapturing_ = false;
    ctFlyScanMoveDone_ = false;
    ctFlyRestartingPreparedAfterScan_ = false;
    ctTimeSeriesCapturing_ = false;
    ctContinuousStartPending_ = false;
    ctContinuousCaptureActive_ = false;
    ctContinuousIntervalStrategy_.clear();
    ctContinuousIntervalFallbackReason_.clear();
    ctContinuousTimingStats_ = {};
    ctContinuousTimingDriftLevel_ = 0;
    ctPvcamRingEstimatedUnread_ = 0;
    ctPvcamRingCapacity_ = 0;
    ctPvcamRingPeakEstimatedUnread_ = 0;
    ctPvcamRingLastUiUpdateMs_ = 0;
    if (ctPvcamRingLabel_)
    {
        ctPvcamRingLabel_->setText(QStringLiteral("Inactive"));
    }
    ctPendingFinishErrorMessage_.clear();
    ctFlyFlatStage_ = 0;
    ctFlyContinuousFramesReceived_ = 0;
    ctFlyRawFramePlan_ = 0;
    ctFlyDerivedScanTimeS_ = ctSettings_.flyScanTimeS;
    ctFlyDerivedFrameIntervalMs_ = ctSettings_.flyFrameIntervalMs;
    ctFlyScanStartedMs_ = 0;
    ctFlyScanFinishedMs_ = 0;
    ctPendingMotorAction_.clear();
    ctAcquisitionStartedMs_ = QDateTime::currentMSecsSinceEpoch();
    ctFirstFrameRequestedMs_ = 0;
    ctLastFrameEnqueuedMs_ = 0;
    ctWriterFinishRequestedMs_ = 0;
    ctPreparedStartedMs_ = 0;
    ctPreparedReadyMs_ = 0;
    ctCurrentFrameBatchStartedMs_ = 0;
    ctCurrentMotorMoveStartedMs_ = 0;
    ctPreparedSetupMs_ = 0;
    ctMotorMoveMs_ = 0;
    ctRMoveMs_ = 0;
    ctYMoveMs_ = 0;
    ctFrameCaptureMs_ = 0;
    ctFrameEnqueueMs_ = 0;
    ctWriterDrainMs_ = 0;
    ctCompletedMs_ = 0;
    ctMotorMoveCount_ = 0;
    ctRMoveCount_ = 0;
    ctYMoveCount_ = 0;
    ctFrameBatchCount_ = 0;
    ctFrameSavedCount_ = 0;
    ctContinuousRawFrames_ = 0;
    ctContinuousDiscardedFrames_ = 0;
    ctContinuousDeviceDroppedFrames_ = 0;
    ctFramePoolInUse_ = 0;
    ctFramePoolPeak_ = 0;
    ctMotorSpeedTablesReady_ = false;
    ctMotorSpeedSetupStage_ = 0;
    ctIdlePollingPausedForCt_ = false;
    ctEstimatedTotalFrames_ = estimateCtTotalFrames();
    ctEstimatedTotalSeconds_ = estimateCtAcquisitionSeconds(ctEstimatedTotalFrames_);
    ctRunning_ = true;
    updateMotorUiEnabled();
    writeCtRecoveryState(QStringLiteral("RUNNING"), QStringLiteral("%1 acquisition started.")
        .arg(ctSettings_.mode == CtAcquisitionMode::FlyScan ? QStringLiteral("FlyScan") : QStringLiteral("StepAndShoot")));

    ctStartButton_->setEnabled(false);
    ctStopButton_->setEnabled(true);
    ctStatusLabel_->setText(QStringLiteral("Running"));
    ctStatusLabel_->setStyleSheet(QString());
    updateContinuousTimingUi();
    if (ctProgressTimer_)
    {
        ctProgressTimer_->start();
    }
    updateCtProgressUi();
    cameraSnapButton_->setEnabled(false);
    cameraLiveButton_->setEnabled(false);
    cameraApplyRoiButton_->setEnabled(false);
    cameraResetRoiButton_->setEnabled(false);
    cameraExposureSpin_->setEnabled(false);
    cameraExposureUnitCombo_->setEnabled(false);
    cameraRoiXSpin_->setEnabled(false);
    cameraRoiYSpin_->setEnabled(false);
    cameraRoiWidthSpin_->setEnabled(false);
    cameraRoiHeightSpin_->setEnabled(false);
    ctBeginningAngleSpin_->setEnabled(false);
    if (ctModeTabs_) { ctModeTabs_->setEnabled(false); }
    ctSavePathEdit_->setEnabled(false);
    ctProjectionNumSpin_->setEnabled(false);
    ctStepFlatGapSpin_->setEnabled(false);
    ctStepFlatMoveSpin_->setEnabled(false);
    ctStepFlatNumSpin_->setEnabled(false);
    ctFlyFlatMoveSpin_->setEnabled(false);
    ctFlyFlatNumSpin_->setEnabled(false);
    ctTiffThreadsSpin_->setEnabled(false);
    if (ctFlyAllowedBlurSpin_) { ctFlyAllowedBlurSpin_->setEnabled(false); }
    if (ctTimeSeriesRawFrameStrideSpin_) { ctTimeSeriesRawFrameStrideSpin_->setEnabled(false); }
    currentCameraPreviewWindow_ = {};
    cameraPreviewAutoWindow_ = true;
    cameraPreviewFrameCount_ = 0;
    lastCameraPreviewRenderMs_ = 0;

    // A continuous frame stays leased while it waits in the TIFF queue and
    // while a writer thread is writing it. Keep one slot free for the camera
    // thread itself, otherwise a full writer queue can exhaust the frame pool
    // before the next ring frame has been copied and unlocked.
    const int requestedWriterThreads = std::max(1, ctSettings_.tiffThreads);
    ctWriterThreads_ = std::min(requestedWriterThreads, kAcquisitionWriterThreadLimit);
    if (ctWriterThreads_ != requestedWriterThreads)
    {
        appendLog(QStringLiteral("Acquisition limits TIFF writers to %1 threads (requested %2).")
            .arg(ctWriterThreads_)
            .arg(requestedWriterThreads));
    }
    const int activeFramePoolCapacity = ctSettings_.camera.framePoolCapacity;
    const int maxQueued = std::max(1, activeFramePoolCapacity - ctWriterThreads_ - 2);
    ctWriterQueueCapacity_ = maxQueued;
    ctWriterFrameBytes_ = static_cast<qint64>(std::max(1, ctSettings_.camera.roiWidth))
        * static_cast<qint64>(std::max(1, ctSettings_.camera.roiHeight)) * static_cast<qint64>(2);
    ctWriterStartedMs_ = QDateTime::currentMSecsSinceEpoch();
    const double capacityGiB = (static_cast<double>(ctWriterQueueCapacity_) * static_cast<double>(ctWriterFrameBytes_))
        / (1024.0 * 1024.0 * 1024.0);
    if (ctWriterLabel_)
    {
        ctWriterLabel_->setText(QStringLiteral("%1 threads, 0.0 MiB/s, saved 0").arg(ctWriterThreads_));
    }
    if (ctBufferLabel_)
    {
        ctBufferLabel_->setText(QStringLiteral("0 / %1 frame pool slots, 0.0 / %2 GiB")
            .arg(activeFramePoolCapacity)
            .arg(capacityGiB, 0, 'f', 1));
    }
    // The first DCAM frame can arrive as soon as continuous capture starts.
    // Start the writer before arming the camera so the direct router never
    // observes a writer that is not yet accepting frames.
    mosaicBeamReport_={};
    mosaicWriterPending_=mosaicFormalMode_;
    const BeamScan beam{ctSettings_.savePath,ctSettings_.projectionCount,ctSettings_.reverseAngle,
                        ctSettings_.logicalBeginningAngleDeg,mosaicFormalRecord_.value("LAST_GOOD_FLAT_P99").toDouble()};
    QMetaObject::invokeMethod(ctWriter_, [writer = ctWriter_, threads = ctWriterThreads_, maxQueued,
                                         monitored=mosaicFormalMode_,beam]() {
        writer->configure(threads, maxQueued);
        if (monitored) writer->startMonitored(beam);
        else writer->start();
    }, Qt::BlockingQueuedConnection);

    if (ctContinuousRouter_ && cameraWorker_)
    {
        if (ctSettings_.mode == CtAcquisitionMode::FlyScan
            || ctSettings_.mode == CtAcquisitionMode::TimeSeries2D)
        {
            ContinuousFrameRouteSettings routeSettings;
            routeSettings.savePath = ctSettings_.savePath;
            routeSettings.tomoPrefix = ctSettings_.tomoPrefix;
            routeSettings.timeSeriesPrefix = ctSettings_.timeSeriesPrefix;
            routeSettings.alignment180Path = QDir(ctSettings_.savePath).filePath(ctSettings_.reconConfig.io.filePattern180);
            routeSettings.extension = ctSettings_.extension;
            routeSettings.padding = ctSettings_.padding;
            routeSettings.projectionCount = ctSettings_.projectionCount;
            routeSettings.flyScan = ctSettings_.mode == CtAcquisitionMode::FlyScan;
            routeSettings.autoCor = ctSettings_.autoCor;
            routeSettings.reverseAngle = ctSettings_.reverseAngle;
            routeSettings.previewEnabled = qEnvironmentVariableIntValue("CT_SMOKE_DISABLE_CONTINUOUS_PREVIEW") != 1;
            routeSettings.previewIntervalMs = 50;
            ctContinuousRouter_->configure(routeSettings, ctWriter_);
            ctContinuousRouter_->start();
            // The actual base is captured immediately before the continuous
            // camera starts. Fly may save start flats after this router setup.
            ctContinuousFrameBaseCount_ = 0;
            cameraWorker_->setContinuousFrameSink(ctContinuousRouter_);
            appendLog(routeSettings.previewEnabled
                ? QStringLiteral("Continuous frame router enabled: direct writer path, latest preview every 50 ms.")
                : QStringLiteral("Continuous frame router enabled: direct writer path, preview disabled for smoke diagnosis."));
        }
        else
        {
            cameraWorker_->setContinuousFrameSink(nullptr);
            ctContinuousRouter_->stopPreview();
        }
    }

    const QString modeLabel = ctSettings_.mode == CtAcquisitionMode::FlyScan
        ? QStringLiteral("FlyScan")
        : (ctSettings_.mode == CtAcquisitionMode::TimeSeries2D ? QStringLiteral("TimeSeries2D") : QStringLiteral("StepAndShoot"));
    appendLog(QStringLiteral("CT acquisition started: mode=%1, frames=%2, begin=%3 deg, step=%4 deg, flats gap=%5 num=%6, auto COR=%7.")
        .arg(modeLabel)
        .arg(ctSettings_.projectionCount)
        .arg(ctSettings_.beginningAngleDeg, 0, 'f', 4)
        .arg(180.0 / std::max(1, ctSettings_.projectionCount), 0, 'f', 6)
        .arg(ctSettings_.flatGap)
        .arg(ctSettings_.flatCount)
        .arg(ctSettings_.autoCor ? QStringLiteral("on") : QStringLiteral("off")));
    appendLog(QStringLiteral("CT frame pool: capacity=%1 slots, frame=%2 MiB, total=%3 GiB; writer queue capacity=%4 frames.")
        .arg(activeFramePoolCapacity)
        .arg(static_cast<double>(ctWriterFrameBytes_) / (1024.0 * 1024.0), 0, 'f', 2)
        .arg(static_cast<double>(activeFramePoolCapacity) * static_cast<double>(ctWriterFrameBytes_)
            / (1024.0 * 1024.0 * 1024.0), 0, 'f', 1)
        .arg(ctWriterQueueCapacity_));
    appendLog(QStringLiteral("CT estimate: frames=%1, total=%2.")
        .arg(ctEstimatedTotalFrames_)
        .arg(formatDurationSeconds(ctEstimatedTotalSeconds_)));
    writeCtManifest(false, QStringLiteral("CT acquisition running."));
    if (ctSettings_.mode == CtAcquisitionMode::TimeSeries2D)
    {
        startCtTimeSeriesCapture();
    }
    else
    {
        startCtMotorSpeedTableSetup();
    }
    const int smokeStopAfterMs = qEnvironmentVariableIntValue("CT_SMOKE_STOP_AFTER_MS");
    if (qEnvironmentVariableIntValue("CT_SMOKE_AUTOSTART") == 1 && smokeStopAfterMs > 0)
    {
        appendLog(QStringLiteral("CT smoke will request Stop after %1 ms.").arg(smokeStopAfterMs));
        QTimer::singleShot(smokeStopAfterMs, this, [this]() {
            if (ctRunning_)
            {
                appendLog(QStringLiteral("CT smoke requesting Stop now."));
                stopCtAcquisition();
            }
        });
    }
}

void MainWindow::stopCtAcquisition()
{
    if (mosaicRunning_ && !ctRunning_) { abortMosaic(QStringLiteral("Mosaic stopped by user.")); return; }

    if (!ctRunning_ || ctStopRequested_)
    {
        return;
    }
    ctStopRequested_ = true;
    writeCtRecoveryState(QStringLiteral("STOPPING"), ctPendingFinishErrorMessage_.isEmpty()
        ? QStringLiteral("User requested CT stop; hardware shutdown in progress.") : ctPendingFinishErrorMessage_);
    ctRestoreLiveAfterFinish_ = false;
    ++liveRestoreGeneration_;
    appendLog(QStringLiteral("Stopping CT acquisition."));
    if (ctReplayRunning_)
    {
        if (ctReplayWorker_)
        {
            QMetaObject::invokeMethod(ctReplayWorker_, "stopReplay", Qt::QueuedConnection);
        }
        if (ctWriter_)
        {
            QMetaObject::invokeMethod(ctWriter_, "stop", Qt::QueuedConnection);
        }
        ctReplayJobQueue_.clear();
        ctReplayTargetQueue_.clear();
        ctReplayOutputQueue_.clear();
        finishCtAcquisition(false, QStringLiteral("Internal CT replay stopped by user."));
        return;
    }
    if (cameraWorker_)
    {
        QMetaObject::invokeMethod(cameraWorker_, "stopCapture", Qt::DirectConnection);
        QMetaObject::invokeMethod(cameraWorker_, "endPreparedCapture", Qt::QueuedConnection);
    }
    if (kohzuController_ && ctSettings_.mode != CtAcquisitionMode::TimeSeries2D)
    {
        ctHardwareStopPending_ = true;
        QMetaObject::invokeMethod(kohzuController_, "stopAllAxes", Qt::QueuedConnection);
    }
    if (ctWriter_ && ctWriterFinishRequestedMs_<=0)
    {
        ctWriterFinishRequestedMs_ = QDateTime::currentMSecsSinceEpoch();
        QMetaObject::invokeMethod(ctWriter_, "finish", Qt::QueuedConnection);
    }
}

void MainWindow::maybeStartCtSmokeAutostart()
{
    writeStartupTrace(QStringLiteral("maybeStartCtSmokeAutostart enter"));
    if (qEnvironmentVariableIntValue("CT_SMOKE_AUTOSTART") != 1)
    {
        writeStartupTrace(QStringLiteral("maybeStartCtSmokeAutostart disabled"));
        return;
    }
    if (ctRunning_ || controller_.isBusy() || ctSmokeAcquisitionStarted_ || ctSmokeWaitingForTiming_)
    {
        writeStartupTrace(QStringLiteral("maybeStartCtSmokeAutostart deferred: busy"));
        return;
    }

    const QString smokeMode = qEnvironmentVariable("CT_SMOKE_MODE", QStringLiteral("step")).trimmed().toLower();
    const bool stepMode = smokeMode == QStringLiteral("step");
    const bool timingMode = smokeMode == QStringLiteral("timing");
    const bool flyMode = smokeMode == QStringLiteral("fly");
    const bool timeSeriesMode = smokeMode == QStringLiteral("2d") || smokeMode == QStringLiteral("timeseries2d");
    if (!stepMode && !timingMode && !flyMode && !timeSeriesMode)
    {
        appendLog(QStringLiteral("CT smoke autostart failed: unsupported CT_SMOKE_MODE '%1'. Use step, timing, fly, or 2d.")
            .arg(smokeMode));
        return;
    }

    const bool needsMotor = stepMode || flyMode;
    const bool axesReady = motorAxes_.contains(QStringLiteral("R"))
        && motorAxes_.contains(QStringLiteral("Y"))
        && motorAxes_[QStringLiteral("R")].hasPosition
        && motorAxes_[QStringLiteral("Y")].hasPosition;
    const bool hardwareReady = cameraWorker_ && (!needsMotor || (motorConnected_ && axesReady));
    if (!hardwareReady && ctSmokeAutostartAttempts_ < 60)
    {
        ++ctSmokeAutostartAttempts_;
        if ((ctSmokeAutostartAttempts_ % 5) == 1)
        {
            appendLog(QStringLiteral("CT smoke autostart waiting: mode=%1, cameraWorker=%2, motorConnected=%3, axesReady=%4.")
                .arg(smokeMode)
                .arg(cameraWorker_ ? QStringLiteral("true") : QStringLiteral("false"))
                .arg(motorConnected_ ? QStringLiteral("true") : QStringLiteral("false"))
                .arg(axesReady ? QStringLiteral("true") : QStringLiteral("false")));
        }
        QTimer::singleShot(1000, this, &MainWindow::maybeStartCtSmokeAutostart);
        return;
    }
    if (!hardwareReady)
    {
        appendLog(QStringLiteral("CT smoke autostart failed: hardware did not become ready."));
        return;
    }

    if (ctSmokeParametersApplied_)
    {
        return;
    }
    ctSmokeParametersApplied_ = true;

    const QString defaultSmokeRoot = QDir(QStringLiteral("F:/")).filePath(
        QStringLiteral("ct_smoke_%1_%2")
            .arg(smokeMode)
            .arg(QDateTime::currentDateTime().toString(QStringLiteral("yyyyMMdd_HHmmss_zzz"))));
    const QString savePath = qEnvironmentVariable("CT_SMOKE_SAVE_PATH", defaultSmokeRoot);
    writeStartupTrace(QStringLiteral("CT smoke save path len=%1 native=%2")
        .arg(savePath.size())
        .arg(QDir::fromNativeSeparators(savePath)));

    cameraRoiXSpin_->setValue(qEnvironmentVariableIntValue("CT_SMOKE_ROI_X"));
    cameraRoiYSpin_->setValue(qEnvironmentVariableIntValue("CT_SMOKE_ROI_Y"));
    cameraRoiWidthSpin_->setValue(std::max(1, qEnvironmentVariableIntValue("CT_SMOKE_ROI_W") > 0
            ? qEnvironmentVariableIntValue("CT_SMOKE_ROI_W")
            : 512));
    cameraRoiHeightSpin_->setValue(std::max(1, qEnvironmentVariableIntValue("CT_SMOKE_ROI_H") > 0
            ? qEnvironmentVariableIntValue("CT_SMOKE_ROI_H")
            : 512));
    cameraExposureSpin_->setValue(qEnvironmentVariable("CT_SMOKE_EXPOSURE_MS").isEmpty()
            ? 10.0
            : qEnvironmentVariable("CT_SMOKE_EXPOSURE_MS").toDouble());
    cameraExposureUnitCombo_->setCurrentText(QStringLiteral("ms"));
    ctSmokeTargetTab_ = stepMode ? kCtTabStep
        : (timingMode ? kCtTabTiming : (flyMode ? kCtTabFly : kCtTabTimeSeries));
    if (ctModeTabs_) { ctModeTabs_->setCurrentIndex(stepMode ? kCtTabStep : kCtTabTiming); }

    ctSavePathEdit_->setText(savePath);
    ctBeginningAngleSpin_->setValue(qEnvironmentVariable("CT_SMOKE_BEGIN_ANGLE").isEmpty()
            ? -180.0
            : qEnvironmentVariable("CT_SMOKE_BEGIN_ANGLE").toDouble());
    ctProjectionNumSpin_->setValue(qEnvironmentVariableIntValue("CT_SMOKE_PROJECTIONS") > 0
            ? qEnvironmentVariableIntValue("CT_SMOKE_PROJECTIONS")
            : 5);
    ctStepFlatGapSpin_->setValue(qEnvironmentVariableIntValue("CT_SMOKE_FLAT_GAP") > 0
            ? qEnvironmentVariableIntValue("CT_SMOKE_FLAT_GAP")
            : 2);
    ctStepFlatMoveSpin_->setValue(qEnvironmentVariable("CT_SMOKE_FLAT_MOVE_UM").isEmpty()
            ? (flyMode ? 10000.0 : 10.0)
            : qEnvironmentVariable("CT_SMOKE_FLAT_MOVE_UM").toDouble());
    ctStepFlatNumSpin_->setValue(qEnvironmentVariableIntValue("CT_SMOKE_FLAT_NUM") > 0
            ? qEnvironmentVariableIntValue("CT_SMOKE_FLAT_NUM")
            : (flyMode ? 2 : 1));
    ctTiffThreadsSpin_->setValue(qEnvironmentVariableIntValue("CT_SMOKE_TIFF_THREADS") > 0
            ? qEnvironmentVariableIntValue("CT_SMOKE_TIFF_THREADS")
            : 4);
    if (ctFlyAllowedBlurSpin_ && !qEnvironmentVariable("CT_SMOKE_FLY_BLUR_PX").isEmpty())
    {
        ctFlyAllowedBlurSpin_->setValue(qEnvironmentVariable("CT_SMOKE_FLY_BLUR_PX").toDouble());
    }
    if (ctTimeSeriesRawFrameStrideSpin_ && !qEnvironmentVariable("CT_SMOKE_2D_RAW_STRIDE").isEmpty())
    {
        ctTimeSeriesRawFrameStrideSpin_->setValue(std::max(1, qEnvironmentVariableIntValue("CT_SMOKE_2D_RAW_STRIDE")));
    }
    updateCtFlyDerivedParams();
    updateCtTimeSeriesDerivedParams();

    correctionModeCombo_->setCurrentText(toString(CorrectionMode::Flat));
    reconMethodCombo_->setCurrentText(toString(ReconMethod::OfflineFBP));
    batchSpin_->setValue(4);
    zChunkSpin_->setValue(16);
    tiffThreadsSpin_->setValue(4);

    appendLog(QStringLiteral("CT smoke autostart: mode=%1, path=%2, ROI=%3x%4, exposure=%5 ms, frames=%6, flatGap=%7, flatMove=%8 um.")
        .arg(smokeMode)
        .arg(savePath)
        .arg(cameraRoiWidthSpin_->value())
        .arg(cameraRoiHeightSpin_->value())
        .arg(cameraExposureSpin_->value(), 0, 'f', 4)
        .arg(ctProjectionNumSpin_->value())
        .arg(ctStepFlatGapSpin_->value())
        .arg(ctStepFlatMoveSpin_->value(), 0, 'f', 4));
    if (stepMode)
    {
        ctSmokeAcquisitionStarted_ = true;
        writeStartupTrace(QStringLiteral("CT smoke starting Step acquisition"));
        startCtAcquisition();
        return;
    }

    ctSmokeWaitingForTiming_ = true;
    timingRestoreLiveAfterFinish_ = false;
    writeStartupTrace(QStringLiteral("CT smoke starting Timing calibration"));
    startTimingCalibration();
}

void MainWindow::maybeStartCtReplayAutostart()
{
    if (qEnvironmentVariableIntValue("CT_REPLAY_AUTOSTART") != 1)
    {
        return;
    }
    if (ctRunning_ || controller_.isBusy())
    {
        QTimer::singleShot(1000, this, &MainWindow::maybeStartCtReplayAutostart);
        return;
    }
    if (ctReplayJobQueue_.isEmpty())
    {
        const QString repoRoot = QDir(QCoreApplication::applicationDirPath()).absoluteFilePath(QStringLiteral("../.."));
        const QString singleJob = qEnvironmentVariable("CT_REPLAY_JOB");
        if (!singleJob.isEmpty())
        {
            ctReplayJobQueue_.append(QDir::fromNativeSeparators(singleJob));
            ctReplayTargetQueue_.append(QDir::fromNativeSeparators(qEnvironmentVariable("CT_REPLAY_TARGET", QStringLiteral("F:/Stack1"))));
            ctReplayOutputQueue_.append(QDir::fromNativeSeparators(qEnvironmentVariable("CT_REPLAY_OUTPUT", QStringLiteral("F:/FenMu"))));
        }
        else
        {
            appendLog(QStringLiteral("CT replay autostart skipped: CT_REPLAY_JOB is not set."));
            return;
        }
    }
    startInternalCtReplay();
}

void MainWindow::startInternalCtReplay()
{
    if (ctRunning_)
    {
        appendLog(QStringLiteral("Internal CT replay skipped: CT acquisition is already running."));
        return;
    }
    if (!ctWriter_)
    {
        appendLog(QStringLiteral("Internal CT replay failed: CT writer is unavailable."));
        return;
    }

    QString sourceJob;
    QString targetProjectionDir;
    QString targetOutputDir;
    for (;;)
    {
        if (ctReplayJobQueue_.isEmpty())
        {
            appendLog(QStringLiteral("Internal CT replay completed all queued datasets."));
            return;
        }
        if (ctReplayTargetQueue_.isEmpty() || ctReplayOutputQueue_.isEmpty())
        {
            appendLog(QStringLiteral("Internal CT replay failed: replay job/target/output queues are out of sync."));
            ctReplayJobQueue_.clear();
            ctReplayTargetQueue_.clear();
            ctReplayOutputQueue_.clear();
            return;
        }

        sourceJob = ctReplayJobQueue_.takeFirst();
        targetProjectionDir = QDir::fromNativeSeparators(ctReplayTargetQueue_.takeFirst());
        targetOutputDir = QDir::fromNativeSeparators(ctReplayOutputQueue_.takeFirst());

        const bool projectionDirHasFiles = !QDir(targetProjectionDir)
            .entryList(QDir::AllEntries | QDir::NoDotAndDotDot | QDir::Hidden | QDir::System)
            .isEmpty();
        if (projectionDirHasFiles)
        {
            QJsonObject existingManifest;
            QString existingError;
            if (readJsonFile(manifestPathForProjectionDir(targetProjectionDir), &existingManifest, &existingError)
                && existingManifest.value(QStringLiteral("COMPLETED")).toBool(false))
            {
                appendLog(QStringLiteral("Internal CT replay skipping completed target projection dir: %1").arg(targetProjectionDir));
                continue;
            }
            appendLog(QStringLiteral("Internal CT replay failed: target projection dir is not empty or completed: %1").arg(targetProjectionDir));
            return;
        }
        if (!QDir(targetOutputDir).entryList(QDir::AllEntries | QDir::NoDotAndDotDot | QDir::Hidden | QDir::System).isEmpty())
        {
            appendLog(QStringLiteral("Internal CT replay failed: target output dir is not empty: %1").arg(targetOutputDir));
            return;
        }
        break;
    }

    QJsonObject sourceJobObj;
    QString error;
    if (!readJsonFile(sourceJob, &sourceJobObj, &error))
    {
        appendLog(QStringLiteral("Internal CT replay failed: %1").arg(error));
        return;
    }
    if (!hasSupportedReconMethod(sourceJobObj))
    {
        appendLog(QStringLiteral("Internal CT replay failed: unsupported reconstruction method in source job."));
        return;
    }
    const QString sourceProjectionDir = projectionDirFromJob(sourceJobObj);
    QJsonObject manifest;
    if (!readJsonFile(manifestPathForProjectionDir(sourceProjectionDir), &manifest, &error))
    {
        appendLog(QStringLiteral("Internal CT replay failed: %1").arg(error));
        return;
    }
    if (!manifest.value(QStringLiteral("COMPLETED")).toBool(false))
    {
        appendLog(QStringLiteral("Internal CT replay failed: source manifest is not completed."));
        return;
    }

    const QJsonObject acq = manifest.value(QStringLiteral("ACQUISITION")).toObject();
    const QJsonObject io = manifest.value(QStringLiteral("IO")).toObject();
    QVector<CtFlatGroup> replayFlatGroups;
    for (const QJsonValue& value : manifest.value(QStringLiteral("FLAT_GROUPS")).toArray())
    {
        const QJsonObject obj = value.toObject();
        CtFlatGroup group;
        group.label = obj.value(QStringLiteral("LABEL")).toString();
        group.afterProjectionCount = obj.value(QStringLiteral("AFTER_PROJECTION_COUNT")).toInt();
        group.firstFlatIndex = obj.value(QStringLiteral("FIRST_FLAT_INDEX")).toInt();
        group.flatCount = obj.value(QStringLiteral("FLAT_COUNT")).toInt();
        group.yMoveUm = obj.value(QStringLiteral("Y_MOVE_UM")).toDouble();
        if (group.flatCount > 0)
        {
            replayFlatGroups.append(group);
        }
    }

    AppConfig reconConfig = configFromUi();
    const auto replaySettings = sourceJobObj.value("SETTINGS").toObject();
    applyJobObjectToConfig(replaySettings.isEmpty() ? sourceJobObj : replaySettings, reconConfig);
    if (reconConfig.io.reconMethod == ReconMethod::RealTimeFBP)
    {
        reconConfig.io.reconMethod = ReconMethod::OfflineFBP;
    }
    reconConfig.io.watchDir = targetProjectionDir;
    reconConfig.io.saveDir = targetOutputDir;
    reconConfig.io.tomoPrefix = io.value(QStringLiteral("TOMO_PREFIX")).toString(reconConfig.io.tomoPrefix);
    reconConfig.io.flatPrefix = io.value(QStringLiteral("FLAT_PREFIX")).toString(reconConfig.io.flatPrefix);
    reconConfig.io.darkPrefix = io.value(QStringLiteral("DARK_PREFIX")).toString(reconConfig.io.darkPrefix);
    reconConfig.io.inputPadding = io.value(QStringLiteral("INPUT_PADDING")).toInt(reconConfig.io.inputPadding);
    reconConfig.io.inputExt = io.value(QStringLiteral("INPUT_EXT")).toString(reconConfig.io.inputExt);
    reconConfig.io.filePattern0 = io.value(QStringLiteral("FILE_PATTERN_0")).toString(reconConfig.io.filePattern0);
    reconConfig.io.filePattern180 = io.value(QStringLiteral("FILE_PATTERN_180")).toString(reconConfig.io.filePattern180);
    reconConfig.geometry.totalAngles = acq.value(QStringLiteral("PROJECTION_COUNT")).toInt(reconConfig.geometry.totalAngles);
    reconConfig.geometry.volW = acq.value(QStringLiteral("IMAGE_WIDTH")).toInt(reconConfig.geometry.volW);
    reconConfig.geometry.volH = acq.value(QStringLiteral("IMAGE_HEIGHT")).toInt(reconConfig.geometry.volH);
    reconConfig.geometry.angleOffsetDeg = static_cast<float>(acq.value(QStringLiteral("BEGINNING_ANGLE_DEG")).toDouble(reconConfig.geometry.angleOffsetDeg));
    reconConfig.geometry.corAuto = true;
    reconConfig.geometry.corShift = 0.0f;
    reconConfig.preprocess.flatGap = acq.value(QStringLiteral("FLAT_GAP")).toInt(reconConfig.preprocess.flatGap);
    reconConfig.preprocess.flatNum = acq.value(QStringLiteral("FLAT_NUM")).toInt(reconConfig.preprocess.flatNum);
    reconConfig.preprocess.flatGroups.clear();
    for (const CtFlatGroup& group : replayFlatGroups)
    {
        FlatGroupConfig cfgGroup;
        cfgGroup.label = group.label;
        cfgGroup.afterProjectionCount = group.afterProjectionCount;
        cfgGroup.firstFlatIndex = group.firstFlatIndex;
        cfgGroup.flatCount = group.flatCount;
        reconConfig.preprocess.flatGroups.append(cfgGroup);
    }

    ctSettings_ = {};
    ctSettings_.savePath = targetProjectionDir;
    ctSettings_.beginningAngleDeg = acq.value(QStringLiteral("BEGINNING_ANGLE_DEG")).toDouble();
    ctSettings_.projectionCount = reconConfig.geometry.totalAngles;
    ctSettings_.flatGap = reconConfig.preprocess.flatGap;
    ctSettings_.flatMoveDistanceUm = acq.value(QStringLiteral("FLAT_MOVE_DISTANCE_UM")).toDouble();
    ctSettings_.flatCount = reconConfig.preprocess.flatNum;
    ctSettings_.autoCor = reconConfig.geometry.corAuto;
    ctSettings_.padding = reconConfig.io.inputPadding;
    ctSettings_.tomoPrefix = reconConfig.io.tomoPrefix;
    ctSettings_.flatPrefix = reconConfig.io.flatPrefix;
    ctSettings_.extension = reconConfig.io.inputExt;
    ctSettings_.tiffThreads = qEnvironmentVariableIntValue("CT_REPLAY_TIFF_THREADS") > 0
        ? qEnvironmentVariableIntValue("CT_REPLAY_TIFF_THREADS")
        : ctTiffThreadsSpin_->value();
    ctSettings_.camera.roiWidth = reconConfig.geometry.volW;
    ctSettings_.camera.roiHeight = reconConfig.geometry.volH;
    ctSettings_.camera.roiX = manifest.value(QStringLiteral("CAMERA")).toObject().value(QStringLiteral("ROI_X")).toInt();
    ctSettings_.camera.roiY = manifest.value(QStringLiteral("CAMERA")).toObject().value(QStringLiteral("ROI_Y")).toInt();
    ctSettings_.reconConfig = reconConfig;

    ctManifestPath_ = QDir(targetProjectionDir).filePath(QStringLiteral("scan_manifest.json"));
    ctFlatGroups_ = replayFlatGroups;
    ctFlyFrames_.clear();
    ctCor180Frame_ = {};
    ctTimeSeriesFrames_.clear();
    ctProjectionIndex_ = 0;
    ctFlatIndex_ = 0;
    actualCtImageWidth_ = 0;
    actualCtImageHeight_ = 0;
    actualCtImageSizeKnown_ = false;
    ctFlatFramesRemaining_ = 0;
    ctFlatAfterProjectionCount_ = 0;
    ctLastFlatAfterProjectionCount_ = -1;
    ctCorReferenceCaptured_ = acq.value(QStringLiteral("COR_REFERENCE_CAPTURED")).toBool(false);
    ctRunning_ = true;
    updateMotorUiEnabled();
    ctReplayRunning_ = true;
    ctStopRequested_ = false;
    ctWaitingForFrame_ = false;
    ctWaitingForMotor_ = false;
    ctWaitingForCaptureFinish_ = false;
    ctPendingFrameBatchRemaining_ = 0;
    ctAcquisitionStartedMs_ = QDateTime::currentMSecsSinceEpoch();
    ctFirstFrameRequestedMs_ = 0;
    ctLastFrameEnqueuedMs_ = 0;
    ctWriterFinishRequestedMs_ = 0;
    ctPreparedStartedMs_ = 0;
    ctPreparedReadyMs_ = ctAcquisitionStartedMs_;
    ctCurrentFrameBatchStartedMs_ = 0;
    ctCurrentMotorMoveStartedMs_ = 0;
    ctPreparedSetupMs_ = 0;
    ctMotorMoveMs_ = 0;
    ctRMoveMs_ = 0;
    ctYMoveMs_ = 0;
    ctFrameCaptureMs_ = 0;
    ctFrameEnqueueMs_ = 0;
    ctWriterDrainMs_ = 0;
    ctCompletedMs_ = 0;
    ctMotorMoveCount_ = 0;
    ctRMoveCount_ = 0;
    ctYMoveCount_ = 0;
    ctFrameBatchCount_ = 0;
    ctFrameSavedCount_ = 0;
    ctEstimatedTotalFrames_ = estimateCtTotalFrames();
    ctEstimatedTotalSeconds_ = estimateCtAcquisitionSeconds(ctEstimatedTotalFrames_);

    QDir().mkpath(targetProjectionDir);
    QDir().mkpath(targetOutputDir);
    ctStartButton_->setEnabled(false);
    ctStopButton_->setEnabled(true);
    ctStatusLabel_->setText(QStringLiteral("Replay"));
    if (ctProgressTimer_)
    {
        ctProgressTimer_->start();
    }
    updateCtProgressUi();
    cameraSnapButton_->setEnabled(false);
    cameraLiveButton_->setEnabled(false);
    cameraApplyRoiButton_->setEnabled(false);
    cameraResetRoiButton_->setEnabled(false);
    currentCameraPreviewWindow_ = {};
    cameraPreviewAutoWindow_ = true;
    cameraPreviewFrameCount_ = 0;
    lastCameraPreviewRenderMs_ = 0;
    cameraPreviewView_->setImage(QPixmap());
    cameraPreviewView_->resetTransform();
    cameraPreviewFitInitialized_ = false;

    ctWriterThreads_ = std::min(std::max(1, ctSettings_.tiffThreads), kAcquisitionWriterThreadLimit);
    ctWriterQueueCapacity_ = std::max(1, ctSettings_.camera.framePoolCapacity);
    ctWriterFrameBytes_ = static_cast<qint64>(std::max(1, ctSettings_.camera.roiWidth))
        * static_cast<qint64>(std::max(1, ctSettings_.camera.roiHeight)) * static_cast<qint64>(2);
    ctWriterStartedMs_ = QDateTime::currentMSecsSinceEpoch();
    ctWriterLabel_->setText(QStringLiteral("%1 threads, 0.0 MiB/s, saved 0").arg(ctWriterThreads_));
    ctBufferLabel_->setText(QStringLiteral("0 / %1 frames, 0.0 / %2 GiB")
        .arg(ctWriterQueueCapacity_)
        .arg(static_cast<double>(ctWriterQueueCapacity_) * static_cast<double>(ctWriterFrameBytes_) / (1024.0 * 1024.0 * 1024.0), 0, 'f', 1));
    QMetaObject::invokeMethod(ctWriter_, [writer = ctWriter_, threads = ctWriterThreads_, queueCapacity = ctWriterQueueCapacity_]() {
        writer->configure(threads, queueCapacity);
        writer->start();
    }, Qt::QueuedConnection);
    writeCtManifest(false, QStringLiteral("Internal CT replay running."));

    ctReplayWorker_ = new CtReplayAcquisitionWorker();
    ctReplayWorker_->moveToThread(&ctReplayThread_);
    connect(ctReplayWorker_, &CtReplayAcquisitionWorker::frameReady, this, &MainWindow::handleReplayCtFrame);
    connect(ctReplayWorker_, &CtReplayAcquisitionWorker::logMessage, this, &MainWindow::appendLog);
    connect(ctReplayWorker_, &CtReplayAcquisitionWorker::replayFinished, this, &MainWindow::finishInternalCtReplay);
    connect(&ctReplayThread_, &QThread::finished, ctReplayWorker_, &QObject::deleteLater);
    ctReplayThread_.start();

    CtReplayAcquisitionSettings replay;
    replay.sourceProjectionDir = sourceProjectionDir;
    replay.sourceJobPath = sourceJob;
    replay.targetProjectionDir = targetProjectionDir;
    replay.targetOutputDir = targetOutputDir;
    replay.tomoPrefix = reconConfig.io.tomoPrefix;
    replay.flatPrefix = reconConfig.io.flatPrefix;
    replay.inputExt = reconConfig.io.inputExt;
    replay.filePattern0 = reconConfig.io.filePattern0;
    replay.filePattern180 = reconConfig.io.filePattern180;
    replay.inputPadding = reconConfig.io.inputPadding;
    replay.projectionCount = reconConfig.geometry.totalAngles;
    replay.imageWidth = reconConfig.geometry.volW;
    replay.imageHeight = reconConfig.geometry.volH;
    replay.frameIntervalMs = qEnvironmentVariableIntValue("CT_REPLAY_FRAME_MS");
    replay.autoCor = true;
    replay.corReferenceCaptured = ctCorReferenceCaptured_;
    replay.manifestTemplate = manifest;
    replay.sourceJob = sourceJobObj;
    replay.flatGroups = replayFlatGroups;

    appendLog(QStringLiteral("Internal CT replay autostart: source=%1 target=%2 output=%3 frames=%4 ROI=%5x%6.")
        .arg(sourceProjectionDir)
        .arg(targetProjectionDir)
        .arg(targetOutputDir)
        .arg(replay.projectionCount)
        .arg(replay.imageWidth)
        .arg(replay.imageHeight));
    QMetaObject::invokeMethod(ctReplayWorker_, "startReplay", Qt::QueuedConnection,
        Q_ARG(ct::CtReplayAcquisitionSettings, replay));
}

void MainWindow::handleReplayCtFrame(const CameraFrame& frame, const QString& filePath, bool isFlat, bool isCor180)
{
    if (!ctRunning_ || !ctReplayRunning_)
    {
        return;
    }
    CameraFrame materializedFrame = frame;
    materializedFrame.image = materializeCameraFrameImage(frame);
    if (materializedFrame.image.empty())
    {
        finishInternalCtReplay(false, QStringLiteral("Replay frame has no image buffer."));
        return;
    }
    updateCameraFrameForCtPreview(materializedFrame);
    CtFrameSaveItem item;
    item.filePath = filePath;
    item.bufferLease = materializedFrame.bufferLease;
    item.width = materializedFrame.width;
    item.height = materializedFrame.height;
    item.cvType = materializedFrame.cvType;
    item.strideBytes = materializedFrame.strideBytes;
    if (!item.bufferLease)
    {
        item.ownedImage = std::make_shared<cv::Mat>(materializedFrame.image);
    }
    const qint64 enqueueStartedMs = QDateTime::currentMSecsSinceEpoch();
    ctWriter_->enqueue(item);
    ctFrameEnqueueMs_ += std::max<qint64>(0, QDateTime::currentMSecsSinceEpoch() - enqueueStartedMs);
    ctLastFrameEnqueuedMs_ = QDateTime::currentMSecsSinceEpoch();
    ++ctFrameSavedCount_;
    updateCtProgressUi();
    if (isCor180)
    {
        ctStatusLabel_->setText(QStringLiteral("Replay COR 180"));
        return;
    }
    if (isFlat)
    {
        ++ctFlatIndex_;
        ctStatusLabel_->setText(QStringLiteral("Replay Flat %1").arg(ctFlatIndex_));
        return;
    }
    ++ctProjectionIndex_;
    ctStatusLabel_->setText(QStringLiteral("Replay Tomo %1/%2").arg(ctProjectionIndex_).arg(ctSettings_.projectionCount));
}

void MainWindow::finishInternalCtReplay(bool ok, const QString& message)
{
    appendLog(message);
    if (ctReplayWorker_)
    {
        ctReplayThread_.quit();
        ctReplayThread_.wait();
        ctReplayWorker_ = nullptr;
    }
    if (!ctRunning_ || !ctReplayRunning_)
    {
        return;
    }
    if (!ok)
    {
        ctReplayRunning_ = false;
        QMetaObject::invokeMethod(ctWriter_, "stop", Qt::QueuedConnection);
        finishCtAcquisition(false, message);
        return;
    }
    if (ctWriterFinishRequestedMs_ <= 0)
    {
        ctWriterFinishRequestedMs_ = QDateTime::currentMSecsSinceEpoch();
    }
    QMetaObject::invokeMethod(ctWriter_, "finish", Qt::QueuedConnection);
}

void MainWindow::startCtInitialMotorMove()
{
    if (!ctRunning_ || ctStopRequested_ || ctReplayRunning_)
    {
        return;
    }
    ctWaitingForMotor_ = true;
    ctPendingMotorAction_ = QStringLiteral("r_start");
    const double firstTargetAngle = ctSettings_.beginningAngleDeg;
    moveCtAxisAbsolute(QStringLiteral("R"),
        firstTargetAngle,
        ctPendingMotorAction_,
        QStringLiteral("CT R start %1 deg").arg(firstTargetAngle, 0, 'f', 4));
}

void MainWindow::startCtFlyInitialMove()
{
    if (!ctRunning_ || ctStopRequested_ || ctReplayRunning_)
    {
        return;
    }
    ctStatusLabel_->setText(QStringLiteral("Fly setup"));
    ctWaitingForMotor_ = true;
    ctPendingMotorAction_ = QStringLiteral("r_start");
    const double firstTargetAngle = ctSettings_.beginningAngleDeg;
    moveCtAxisAbsolute(QStringLiteral("R"),
        firstTargetAngle,
        ctPendingMotorAction_,
        QStringLiteral("CT Fly R start %1 deg").arg(firstTargetAngle, 0, 'f', 4));
}

void MainWindow::advanceCtFlyAcquisition()
{
    if (!ctRunning_ || ctSettings_.mode != CtAcquisitionMode::FlyScan
        || ctWaitingForFrame_ || ctWaitingForCaptureFinish_ || ctWaitingForMotor_)
    {
        return;
    }
    if (ctStopRequested_) return;
    if (ctSettings_.autoCor && ctProjectionIndex_ >= ctSettings_.projectionCount
        && !ctCorReferenceCaptured_)
    {
        finishCtAcquisition(false, QStringLiteral("CT fly acquisition ended without the in-stream 180 deg COR reference."));
        return;
    }
    if (ctFlatFramesRemaining_ > 0)
    {
        requestCtFrame(CtFrameKind::Flat);
        return;
    }
    if (ctYIsOutForFlat_)
    {
        if (moveCtAxisRelative(QStringLiteral("Y"),
            -ctSettings_.flatMoveDistanceUm,
            QStringLiteral("flat_return"),
            QStringLiteral("CT Fly Y return")))
        {
            return;
        }
        ctYIsOutForFlat_ = false;
    }

    const bool needStartFlat = ctSettings_.flatCount > 0 && ctFlyFlatStage_ == 0;
    const bool needEndFlat = ctSettings_.flatCount > 0 && ctFlyFlatStage_ == 1
        && ctProjectionIndex_ >= ctSettings_.projectionCount && !ctFinalFlatDone_;
    if (needStartFlat || needEndFlat)
    {
        ctFlatFramesRemaining_ = ctSettings_.flatCount;
        ctFlatAfterProjectionCount_ = needStartFlat ? 0 : ctSettings_.projectionCount;
        ctLastFlatAfterProjectionCount_ = ctFlatAfterProjectionCount_;
        if (needStartFlat)
        {
            ctFlyFlatStage_ = 1;
        }
        if (needEndFlat)
        {
            ctFinalFlatDone_ = true;
            ctFlyFlatStage_ = 2;
        }
        CtFlatGroup group;
        group.label = needStartFlat ? QStringLiteral("start") : QStringLiteral("end");
        group.afterProjectionCount = ctFlatAfterProjectionCount_;
        group.firstFlatIndex = ctFlatIndex_ + kCtFirstFileIndex;
        group.flatCount = ctSettings_.flatCount;
        group.yMoveUm = ctSettings_.flatMoveDistanceUm;
        ctFlatGroups_.append(group);
        if (moveCtAxisRelative(QStringLiteral("Y"),
            ctSettings_.flatMoveDistanceUm,
            QStringLiteral("flat_out"),
            QStringLiteral("CT Fly Y flat out")))
        {
            return;
        }
        ctYIsOutForFlat_ = true;
        QTimer::singleShot(0, this, &MainWindow::advanceCtFlyAcquisition);
        return;
    }

    if (!ctFlyScanRequested_)
    {
        const double leadStart = ctFlyLeadStart(ctSettings_);
        if (!moveCtAxisAbsolute(QStringLiteral("R"),
            leadStart,
            QStringLiteral("r_fly_start"),
            QStringLiteral("CT Fly R lead start %1 deg").arg(leadStart, 0, 'f', 4)))
        {
            return;
        }
        ctFlyScanRequested_ = true;
        return;
    }

    if (ctProjectionIndex_ >= ctSettings_.projectionCount && (ctFinalFlatDone_ || ctSettings_.flatCount <= 0))
    {
        if (ctWriterFinishRequestedMs_ <= 0)
        {
            ctWriterFinishRequestedMs_ = QDateTime::currentMSecsSinceEpoch();
        }
        QMetaObject::invokeMethod(ctWriter_, "finish", Qt::QueuedConnection);
    }
}

void MainWindow::startCtFlyScanMove()
{
    if (!ctRunning_ || ctStopRequested_ || ctSettings_.mode != CtAcquisitionMode::FlyScan || ctFlyScanCapturing_)
    {
        return;
    }
    ctFlyScanCapturing_ = true;
    ctContinuousStartPending_ = true;
    ctContinuousCaptureActive_ = false;
    ctFlyScanMoveDone_ = false;
    ctWaitingForFrame_ = true;
    ctWaitingForCaptureFinish_ = true;
    ctPendingFrameKind_ = CtFrameKind::Tomo;
    ctPendingFrameIsFlat_ = false;
    const int keptFrameCount = ctSettings_.projectionCount + (ctSettings_.autoCor ? 1 : 0);
    ctPendingFrameBatchRemaining_ = keptFrameCount;
    ctFlyContinuousFramesReceived_ = 0;
    ctFlyScanStartedMs_ = QDateTime::currentMSecsSinceEpoch();
    ctStatusLabel_->setText(QStringLiteral("Fly Tomo 0/%1").arg(ctSettings_.projectionCount));

    const double exposureMs = std::max(0.001, exposureMsFromSettings(ctSettings_.camera));

    PvcamCaptureSettings flySettings = ctSettings_.camera;
    flySettings.frameCount = keptFrameCount;
    flySettings.queueCapacity = kCtFramePoolCapacity;
    flySettings.previewIntervalMs = 0;
    flySettings.selectedFrameIndices.clear();
    flySettings.frameIntervalMs = 0.0;
    flySettings.firstKeepDelayMs = ctFlyFirstKeepDelayMs_;
    flySettings.allowFrameIntervalDecimation = false;
    flySettings.rawFrameStride = std::max(1, ctSettings_.rawFrameStride);
    flySettings.framePoolCapacity = kCtFramePoolCapacity;
    flySettings.ringFrameCount = 192;
    flySettings.waitForFrameGate = true;
    flySettings.rawFrameLimit = 0;
    ctFlyRawFramePlan_ = 1 + std::max(0, keptFrameCount - 1) * std::max(1, ctSettings_.rawFrameStride);
    ctCurrentFrameBatchStartedMs_ = QDateTime::currentMSecsSinceEpoch();
    // Preserve frames saved before free-run begins, notably the Fly start-flat group.
    ctContinuousFrameBaseCount_ = ctFrameSavedCount_;
    QMetaObject::invokeMethod(cameraWorker_, "endPreparedCapture", Qt::QueuedConnection);
    QMetaObject::invokeMethod(cameraWorker_, "startContinuousCapture", Qt::QueuedConnection,
        Q_ARG(ct::PvcamCaptureSettings, flySettings));

    appendLog(QStringLiteral("CT fly scan camera arming: speed=%1 deg/s, projections=%2, kept frames=%3, exposure=%4 ms, raw period=%5 ms, stride=%6, projection interval=%7 ms, scan time=%8 s, lead=%9 deg, first keep delay=%10 ms.")
        .arg(ctSettings_.flySpeedDegPerSec, 0, 'f', 4)
        .arg(ctSettings_.projectionCount)
        .arg(keptFrameCount)
        .arg(exposureMs, 0, 'f', 4)
        .arg(ctSettings_.rawFramePeriodMs, 0, 'f', 6)
        .arg(ctSettings_.rawFrameStride)
        .arg(ctSettings_.flyFrameIntervalMs, 0, 'f', 6)
        .arg(ctSettings_.flyScanTimeS, 0, 'f', 3)
        .arg(ctSettings_.flyLeadAngleDeg, 0, 'f', 4)
        .arg(ctFlyFirstKeepDelayMs_, 0, 'f', 3));
}

void MainWindow::startCtFlyScanMotorSweep()
{
    if (!ctRunning_ || ctStopRequested_ || ctSettings_.mode != CtAcquisitionMode::FlyScan || !ctFlyScanCapturing_ || ctWaitingForMotor_)
    {
        return;
    }
    const double flyEnd = ctFlySweepEnd(ctSettings_);
    const int speedTable = kCtFlySpeedTable;
    const MotorAxisUi* rAxisUi = nullptr;
    auto rIt = motorAxes_.find(QStringLiteral("R"));
    if (rIt != motorAxes_.end())
    {
        rAxisUi = &(*rIt);
    }
    const double rBaseSpeed = rAxisUi && rAxisUi->baseSpeedSpin
        ? std::min(rAxisUi->baseSpeedSpin->value(), ctSettings_.flySpeedDegPerSec * 0.5)
        : std::min(1.0, ctSettings_.flySpeedDegPerSec * 0.5);
    const double rAccelTimeSec = rAxisUi && rAxisUi->accelSpin
        ? rAxisUi->accelSpin->value()
        : 1.5;
    const MotorSpeedTableParams speedParams = makeMotorSpeedTableParams(
        QStringLiteral("CT Fly R"),
        speedTable,
        ctSettings_.rPulsePerDeg,
        QStringLiteral("deg"),
        rBaseSpeed,
        ctSettings_.flySpeedDegPerSec,
        rAccelTimeSec);
    ctWaitingForMotor_ = true;
    ctPendingMotorAction_ = QStringLiteral("r_fly_scan");
    startCtMotorTiming(ctPendingMotorAction_);
    appendLog(QStringLiteral("CT fly scan motor sweep started: R %1 -> %2 deg; %3.")
        .arg(ctFlyLeadStart(ctSettings_), 0, 'f', 4)
        .arg(flyEnd, 0, 'f', 4)
        .arg(speedParams.summary));
    QMetaObject::invokeMethod(kohzuController_, "configureSpeedTableAndMoveAbsolute", Qt::QueuedConnection,
        Q_ARG(int, ctSettings_.rAxis),
        Q_ARG(qint64, static_cast<qint64>(std::llround(flyEnd * ctSettings_.rPulsePerDeg))),
        Q_ARG(int, speedParams.speedTable),
        Q_ARG(int, speedParams.startSpeedPps),
        Q_ARG(int, speedParams.topSpeedPps),
        Q_ARG(int, speedParams.accelTime10ms),
        Q_ARG(int, speedParams.decelTime10ms),
        Q_ARG(int, speedParams.accelPattern),
        Q_ARG(QString, speedParams.summary),
        Q_ARG(QString, QStringLiteral("CT Fly R scan to %1 deg").arg(flyEnd, 0, 'f', 4)));
}

void MainWindow::startCtTimeSeriesCapture()
{
    if (!ctRunning_ || ctSettings_.mode != CtAcquisitionMode::TimeSeries2D || ctTimeSeriesCapturing_)
    {
        return;
    }
    const double exposureMs = std::max(0.001, exposureMsFromSettings(ctSettings_.camera));
    ctTimeSeriesCapturing_ = true;
    ctContinuousStartPending_ = true;
    ctContinuousCaptureActive_ = false;
    ctWaitingForFrame_ = true;
    ctWaitingForCaptureFinish_ = true;
    ctPendingFrameKind_ = CtFrameKind::Tomo;
    ctPendingFrameBatchRemaining_ = std::max(1, ctSettings_.projectionCount);
    ctProjectionIndex_ = 0;
    ctFirstFrameRequestedMs_ = QDateTime::currentMSecsSinceEpoch();
    ctCurrentFrameBatchStartedMs_ = ctFirstFrameRequestedMs_;
    ctFlyScanStartedMs_ = ctFirstFrameRequestedMs_;
    ctStatusLabel_->setText(QStringLiteral("2D 0/%1").arg(ctSettings_.projectionCount));

    PvcamCaptureSettings settings = ctSettings_.camera;
    settings.frameCount = std::max(1, ctSettings_.projectionCount);
    settings.queueCapacity = ctSettings_.camera.framePoolCapacity;
    settings.previewIntervalMs = 0;
    settings.selectedFrameIndices.clear();
    settings.frameIntervalMs = 0.0;
    settings.firstKeepDelayMs = 0.0;
    settings.allowFrameIntervalDecimation = false;
    settings.rawFrameStride = std::max(1, ctSettings_.rawFrameStride);
    settings.framePoolCapacity = ctSettings_.camera.framePoolCapacity;
    settings.ringFrameCount = 192;
    settings.waitForFrameGate = false;
    settings.rawFrameLimit = 0;
    ctContinuousFrameBaseCount_ = ctFrameSavedCount_;

    appendLog(QStringLiteral("2D time series camera arming: frames=%1, exposure=%2 ms, raw period=%3 ms, raw stride=%4, actual interval=%5 ms, estimated total=%6.")
        .arg(settings.frameCount)
        .arg(exposureMs, 0, 'f', 4)
        .arg(ctSettings_.rawFramePeriodMs, 0, 'f', 6)
        .arg(ctSettings_.rawFrameStride)
        .arg(ctSettings_.timeSeriesFrameIntervalMs, 0, 'f', 6)
        .arg(formatDurationSeconds(ctEstimatedTotalSeconds_)));
    QMetaObject::invokeMethod(cameraWorker_, "startContinuousCapture", Qt::QueuedConnection,
        Q_ARG(ct::PvcamCaptureSettings, settings));
}

void MainWindow::startCtMotorSpeedTableSetup()
{
    if (!ctRunning_ || ctStopRequested_ || ctReplayRunning_)
    {
        return;
    }
    if (!kohzuController_ || !motorConnected_)
    {
        finishCtAcquisition(false, QStringLiteral("CT motor speed table setup failed: Kohzu is not connected."));
        return;
    }
    ctMotorSpeedTablesReady_ = false;
    ctMotorSpeedSetupStage_ = 0;
    if (!ctIdlePollingPausedForCt_)
    {
        ctIdlePollingPausedForCt_ = true;
        QMetaObject::invokeMethod(kohzuController_, "setIdlePollingEnabled", Qt::QueuedConnection,
            Q_ARG(bool, false));
    }
    appendLog("S7: verifying stored R/Y speed table 0.");
    sendNextCtMotorSpeedTableSetup();
}

void MainWindow::sendNextCtMotorSpeedTableSetup()
{
    if (!ctRunning_ || ctStopRequested_ || ctReplayRunning_)
    {
        return;
    }
    if (!kohzuController_ || !motorConnected_)
    {
        finishCtAcquisition(false, QStringLiteral("CT motor speed table setup failed: Kohzu is not connected."));
        return;
    }

    QString axisName;
    if (ctMotorSpeedSetupStage_ == 0)
    {
        axisName = QStringLiteral("R");
    }
    else if (ctMotorSpeedSetupStage_ == 1)
    {
        axisName = QStringLiteral("Y");
    }
    else
    {
        finishCtMotorSpeedTableSetup();
        return;
    }

    auto it = motorAxes_.find(axisName);
    if (it == motorAxes_.end())
    {
        finishCtAcquisition(false, QStringLiteral("CT motor speed table setup failed: axis %1 is not configured.").arg(axisName));
        return;
    }

    const double configuredBaseSpeed = it->baseSpeedSpin ? it->baseSpeedSpin->value() : 1.0;
    const double configuredTopSpeed = it->speedSpin ? it->speedSpin->value() : 2.0;
    const double configuredAccel = it->accelSpin->value();
    const MotorSpeedTableParams speedParams = makeMotorSpeedTableParams(
        QStringLiteral("CT %1").arg(axisName),
        kCtStepSpeedTable,
        it->pulsePerUnit,
        it->unit,
        configuredBaseSpeed,
        configuredTopSpeed,
        configuredAccel);
    ++ctMotorSpeedSetupStage_;
    QMetaObject::invokeMethod(kohzuController_, "configureSpeedTable", Qt::QueuedConnection,
        Q_ARG(int, it->axis),
        Q_ARG(int, speedParams.speedTable),
        Q_ARG(int, speedParams.startSpeedPps),
        Q_ARG(int, speedParams.topSpeedPps),
        Q_ARG(int, speedParams.accelTime10ms),
        Q_ARG(int, speedParams.decelTime10ms),
        Q_ARG(int, speedParams.accelPattern),
        Q_ARG(QString, QStringLiteral("CT speed table %1").arg(axisName)));
}

void MainWindow::finishCtMotorSpeedTableSetup()
{
    if (!ctRunning_ || ctReplayRunning_)
    {
        return;
    }
    ctMotorSpeedTablesReady_ = true;
    appendLog(QStringLiteral("CT motor setup: R/Y speed tables ready; starting ORCA prepared capture."));
    ctPreparedStartedMs_ = QDateTime::currentMSecsSinceEpoch();
    QMetaObject::invokeMethod(cameraWorker_, "beginPreparedCapture", Qt::QueuedConnection,
        Q_ARG(ct::PvcamCaptureSettings, ctSettings_.camera));
}

void MainWindow::startCtMotorTiming(const QString& action)
{
    Q_UNUSED(action);
    ctCurrentMotorMoveStartedMs_ = QDateTime::currentMSecsSinceEpoch();
}

void MainWindow::finishCtMotorTiming(const QString& action)
{
    if (ctCurrentMotorMoveStartedMs_ <= 0)
    {
        return;
    }
    const qint64 elapsed = std::max<qint64>(0, QDateTime::currentMSecsSinceEpoch() - ctCurrentMotorMoveStartedMs_);
    ctCurrentMotorMoveStartedMs_ = 0;
    ctMotorMoveMs_ += elapsed;
    ++ctMotorMoveCount_;
    if (action.startsWith(QStringLiteral("r_")))
    {
        ctRMoveMs_ += elapsed;
        ++ctRMoveCount_;
    }
    else if (action.startsWith(QStringLiteral("flat_")))
    {
        ctYMoveMs_ += elapsed;
        ++ctYMoveCount_;
    }
}

bool MainWindow::moveCtAxisAbsolute(const QString& axisName, double targetValue, const QString& action, const QString& label)
{
    auto it = motorAxes_.find(axisName);
    if (it == motorAxes_.end())
    {
        finishCtAcquisition(false, QStringLiteral("CT motor move failed: axis %1 is not configured.").arg(axisName));
        return false;
    }
    if (!motorConnected_ || !kohzuController_)
    {
        finishCtAcquisition(false, QStringLiteral("CT motor move failed: Kohzu is not connected."));
        return false;
    }
    if (!ctMotorSpeedTablesReady_)
    {
        finishCtAcquisition(false, QStringLiteral("CT motor move failed: R/Y speed tables are not ready."));
        return false;
    }

    const qint64 pulse = static_cast<qint64>(std::llround(targetValue * it->pulsePerUnit));

    ctWaitingForMotor_ = true;
    ctPendingMotorAction_ = action;
    startCtMotorTiming(action);
    // Initial positioning and the Fly lead move deliberately retain the
    // normal positioning table.  Only startCtFlyScanMotorSweep() changes R
    // to the slower, exposure-defined Fly profile.
    const int speedTable = kCtStepSpeedTable;
    QMetaObject::invokeMethod(kohzuController_, "moveAbsolutePulse", Qt::QueuedConnection,
        Q_ARG(int, it->axis),
        Q_ARG(qint64, pulse),
        Q_ARG(int, speedTable),
        Q_ARG(QString, label));
    return true;
}

bool MainWindow::moveCtAxisRelative(const QString& axisName, double deltaValue, const QString& action, const QString& label)
{
    auto it = motorAxes_.find(axisName);
    if (it == motorAxes_.end())
    {
        finishCtAcquisition(false, QStringLiteral("CT motor move failed: axis %1 is not configured.").arg(axisName));
        return false;
    }
    if (!motorConnected_ || !kohzuController_)
    {
        finishCtAcquisition(false, QStringLiteral("CT motor move failed: Kohzu is not connected."));
        return false;
    }
    if (!ctMotorSpeedTablesReady_)
    {
        finishCtAcquisition(false, QStringLiteral("CT motor move failed: R/Y speed tables are not ready."));
        return false;
    }

    const qint64 pulse = static_cast<qint64>(std::llround(deltaValue * it->pulsePerUnit));
    if (pulse == 0)
    {
        return false;
    }

    ctWaitingForMotor_ = true;
    ctPendingMotorAction_ = action;
    startCtMotorTiming(action);
    const int speedTable = kCtStepSpeedTable;
    QMetaObject::invokeMethod(kohzuController_, "jogRelativePulse", Qt::QueuedConnection,
        Q_ARG(int, it->axis),
        Q_ARG(qint64, pulse),
        Q_ARG(int, speedTable),
        Q_ARG(QString, label));
    return true;
}

void MainWindow::advanceCtAcquisition()
{
    if (!ctRunning_ || ctStopRequested_ || ctWaitingForFrame_ || ctWaitingForCaptureFinish_ || ctWaitingForMotor_)
    {
        return;
    }
    if (ctCorReferencePending_)
    {
        requestCtFrame(CtFrameKind::Cor180);
        return;
    }
    if (ctSettings_.reverseAngle && ctSettings_.autoCor && ctProjectionIndex_ == 0
        && !ctCorReferenceCaptured_ && !ctCorReferencePending_)
    {
        ctCorReferencePending_ = true;
        requestCtFrame(CtFrameKind::Cor180);
        return;
    }
    if (ctReverseFirstProjectionPending_ && ctProjectionIndex_ == 0)
    {
        ctReverseFirstProjectionPending_ = false;
        const double firstProjection = ctStepProjectionAngle(ctSettings_.logicalBeginningAngleDeg,
            ctSettings_.projectionCount, 0, true);
        ctCurrentAngleDeg_ = firstProjection;
        moveCtAxisAbsolute(QStringLiteral("R"), firstProjection, QStringLiteral("r_reverse_first"),
            QStringLiteral("CT reverse first projection to %1 deg").arg(firstProjection, 0, 'f', 4));
        return;
    }
    if (ctProjectionNeedsMove_)
    {
        ctProjectionNeedsMove_ = false;
        const double nextAngle = ctStepProjectionAngle(ctSettings_.logicalBeginningAngleDeg,
            ctSettings_.projectionCount, ctProjectionIndex_, ctSettings_.reverseAngle);
        ctCurrentAngleDeg_ = nextAngle;
        moveCtAxisAbsolute(QStringLiteral("R"),
            nextAngle,
            QStringLiteral("r_move"),
            QStringLiteral("CT R to %1 deg").arg(nextAngle, 0, 'f', 4));
        return;
    }
    if (ctSettings_.autoCor && ctProjectionIndex_ >= ctSettings_.projectionCount
        && !ctCorReferenceCaptured_)
    {
        ctCorReferencePending_ = true;
        requestCtFrame(CtFrameKind::Cor180);
        return;
    }
    if (ctFlatFramesRemaining_ > 0)
    {
        requestCtFrame(CtFrameKind::Flat);
        return;
    }
    if (ctYIsOutForFlat_)
    {
        if (moveCtAxisRelative(QStringLiteral("Y"),
            -ctSettings_.flatMoveDistanceUm,
            QStringLiteral("flat_return"),
            QStringLiteral("CT Y return")))
        {
            return;
        }
        ctYIsOutForFlat_ = false;
    }
    const bool needStartFlat = ctSettings_.flatCount > 0 && ctProjectionIndex_ == 0 && ctFlatIndex_ == 0;
    const bool needIntervalFlat = ctSettings_.flatCount > 0
        && ctSettings_.flatGap > 0
        && ctProjectionIndex_ > 0
        && ctProjectionIndex_ < ctSettings_.projectionCount
        && ctLastFlatAfterProjectionCount_ != ctProjectionIndex_
        && (ctProjectionIndex_ % ctSettings_.flatGap) == 0;
    const bool needFinalFlat = ctSettings_.flatCount > 0 && ctProjectionIndex_ >= ctSettings_.projectionCount && !ctFinalFlatDone_;
    if (needStartFlat || needIntervalFlat || needFinalFlat)
    {
        ctFlatFramesRemaining_ = ctSettings_.flatCount;
        ctFlatAfterProjectionCount_ = ctProjectionIndex_;
        ctLastFlatAfterProjectionCount_ = ctProjectionIndex_;
        if (needFinalFlat)
        {
            ctFinalFlatDone_ = true;
        }
        CtFlatGroup group;
        group.label = needStartFlat ? QStringLiteral("start") : (needFinalFlat ? QStringLiteral("end") : QStringLiteral("interval"));
        group.afterProjectionCount = ctFlatAfterProjectionCount_;
        group.firstFlatIndex = ctFlatIndex_ + kCtFirstFileIndex;
        group.flatCount = ctSettings_.flatCount;
        group.yMoveUm = ctSettings_.flatMoveDistanceUm;
        ctFlatGroups_.append(group);
        if (moveCtAxisRelative(QStringLiteral("Y"),
            ctSettings_.flatMoveDistanceUm,
            QStringLiteral("flat_out"),
            QStringLiteral("CT Y flat out")))
        {
            return;
        }
        ctYIsOutForFlat_ = true;
        QTimer::singleShot(0, this, &MainWindow::advanceCtAcquisition);
        return;
    }
    if (ctProjectionIndex_ < ctSettings_.projectionCount)
    {
        requestCtFrame(CtFrameKind::Tomo);
        return;
    }
    if (ctWriterFinishRequestedMs_ <= 0)
    {
        ctWriterFinishRequestedMs_ = QDateTime::currentMSecsSinceEpoch();
    }
    QMetaObject::invokeMethod(ctWriter_, "finish", Qt::QueuedConnection);
}

void MainWindow::requestCtFrame(CtFrameKind kind)
{
    ctWaitingForFrame_ = true;
    ctWaitingForCaptureFinish_ = true;
    ctPendingFrameKind_ = kind;
    ctPendingFrameIsFlat_ = kind == CtFrameKind::Flat;
    ctPendingFrameBatchRemaining_ = kind == CtFrameKind::Flat
        ? std::max(1, ctFlatFramesRemaining_)
        : 1;
    if (kind == CtFrameKind::Cor180)
    {
        ctStatusLabel_->setText(QStringLiteral("COR 180"));
    }
    else
    {
        ctStatusLabel_->setText(kind == CtFrameKind::Flat
            ? QStringLiteral("Flat %1 x%2").arg(ctFlatIndex_).arg(ctPendingFrameBatchRemaining_)
            : QStringLiteral("Tomo %1/%2").arg(ctProjectionIndex_ + 1).arg(ctSettings_.projectionCount));
    }
    if (ctFirstFrameRequestedMs_ <= 0)
    {
        ctFirstFrameRequestedMs_ = QDateTime::currentMSecsSinceEpoch();
    }
    ctCurrentFrameBatchStartedMs_ = QDateTime::currentMSecsSinceEpoch();
    QMetaObject::invokeMethod(cameraWorker_, "capturePreparedFrame", Qt::QueuedConnection,
        Q_ARG(int, ctPendingFrameBatchRemaining_));
}

void MainWindow::enqueueCtFrame(const CameraFrame& frame)
{
    if (!ctRunning_)
    {
        return;
    }
    CameraFrame materializedFrame = frame;
    materializedFrame.image = materializeCameraFrameImage(frame);
    if (materializedFrame.image.empty())
    {
        finishCtAcquisition(false, QStringLiteral("ORCA frame has no image buffer."));
        return;
    }
    const int frameWidth = materializedFrame.image.cols;
    const int frameHeight = materializedFrame.image.rows;
    if (!actualCtImageSizeKnown_)
    {
        actualCtImageWidth_ = frameWidth;
        actualCtImageHeight_ = frameHeight;
        actualCtImageSizeKnown_ = true;
        appendLog(QStringLiteral("CT actual frame size locked to %1x%2 from first saved frame.")
            .arg(actualCtImageWidth_).arg(actualCtImageHeight_));
    }
    else if (frameWidth != actualCtImageWidth_ || frameHeight != actualCtImageHeight_)
    {
        finishCtAcquisition(false, QStringLiteral("CT frame size changed from %1x%2 to %3x%4.")
            .arg(actualCtImageWidth_).arg(actualCtImageHeight_).arg(frameWidth).arg(frameHeight));
        return;
    }
    updateCameraFrameForCtPreview(materializedFrame);
    CtFrameKind kind = ctPendingFrameKind_;
    const bool flyEndpointReference = ctSettings_.mode == CtAcquisitionMode::FlyScan
        && kind == CtFrameKind::Tomo
        && ctSettings_.autoCor
        && frame.logicalIndex == (ctSettings_.reverseAngle ? 0 : ctSettings_.projectionCount);
    if (flyEndpointReference)
    {
        kind = CtFrameKind::Cor180;
    }
    const bool flat = kind == CtFrameKind::Flat;
    const int fileIndex = flat
        ? ctFlatIndex_ + kCtFirstFileIndex
        : (ctSettings_.reverseAngle
            ? ctSettings_.projectionCount - ctProjectionIndex_
            : ctProjectionIndex_ + kCtFirstFileIndex);
    CtFrameSaveItem item;
    const QString savePrefix = ctSettings_.mode == CtAcquisitionMode::TimeSeries2D
        ? ctSettings_.timeSeriesPrefix
        : (flat ? ctSettings_.flatPrefix : ctSettings_.tomoPrefix);
    item.filePath = kind == CtFrameKind::Cor180
        ? QDir(ctSettings_.savePath).filePath(ctSettings_.reconConfig.io.filePattern180)
        : numberedPath(ctSettings_.savePath, savePrefix,
            ctSettings_.padding, fileIndex, ctSettings_.extension);
    if (mosaicFormalMode_) {
        item.captureTimeMs=frame.timestampMs>0 ? frame.timestampMs : QDateTime::currentMSecsSinceEpoch();
        item.rawIndex=frame.frameIndex;
        // DCAM numbers the first frame from zero. Simulators may have no stamp.
        if (frame.deviceFrameNumber > 0 || frame.timingSource == "dcam_camera_timestamp")
            item.deviceNumber = frame.deviceFrameNumber;
    }
    item.bufferLease = materializedFrame.bufferLease;
    item.width = materializedFrame.width;
    item.height = materializedFrame.height;
    item.cvType = materializedFrame.cvType;
    item.strideBytes = materializedFrame.strideBytes;
    if (!item.bufferLease)
    {
        item.ownedImage = std::make_shared<cv::Mat>(materializedFrame.image);
    }
    const qint64 enqueueStartedMs = QDateTime::currentMSecsSinceEpoch();
    ctWriter_->enqueue(item);
    ctFrameEnqueueMs_ += std::max<qint64>(0, QDateTime::currentMSecsSinceEpoch() - enqueueStartedMs);
    ctLastFrameEnqueuedMs_ = QDateTime::currentMSecsSinceEpoch();
    ++ctFrameSavedCount_;
    updateCtProgressUi();

    if (kind == CtFrameKind::Cor180)
    {
        QJsonObject corFrame;
        corFrame["RAW_FRAME_INDEX"] = static_cast<double>(frame.frameIndex);
        corFrame["DEVICE_FRAME_NUMBER"] = static_cast<double>(frame.deviceFrameNumber);
        addFrameClock(corFrame, frame.timingSource, frame.bofTimestampNs, frame.eofTimestampNs);
        corFrame["FRAME_INDEX"] = frame.logicalIndex;
        corFrame["LOGICAL_INDEX"] = frame.logicalIndex;
        corFrame["ELAPSED_MS"] = frame.elapsedMs;
        corFrame["TIMESTAMP_MS"] = static_cast<double>(frame.timestampMs);
        corFrame["ESTIMATED_ANGLE_DEG"] = ctSettings_.logicalBeginningAngleDeg + 180.0;
        corFrame["FILE"] = ctSettings_.reconConfig.io.filePattern180;
        corFrame["ACQUISITION_STRATEGY"] = flyEndpointReference
            ? QStringLiteral("in_stream_endpoint")
            : QStringLiteral("stationary_post_projection_endpoint");
        if (flyEndpointReference)
        {
            // Reverse reference arrives first; validate both endpoints once the sweep is complete.
            corFrame["ENDPOINT_VERIFIED"] = false;
            --ctPendingFrameBatchRemaining_;
            ++ctFlyContinuousFramesReceived_;
            appendLog(QStringLiteral("CT Fly COR 180 captured in-stream: device frame %1, logical index %2, elapsed %3 ms.")
                .arg(frame.deviceFrameNumber)
                .arg(frame.logicalIndex)
                .arg(frame.elapsedMs, 0, 'f', 6));
        }
        else
        {
            --ctPendingFrameBatchRemaining_;
            appendLog(QStringLiteral("CT Step COR 180 captured after the formal projection range."));
        }
        ctCor180Frame_ = corFrame;
        if (flyEndpointReference && ctFlyFrames_.size() == ctSettings_.projectionCount)
            validateCtFlyEndpoints();
        ctWaitingForFrame_ = flyEndpointReference && ctPendingFrameBatchRemaining_ > 0;
        ctCorReferencePending_ = false;
        ctCorReferenceCaptured_ = true;
        ctStatusLabel_->setText(QStringLiteral("COR 180 saved"));
        return;
    }

    if (flat)
    {
        ++ctFlatIndex_;
        --ctFlatFramesRemaining_;
        --ctPendingFrameBatchRemaining_;
        if (ctFlatFramesRemaining_ <= 0 || ctPendingFrameBatchRemaining_ <= 0)
        {
            ctWaitingForFrame_ = false;
        }
        return;
    }
    if (ctSettings_.mode == CtAcquisitionMode::FlyScan)
    {
        const int logicalIndex = ctProjectionIndex_;
        const double angleStep = 180.0 / static_cast<double>(std::max(1, ctSettings_.projectionCount));
        QJsonObject flyFrame;
        flyFrame["RAW_FRAME_INDEX"] = static_cast<double>(frame.frameIndex);
        flyFrame["DEVICE_FRAME_NUMBER"] = static_cast<double>(frame.deviceFrameNumber);
        addFrameClock(flyFrame, frame.timingSource, frame.bofTimestampNs, frame.eofTimestampNs);
        flyFrame["FRAME_INDEX"] = frame.logicalIndex >= 0 ? static_cast<double>(frame.logicalIndex) : static_cast<double>(logicalIndex);
        flyFrame["LOGICAL_INDEX"] = logicalIndex;
        flyFrame["ELAPSED_MS"] = frame.elapsedMs;
        flyFrame["TIMESTAMP_MS"] = static_cast<double>(frame.timestampMs);
        flyFrame["ESTIMATED_ANGLE_DEG"] = ctSettings_.logicalBeginningAngleDeg
            + static_cast<double>(fileIndex - 1) * angleStep;
        flyFrame["FILE_INDEX"] = fileIndex;
        ctFlyFrames_.append(flyFrame);
        --ctPendingFrameBatchRemaining_;
        ++ctProjectionIndex_;
        ++ctFlyContinuousFramesReceived_;
        ctStatusLabel_->setText(QStringLiteral("Fly Tomo %1/%2")
            .arg(std::min(ctProjectionIndex_, ctSettings_.projectionCount))
            .arg(ctSettings_.projectionCount));
        if (ctSettings_.reverseAngle && ctSettings_.autoCor && ctProjectionIndex_ == ctSettings_.projectionCount)
            validateCtFlyEndpoints();
        if (ctProjectionIndex_ >= ctSettings_.projectionCount && (!ctSettings_.autoCor || ctSettings_.reverseAngle))
        {
            ctWaitingForFrame_ = false;
        }
        return;
    }
    if (ctSettings_.mode == CtAcquisitionMode::TimeSeries2D)
    {
        const int logicalIndex = ctProjectionIndex_;
        QJsonObject frameObj;
        frameObj["RAW_FRAME_INDEX"] = static_cast<double>(frame.frameIndex);
        frameObj["DEVICE_FRAME_NUMBER"] = static_cast<double>(frame.deviceFrameNumber);
        addFrameClock(frameObj, frame.timingSource, frame.bofTimestampNs, frame.eofTimestampNs);
        frameObj["FRAME_INDEX"] = frame.logicalIndex >= 0 ? static_cast<double>(frame.logicalIndex) : static_cast<double>(logicalIndex);
        frameObj["LOGICAL_INDEX"] = logicalIndex;
        frameObj["ELAPSED_MS"] = frame.elapsedMs;
        frameObj["TIMESTAMP_MS"] = static_cast<double>(frame.timestampMs);
        frameObj["FILE_INDEX"] = fileIndex;
        ctTimeSeriesFrames_.append(frameObj);
        --ctPendingFrameBatchRemaining_;
        ++ctProjectionIndex_;
        ctStatusLabel_->setText(QStringLiteral("2D %1/%2")
            .arg(std::min(ctProjectionIndex_, ctSettings_.projectionCount))
            .arg(ctSettings_.projectionCount));
        if (ctProjectionIndex_ >= ctSettings_.projectionCount)
        {
            ctWaitingForFrame_ = false;
        }
        return;
    }
    ctWaitingForFrame_ = false;
    --ctPendingFrameBatchRemaining_;
    ++ctProjectionIndex_;
    ctProjectionNeedsMove_ = true;
}

bool MainWindow::validateCtFlyEndpoints()
{
    const QJsonObject* zero = nullptr;
    for (const auto& f : ctFlyFrames_)
        if (f.value("FILE_INDEX").toInt() == 1) { zero = &f; break; }
    const qint64 expected = (ctSettings_.reverseAngle ? -1LL : 1LL)
        * ctSettings_.projectionCount * std::max(1, ctSettings_.rawFrameStride);
    bool valid = zero && !ctCor180Frame_.isEmpty() && ctFlyFrames_.size() == ctSettings_.projectionCount;
    if (valid) {
        const qint64 actual = static_cast<qint64>(ctCor180Frame_.value("DEVICE_FRAME_NUMBER").toDouble())
            - static_cast<qint64>(zero->value("DEVICE_FRAME_NUMBER").toDouble());
        ctCor180Frame_["DEVICE_FRAME_OFFSET_FROM_0"] = static_cast<double>(actual);
        ctCor180Frame_["BOF_OFFSET_MS_FROM_0"] = (ctCor180Frame_.value("BOF_TIMESTAMP_NS").toDouble()
            - zero->value("BOF_TIMESTAMP_NS").toDouble()) / 1000000.0;
        valid = actual == expected;
    }
    ctCor180Frame_["EXPECTED_RAW_FRAME_OFFSET"] = static_cast<double>(expected);
    ctCor180Frame_["ENDPOINT_VERIFIED"] = valid;
    if (!valid) {
        ctPendingFinishErrorMessage_ = QStringLiteral("Fly endpoint validation failed: missing frames or wrong signed device-frame offset (expected %1).") .arg(expected);
        if (cameraWorker_) QMetaObject::invokeMethod(cameraWorker_, "stopCapture", Qt::DirectConnection);
        if (kohzuController_) QMetaObject::invokeMethod(kohzuController_, "stopAllAxes", Qt::QueuedConnection);
    }
    return valid;
}

void MainWindow::handleContinuousFrameBatch(const QVector<ContinuousFrameMetadata>& frames, bool ok, const QString& message)
{
    if (!ctRunning_ || (ctSettings_.mode != CtAcquisitionMode::FlyScan
        && ctSettings_.mode != CtAcquisitionMode::TimeSeries2D))
    {
        return;
    }

    ctFrameSavedCount_ = ctContinuousFrameBaseCount_ + frames.size();
    for (const ContinuousFrameMetadata& metadata : frames)
    {
        const int frameWidth = metadata.width;
        const int frameHeight = metadata.height;
        if (frameWidth > 0 && frameHeight > 0)
        {
            if (!actualCtImageSizeKnown_)
            {
                actualCtImageWidth_ = frameWidth;
                actualCtImageHeight_ = frameHeight;
                actualCtImageSizeKnown_ = true;
                appendLog(QStringLiteral("CT actual frame size locked to %1x%2 from continuous frame.")
                    .arg(frameWidth).arg(frameHeight));
            }
            else if (frameWidth != actualCtImageWidth_ || frameHeight != actualCtImageHeight_)
            {
                ctPendingFinishErrorMessage_ = QStringLiteral("CT continuous frame size changed from %1x%2 to %3x%4.")
                    .arg(actualCtImageWidth_).arg(actualCtImageHeight_).arg(frameWidth).arg(frameHeight);
            }
        }
        if (metadata.cor180)
        {
            QJsonObject corFrame;
            corFrame["RAW_FRAME_INDEX"] = static_cast<double>(metadata.rawFrameIndex);
            corFrame["DEVICE_FRAME_NUMBER"] = static_cast<double>(metadata.deviceFrameNumber);
            addFrameClock(corFrame, metadata.timingSource, metadata.bofTimestampNs, metadata.eofTimestampNs);
            corFrame["FRAME_INDEX"] = metadata.logicalIndex;
            corFrame["LOGICAL_INDEX"] = metadata.logicalIndex;
            corFrame["ELAPSED_MS"] = metadata.elapsedMs;
            corFrame["TIMESTAMP_MS"] = static_cast<double>(metadata.timestampMs);
            corFrame["ESTIMATED_ANGLE_DEG"] = ctSettings_.logicalBeginningAngleDeg + 180.0;
            corFrame["FILE"] = ctSettings_.reconConfig.io.filePattern180;
            corFrame["ACQUISITION_STRATEGY"] = QStringLiteral("in_stream_endpoint");
            corFrame["ENDPOINT_VERIFIED"] = false;
            ctCor180Frame_ = corFrame;
            ctCorReferenceCaptured_ = true;
            continue;
        }

        if (ctSettings_.mode == CtAcquisitionMode::FlyScan)
        {
            const int logicalIndex = static_cast<int>(ctFlyFrames_.size());
            const double angleStep = 180.0 / static_cast<double>(std::max(1, ctSettings_.projectionCount));
            QJsonObject flyFrame;
            flyFrame["RAW_FRAME_INDEX"] = static_cast<double>(metadata.rawFrameIndex);
            flyFrame["DEVICE_FRAME_NUMBER"] = static_cast<double>(metadata.deviceFrameNumber);
            addFrameClock(flyFrame, metadata.timingSource, metadata.bofTimestampNs, metadata.eofTimestampNs);
            flyFrame["FRAME_INDEX"] = metadata.logicalIndex;
            flyFrame["LOGICAL_INDEX"] = logicalIndex;
            flyFrame["ELAPSED_MS"] = metadata.elapsedMs;
            flyFrame["TIMESTAMP_MS"] = static_cast<double>(metadata.timestampMs);
            flyFrame["ESTIMATED_ANGLE_DEG"] = ctSettings_.logicalBeginningAngleDeg
                + static_cast<double>(metadata.fileIndex - 1) * angleStep;
            flyFrame["FILE_INDEX"] = metadata.fileIndex;
            ctFlyFrames_.append(flyFrame);
        }
        else
        {
            QJsonObject frameObj;
            frameObj["RAW_FRAME_INDEX"] = static_cast<double>(metadata.rawFrameIndex);
            frameObj["DEVICE_FRAME_NUMBER"] = static_cast<double>(metadata.deviceFrameNumber);
            addFrameClock(frameObj, metadata.timingSource, metadata.bofTimestampNs, metadata.eofTimestampNs);
            frameObj["FRAME_INDEX"] = metadata.logicalIndex;
            frameObj["LOGICAL_INDEX"] = metadata.logicalIndex;
            frameObj["ELAPSED_MS"] = metadata.elapsedMs;
            frameObj["TIMESTAMP_MS"] = static_cast<double>(metadata.timestampMs);
            frameObj["FILE_INDEX"] = metadata.fileIndex;
            ctTimeSeriesFrames_.append(frameObj);
        }
    }

    if (ctSettings_.mode == CtAcquisitionMode::FlyScan)
    {
        ctProjectionIndex_ = ctFlyFrames_.size();
        ctFlyContinuousFramesReceived_ = frames.size();
        if (ok && ctSettings_.autoCor) validateCtFlyEndpoints();
        ctStatusLabel_->setText(QStringLiteral("Fly Tomo %1/%2")
            .arg(std::min(ctProjectionIndex_, ctSettings_.projectionCount))
            .arg(ctSettings_.projectionCount));
    }
    else
    {
        ctProjectionIndex_ = ctTimeSeriesFrames_.size();
        ctStatusLabel_->setText(QStringLiteral("2D %1/%2")
            .arg(std::min(ctProjectionIndex_, ctSettings_.projectionCount))
            .arg(ctSettings_.projectionCount));
    }
    updateCtProgressUi();

    if (!ok && !ctStopRequested_ && ctPendingFinishErrorMessage_.isEmpty())
    {
        ctPendingFinishErrorMessage_ = QStringLiteral("Continuous frame router failed: %1").arg(message);
    }
}

void MainWindow::finishCtAcquisition(bool ok, const QString& message)
{
    if (!ctRunning_)
    {
        return;
    }
    if (!ok && mosaicFormalMode_ && mosaicWriterPending_) {
        // A camera or axis error can arrive ahead of the monitor and writer.
        // Publish the failed scan exactly once, after all accepted frames drain.
        if (!ctStopRequested_) {
            if (ctPendingFinishErrorMessage_.isEmpty()) ctPendingFinishErrorMessage_=message;
            stopCtAcquisition();
        }
        return;
    }
    ctCompletedMs_ = QDateTime::currentMSecsSinceEpoch();
    if (ctWriterFinishRequestedMs_ > 0)
    {
        ctWriterDrainMs_ += std::max<qint64>(0, ctCompletedMs_ - ctWriterFinishRequestedMs_);
        ctWriterFinishRequestedMs_ = 0;
    }
    if (ctCurrentMotorMoveStartedMs_ > 0)
    {
        finishCtMotorTiming(ctPendingMotorAction_);
    }
    if (ctCurrentFrameBatchStartedMs_ > 0)
    {
        ctFrameCaptureMs_ += std::max<qint64>(0, ctCompletedMs_ - ctCurrentFrameBatchStartedMs_);
        ctCurrentFrameBatchStartedMs_ = 0;
    }
    const bool wasReplay = ctReplayRunning_;
    const bool shouldRestoreLive = ok && ctRestoreLiveAfterFinish_ && !mosaicRunning_;
    ctRestoreLiveAfterFinish_ = false;
    if (!shouldRestoreLive)
    {
        ++liveRestoreGeneration_;
    }
    ctRunning_ = false;
    const bool motorNeedsStop = !ok && kohzuController_ && ctSettings_.mode != CtAcquisitionMode::TimeSeries2D;
    const QString recoveryState = ok
        ? QStringLiteral("COMPLETED")
        : (motorNeedsStop ? QStringLiteral("STOPPING") : QStringLiteral("STOPPED"));
    writeCtRecoveryState(ok && mosaicRunning_ ? QStringLiteral("RUNNING") : recoveryState, message);
    ctHardwareStopPending_ = motorNeedsStop || ctRecoveryPending_;
    updateMotorUiEnabled();
    ctReplayRunning_ = false;
    ctMotorSpeedTablesReady_ = false;
    ctMotorSpeedSetupStage_ = 0;
    ctWaitingForFrame_ = false;
    ctWaitingForCaptureFinish_ = false;
    ctWaitingForMotor_ = false;
    ctPendingFrameBatchRemaining_ = 0;
    ctContinuousStartPending_ = false;
    ctContinuousCaptureActive_ = false;
    if (!ok && !wasReplay && !ctStopRequested_)
    {
        if (cameraWorker_)
        {
            QMetaObject::invokeMethod(cameraWorker_, "stopCapture", Qt::DirectConnection);
        }
        if (kohzuController_ && ctSettings_.mode != CtAcquisitionMode::TimeSeries2D)
        {
            QMetaObject::invokeMethod(kohzuController_, "stopAllAxes", Qt::QueuedConnection);
        }
    }
    if (!wasReplay && cameraWorker_)
    {
        QMetaObject::invokeMethod(cameraWorker_, "endPreparedCapture", Qt::QueuedConnection);
    }
    if (ctIdlePollingPausedForCt_ && kohzuController_)
    {
        ctIdlePollingPausedForCt_ = false;
        QMetaObject::invokeMethod(kohzuController_, "setIdlePollingEnabled", Qt::QueuedConnection,
            Q_ARG(bool, true));
    }
    if (!ok && ctContinuousTimingStats_.frameLossDetected)
    {
        ctStatusLabel_->setText(QStringLiteral("Failed: device frame lost"));
        ctStatusLabel_->setStyleSheet(QStringLiteral("color:#b00020; font-weight:600;"));
        appendLog(QStringLiteral("FATAL device frame loss: previous=%1, current=%2, missing=%3. Acquisition stopped.")
            .arg(ctContinuousTimingStats_.previousDeviceFrame)
            .arg(ctContinuousTimingStats_.currentDeviceFrame)
            .arg(ctContinuousTimingStats_.missingDeviceFrames));
    }
    else
    {
        ctStatusLabel_->setText(ok ? QStringLiteral("Completed") : QStringLiteral("Failed"));
        ctStatusLabel_->setStyleSheet(ok ? QStringLiteral("color:#1b7f3a;") : QStringLiteral("color:#b00020;"));
    }
    if (ctProgressTimer_)
    {
        ctProgressTimer_->stop();
    }
    updateCtProgressUi();
    if (ok && ctProgressBar_)
    {
        ctProgressBar_->setValue(ctProgressBar_->maximum());
    }
    if (!ok)
    {
        ctWriterStartedMs_ = 0;
    }
    ctStartButton_->setEnabled(true);
    ctStopButton_->setEnabled(false);
    cameraLiveRunning_ = false;
    cameraLiveButton_->setText(QStringLiteral("Open Live"));
    cameraSnapButton_->setEnabled(true);
    cameraLiveButton_->setEnabled(true);
    cameraApplyRoiButton_->setEnabled(true);
    cameraResetRoiButton_->setEnabled(true);
    cameraExposureSpin_->setEnabled(true);
    cameraExposureUnitCombo_->setEnabled(true);
    cameraRoiXSpin_->setEnabled(true);
    cameraRoiYSpin_->setEnabled(true);
    cameraRoiWidthSpin_->setEnabled(true);
    cameraRoiHeightSpin_->setEnabled(true);
    ctBeginningAngleSpin_->setEnabled(true);
    if (ctModeTabs_) { ctModeTabs_->setEnabled(true); }
    ctSavePathEdit_->setEnabled(true);
    ctProjectionNumSpin_->setEnabled(true);
    updateCtModeUiState();
    ctTiffThreadsSpin_->setEnabled(true);
    if (ctFlyAllowedBlurSpin_) { ctFlyAllowedBlurSpin_->setEnabled(true); }
    if (ctTimeSeriesRawFrameStrideSpin_) { ctTimeSeriesRawFrameStrideSpin_->setEnabled(true); }
    updateCtModeUiState();
    updateCtFlyDerivedParams();
    writeCtManifest(ok, ok ? QString() : message);
    const qint64 totalMs = ctAcquisitionStartedMs_ > 0
        ? std::max<qint64>(0, ctCompletedMs_ - ctAcquisitionStartedMs_)
        : 0;
    const qint64 motionExposureMs = std::max<qint64>(0, totalMs - ctWriterDrainMs_);
    const QString timingText = QStringLiteral("CT timing: total=%1 s, motion+exposure=%2 s, writer drain=%3 s, frames=%4, motor=%5 s (R=%6 s/%7, Y=%8 s/%9), camera=%10 s/%11 batches, enqueue=%12 s.")
        .arg(formatCtSeconds(totalMs))
        .arg(formatCtSeconds(motionExposureMs))
        .arg(formatCtSeconds(ctWriterDrainMs_))
        .arg(ctFrameSavedCount_)
        .arg(formatCtSeconds(ctMotorMoveMs_))
        .arg(formatCtSeconds(ctRMoveMs_))
        .arg(ctRMoveCount_)
        .arg(formatCtSeconds(ctYMoveMs_))
        .arg(ctYMoveCount_)
        .arg(formatCtSeconds(ctFrameCaptureMs_))
        .arg(ctFrameBatchCount_)
        .arg(formatCtSeconds(ctFrameEnqueueMs_));
    appendLog(timingText);
    appendLog(ok ? QStringLiteral("CT acquisition completed.") : QStringLiteral("CT acquisition failed/stopped: %1").arg(message));
    if (ok && !mosaicRunning_ && ctSettings_.mode != CtAcquisitionMode::TimeSeries2D)
    {
        enqueueCtReconJob();
        refreshReconQueue();
        startNextQueuedReconstruction();
        if (wasReplay && !ctReplayJobQueue_.isEmpty())
        {
            QTimer::singleShot(250, this, &MainWindow::startInternalCtReplay);
        }
    }
    ctPendingFinishErrorMessage_.clear();
    if (mosaicFormalMode_) finishMosaicFormalTile(ok, message);

    if (shouldRestoreLive && !shuttingDown_ && !cameraLiveRunning_ && cameraWorker_)
    {
        const int restoreGeneration = ++liveRestoreGeneration_;
        QTimer::singleShot(500, this, [this, restoreGeneration]() {
            if (!shuttingDown_
                && restoreGeneration == liveRestoreGeneration_
                && !cameraLiveRunning_
                && !ctRunning_)
            {
                toggleCameraLivePreview();
            }
        });
    }
}

void MainWindow::writeCtManifest(bool completed, const QString& errorMessage)
{
    if (ctManifestPath_.isEmpty())
    {
        return;
    }
    QJsonObject root;
    root["TYPE"] = "CT_STREAM_SCAN_MANIFEST";
    root["VERSION"] = 4;
    root["COMPLETED"] = completed;
    root["ERROR"] = errorMessage;
    QString failureCode;
    if (!completed && ctContinuousTimingStats_.frameLossDetected)
    {
        failureCode = QStringLiteral("DeviceFrameLoss");
    }
    else if (!completed && ctStopRequested_ && ctPendingFinishErrorMessage_.isEmpty())
    {
        failureCode = QStringLiteral("UserStopped");
    }
    else if (!completed && !errorMessage.isEmpty()
        && errorMessage != QStringLiteral("CT acquisition running."))
    {
        failureCode = QStringLiteral("AcquisitionFailed");
    }
    root["FAILURE_CODE"] = failureCode;
    if (mosaicFormalMode_ && !mosaicBeamReport_.isEmpty()) {
        root["BEAM_QUALITY"]=mosaicBeamReport_;
        const auto status=mosaicBeamReport_.value("STATUS").toString();
        if (status!="OK" && status!="EMPTY") root["FAILURE_CODE"]="BeamQuality_"+status;
    }
    root["CREATED_AT"] = QDateTime::currentDateTime().toString(Qt::ISODate);
    if (mosaicFormalMode_ && !mosaicFormalTiles_.isEmpty())
    {
        root["MOSAIC_EXPERIMENT_ID"]=mosaicFormalRecord_.value("EXPERIMENT_ID");
        root["MOSAIC_FORMAL_TILE"] = mosaicFormalTiles_.last();
        root["MOSAIC_FORMAL_ROOT"] = mosaicRoot_;
    }

    QJsonObject acq;
    const QString modeText = ctSettings_.mode == CtAcquisitionMode::FlyScan
        ? QStringLiteral("FlyScan")
        : (ctSettings_.mode == CtAcquisitionMode::TimeSeries2D ? QStringLiteral("TimeSeries2D") : QStringLiteral("StepAndShoot"));
    acq["MODE"] = modeText;
        acq["BEGINNING_ANGLE_DEG"] = ctSettings_.logicalBeginningAngleDeg;
        acq["MOTOR_START_ANGLE_DEG"] = ctSettings_.beginningAngleDeg;
        acq["MOTOR_END_ANGLE_DEG"] = ctSettings_.beginningAngleDeg
            + (ctSettings_.reverseAngle ? -180.0 : 180.0);
        acq["SCAN_DIRECTION"] = ctSettings_.reverseAngle ? QStringLiteral("reverse") : QStringLiteral("forward");
        acq["FILE_ORDER"] = ctSettings_.reverseAngle ? QStringLiteral("descending_motor_to_ascending_logical") : QStringLiteral("ascending");
    acq["END_ANGLE_DEG"] = ctSettings_.logicalBeginningAngleDeg + 180.0;
    acq["ANGLE_STEP_DEG"] = 180.0 / static_cast<double>(std::max(1, ctSettings_.projectionCount));
    acq["PROJECTION_COUNT"] = ctSettings_.projectionCount;
    acq["FRAME_COUNT"] = ctSettings_.projectionCount;
    acq["TOTAL_ANGLE_DEG"] = 180.0;
    if (ctSettings_.mode == CtAcquisitionMode::FlyScan)
    {
        acq["FLY_SPEED_DEG_PER_S"] = ctSettings_.flySpeedDegPerSec;
        acq["LEAD_ANGLE_DEG"] = ctSettings_.flyLeadAngleDeg;
        acq["FRAME_INTERVAL_MS"] = ctSettings_.flyFrameIntervalMs;
        acq["RAW_FRAME_PERIOD_MS"] = ctSettings_.rawFramePeriodMs;
        acq["RAW_FRAME_RATE_FPS"] = ctSettings_.rawFrameRateFps;
        acq["RAW_FRAME_STRIDE"] = ctSettings_.rawFrameStride;
        acq["TIMING_SOURCE"] = ctSettings_.timingSource;
        acq["EXPOSURE_MS"] = exposureMsFromSettings(ctSettings_.camera);
        acq["SCAN_TIME_S"] = ctSettings_.flyScanTimeS;
        acq["LEAD_MARGIN_DEG"] = kCtFlyLeadMarginDeg;
        acq["FIRST_KEEP_DELAY_MS"] = ctFlyFirstKeepDelayMs_;
        acq["RAW_FRAME_PLAN"] = ctFlyRawFramePlan_;
        acq["FLY_START_ANGLE_DEG"] = ctFlyLeadStart(ctSettings_);
        acq["FLY_END_ANGLE_DEG"] = ctFlySweepEnd(ctSettings_);
        acq["INTERVAL_STRATEGY"] = QStringLiteral("device_frame_stride");
        acq["ANGLE_MODEL"] = QStringLiteral("constant_motor_speed_device_frame_stride");
    }
    if (ctSettings_.mode == CtAcquisitionMode::TimeSeries2D)
    {
        acq["FRAME_INTERVAL_MS"] = ctSettings_.timeSeriesFrameIntervalMs;
        acq["RAW_FRAME_PERIOD_MS"] = ctSettings_.rawFramePeriodMs;
        acq["RAW_FRAME_RATE_FPS"] = ctSettings_.rawFrameRateFps;
        acq["RAW_FRAME_STRIDE"] = ctSettings_.rawFrameStride;
        acq["TIMING_SOURCE"] = ctSettings_.timingSource;
        acq["EXPOSURE_MS"] = exposureMsFromSettings(ctSettings_.camera);
        acq["INTERVAL_STRATEGY"] = ctContinuousIntervalStrategy_;
        acq["INTERVAL_FALLBACK_REASON"] = ctContinuousIntervalFallbackReason_;
        acq["SAVED_FRAME_NUMBER_MODEL"] = QStringLiteral("first + k*RAW_FRAME_STRIDE");
        acq["ANGLE_MODEL"] = QStringLiteral("none_fixed_position_time_series");
    }
    acq["FLAT_GAP"] = ctSettings_.flatGap;
    acq["FLAT_MOVE_DISTANCE_UM"] = ctSettings_.flatMoveDistanceUm;
    acq["FLAT_NUM"] = ctSettings_.flatCount;
    acq["EXPOSURE_MS"] = exposureMsFromSettings(ctSettings_.camera);
    if (mosaicFormalMode_) acq["PIXEL_UM"] = mosaicFormalRecord_.value("CONFIG").toObject().value("PIXEL_UM");
    acq["IMAGE_WIDTH"] = actualCtImageSizeKnown_ ? actualCtImageWidth_ : ctSettings_.camera.roiWidth;
    acq["IMAGE_HEIGHT"] = actualCtImageSizeKnown_ ? actualCtImageHeight_ : ctSettings_.camera.roiHeight;
    acq["REQUESTED_ROI_WIDTH"] = ctSettings_.camera.roiWidth;
    acq["REQUESTED_ROI_HEIGHT"] = ctSettings_.camera.roiHeight;
    acq["ACTUAL_FRAME_SIZE_CONFIRMED"] = actualCtImageSizeKnown_;
    acq["COR_REFERENCE_CAPTURED"] = ctCorReferenceCaptured_;
    acq["COR_REFERENCE_0_FILE"] = ctSettings_.reconConfig.io.filePattern0;
    acq["COR_REFERENCE_180_FILE"] = ctSettings_.reconConfig.io.filePattern180;
    acq["COR_REFERENCE_0_SOURCE"] = QStringLiteral("first_formal_projection");
    acq["COR_REFERENCE_180_STRATEGY"] = ctSettings_.mode == CtAcquisitionMode::FlyScan
        ? QStringLiteral("in_stream_endpoint")
        : QStringLiteral("stationary_post_projection_endpoint");
    acq["FORMAL_PROJECTION_RANGE"] = QStringLiteral("[begin, begin+180)");
    acq["CONTINUOUS_KEPT_FRAME_COUNT"] = ctSettings_.mode == CtAcquisitionMode::FlyScan
        ? ctSettings_.projectionCount + (ctSettings_.autoCor ? 1 : 0)
        : (ctSettings_.mode == CtAcquisitionMode::TimeSeries2D ? ctSettings_.projectionCount : 0);
    root["ACQUISITION"] = acq;
    root["CAMERA"] = pvcamSettingsToJson(ctSettings_.camera);
    if (ctSettings_.mode == CtAcquisitionMode::FlyScan
        || ctSettings_.mode == CtAcquisitionMode::TimeSeries2D)
    {
        QJsonObject calibration;
        calibration["STATUS"] = timingCalibrationResult_.ok ? QStringLiteral("ready") : QStringLiteral("invalid");
        calibration["SOURCE"] = timingCalibrationResult_.timingSource;
        calibration["ACTUAL_EXPOSURE_MS"] = timingCalibrationResult_.exposureMs;
        const auto& readout = timingCalibrationResult_.readout;
        if (readout.lineUs > 0.0)
        {
            const double spanMs = readout.estimatedRowSpanMs(ctSettings_.camera.roiY, ctSettings_.camera.roiHeight);
            calibration["ORCA_READOUT"] = readout.toJson();
            calibration["ESTIMATED_ROW_SPAN_MS"] = spanMs;
            if (ctSettings_.mode == CtAcquisitionMode::FlyScan)
            {
                calibration["FLY_MOTION_WINDOW_MS"] = timingCalibrationResult_.exposureMs + spanMs;
                calibration["ESTIMATED_ROW_SKEW_DEG"] = ctSettings_.flySpeedDegPerSec * spanMs / 1000.0;
            }
        }
        calibration["METADATA_VERSION"] = timingCalibrationResult_.metadataVersion;
        calibration["SAMPLE_COUNT"] = timingCalibrationResult_.analysis.sampleCount;
        calibration["FIRST_DEVICE_FRAME"] = static_cast<double>(timingCalibrationResult_.analysis.firstFrameNumber);
        calibration["LAST_DEVICE_FRAME"] = static_cast<double>(timingCalibrationResult_.analysis.lastFrameNumber);
        calibration["DROPPED_FRAMES"] = static_cast<double>(timingCalibrationResult_.analysis.droppedFrames);
        calibration["MEAN_PERIOD_MS"] = timingCalibrationResult_.analysis.meanPeriodMs;
        calibration["MEDIAN_PERIOD_MS"] = timingCalibrationResult_.analysis.medianPeriodMs;
        calibration["FITTED_PERIOD_MS"] = timingCalibrationResult_.analysis.fittedPeriodMs;
        calibration["MIN_PERIOD_MS"] = timingCalibrationResult_.analysis.minPeriodMs;
        calibration["MAX_PERIOD_MS"] = timingCalibrationResult_.analysis.maxPeriodMs;
        calibration["STDDEV_MS"] = timingCalibrationResult_.analysis.standardDeviationMs;
        calibration["MAX_PERIOD_DEVIATION_MS"] = timingCalibrationResult_.analysis.maxPeriodDeviationMs;
        calibration["FIRST_HALF_MEAN_PERIOD_MS"] = timingCalibrationResult_.analysis.firstHalfMeanPeriodMs;
        calibration["SECOND_HALF_MEAN_PERIOD_MS"] = timingCalibrationResult_.analysis.secondHalfMeanPeriodMs;
        calibration["MEAN_DRIFT_MS"] = timingCalibrationResult_.analysis.meanDriftMs;
        calibration["MEAN_DRIFT_PERCENT"] = timingCalibrationResult_.analysis.meanDriftPercent;
        calibration["MAX_FIT_RESIDUAL_MS"] = timingCalibrationResult_.analysis.maxFitResidualMs;
        calibration["EXPOSURE_TIMING_AVAILABLE"] = timingCalibrationResult_.analysis.exposureTimingAvailable;
        calibration["MEAN_EXPOSURE_MS"] = timingCalibrationResult_.analysis.meanExposureMs;
        calibration["MIN_EXPOSURE_MS"] = timingCalibrationResult_.analysis.minExposureMs;
        calibration["MAX_EXPOSURE_MS"] = timingCalibrationResult_.analysis.maxExposureMs;
        calibration["MAX_EXPOSURE_DEVIATION_MS"] = timingCalibrationResult_.analysis.maxExposureDeviationMs;
        calibration["RAW_FRAME_RATE_FPS"] = timingCalibrationResult_.analysis.rawFrameRateFps;
        root["TIMING_CALIBRATION"] = calibration;
    }

    QJsonObject io;
    io["COR_REFERENCE_0_FILE"] = ctSettings_.reconConfig.io.filePattern0;
    io["COR_REFERENCE_180_FILE"] = ctSettings_.reconConfig.io.filePattern180;
    root["IO"] = io;
    root["SOFTWARE_VERSION"] = QStringLiteral(CT_STREAM_VERSION);
    const auto logicalFlatGroups = ctLogicalFlatGroups(ctFlatGroups_, ctSettings_.projectionCount, ctSettings_.reverseAngle);
    root["FLAT_GROUPS"] = flatGroupsToJson(logicalFlatGroups);
    if (ctSettings_.mode == CtAcquisitionMode::FlyScan)
    {
        QJsonArray frames;
        for (const QJsonObject& frame : ctFlyFrames_)
        {
            frames.append(frame);
        }
        root["FLY_FRAMES"] = frames;
    }
    if (!ctCor180Frame_.isEmpty())
    {
        root["COR_REFERENCE_180_FRAME"] = ctCor180Frame_;
    }
    if (ctSettings_.mode == CtAcquisitionMode::TimeSeries2D)
    {
        QJsonArray frames;
        for (const QJsonObject& frame : ctTimeSeriesFrames_)
        {
            frames.append(frame);
        }
        root["TIME_SERIES_FRAMES"] = frames;
    }

    QJsonObject motor;
    motor["R_AXIS"] = ctSettings_.rAxis;
    motor["R_PULSE_PER_DEG"] = ctSettings_.rPulsePerDeg;
    motor["Y_AXIS"] = ctSettings_.yAxis;
    motor["Y_PULSE_PER_UM"] = ctSettings_.yPulsePerUm;
    root["MOTOR"] = motor;

    const qint64 nowMs = QDateTime::currentMSecsSinceEpoch();
    const qint64 effectiveEndMs = ctCompletedMs_ > 0 ? ctCompletedMs_ : nowMs;
    const qint64 totalMs = ctAcquisitionStartedMs_ > 0
        ? std::max<qint64>(0, effectiveEndMs - ctAcquisitionStartedMs_)
        : 0;
    const qint64 pendingMotorMs = ctCurrentMotorMoveStartedMs_ > 0
        ? std::max<qint64>(0, nowMs - ctCurrentMotorMoveStartedMs_)
        : 0;
    const qint64 pendingFrameBatchMs = ctCurrentFrameBatchStartedMs_ > 0
        ? std::max<qint64>(0, nowMs - ctCurrentFrameBatchStartedMs_)
        : 0;
    const qint64 writerDrainMs = ctWriterDrainMs_ + ((ctWriterFinishRequestedMs_ > 0)
        ? std::max<qint64>(0, nowMs - ctWriterFinishRequestedMs_)
        : 0);
    const qint64 motorMs = ctMotorMoveMs_ + pendingMotorMs;
    const qint64 frameCaptureMs = ctFrameCaptureMs_ + pendingFrameBatchMs;
    const qint64 motionExposureMs = std::max<qint64>(0, totalMs - writerDrainMs);
    QJsonObject timing;
    timing["STARTED_AT"] = ctAcquisitionStartedMs_ > 0
        ? QDateTime::fromMSecsSinceEpoch(ctAcquisitionStartedMs_).toString(Qt::ISODate)
        : QString();
    timing["FINISHED_AT"] = completed
        ? QDateTime::fromMSecsSinceEpoch(effectiveEndMs).toString(Qt::ISODate)
        : QString();
    addTimingMs(timing, QStringLiteral("TOTAL"), totalMs);
    addTimingMs(timing, QStringLiteral("MOTION_EXPOSURE"), motionExposureMs);
    addTimingMs(timing, QStringLiteral("PREPARED_SETUP"), ctPreparedSetupMs_);
    addTimingMs(timing, QStringLiteral("MOTOR_TOTAL"), motorMs);
    addTimingMs(timing, QStringLiteral("R_MOTOR"), ctRMoveMs_);
    addTimingMs(timing, QStringLiteral("Y_MOTOR"), ctYMoveMs_);
    addTimingMs(timing, QStringLiteral("CAMERA_CAPTURE"), frameCaptureMs);
    addTimingMs(timing, QStringLiteral("FRAME_ENQUEUE"), ctFrameEnqueueMs_);
    addTimingMs(timing, QStringLiteral("WRITER_DRAIN"), writerDrainMs);
    timing["FRAME_COUNT"] = ctFrameSavedCount_;
    timing["TOMO_COUNT_SAVED"] = ctProjectionIndex_;
    timing["FLAT_COUNT_SAVED"] = ctFlatIndex_;
    timing["COR180_SAVED"] = ctCorReferenceCaptured_;
    timing["CONTINUOUS_RAW_FRAMES"] = static_cast<double>(ctContinuousRawFrames_);
    timing["CONTINUOUS_DISCARDED_FRAMES"] = static_cast<double>(ctContinuousDiscardedFrames_);
    timing["CONTINUOUS_DEVICE_DROPPED_FRAMES"] = static_cast<double>(ctContinuousDeviceDroppedFrames_);
    timing["CONTINUOUS_DUPLICATE_NOTIFICATIONS"] = static_cast<double>(ctContinuousTimingStats_.duplicateNotifications);
    timing["RAW_BASELINE_PERIOD_MS"] = ctContinuousTimingStats_.baselinePeriodMs;
    timing["RAW_OVERALL_PERIOD_MS"] = ctContinuousTimingStats_.overallPeriodMs;
    timing["RAW_OVERALL_FRAME_RATE_FPS"] = ctContinuousTimingStats_.overallFrameRateFps;
    timing["RAW_ROLLING_PERIOD_FINAL_MS"] = ctContinuousTimingStats_.rollingPeriodMs;
    timing["RAW_ROLLING_FRAME_RATE_FINAL_FPS"] = ctContinuousTimingStats_.rollingFrameRateFps;
    timing["RAW_ROLLING_DRIFT_FINAL_PERCENT"] = ctContinuousTimingStats_.rollingDriftPercent;
    timing["RAW_MIN_INTERVAL_MS"] = ctContinuousTimingStats_.minIntervalMs;
    timing["RAW_MAX_INTERVAL_MS"] = ctContinuousTimingStats_.maxIntervalMs;
    timing["RAW_MAX_INTERVAL_DEVIATION_MS"] = ctContinuousTimingStats_.maxIntervalDeviationMs;
    timing["RAW_FINAL_PHASE_ERROR_MS"] = ctContinuousTimingStats_.currentPhaseErrorMs;
    timing["RAW_MAX_ABS_PHASE_ERROR_MS"] = ctContinuousTimingStats_.maxAbsPhaseErrorMs;
    timing["RAW_FITTED_PERIOD_MS"] = ctContinuousTimingStats_.fittedPeriodMs;
    timing["RAW_FIRST_HALF_MEAN_PERIOD_MS"] = ctContinuousTimingStats_.firstHalfMeanPeriodMs;
    timing["RAW_SECOND_HALF_MEAN_PERIOD_MS"] = ctContinuousTimingStats_.secondHalfMeanPeriodMs;
    timing["RAW_MEAN_DRIFT_MS"] = ctContinuousTimingStats_.meanDriftMs;
    timing["RAW_MEAN_DRIFT_PERCENT"] = ctContinuousTimingStats_.meanDriftPercent;
    timing["RAW_MAX_FIT_RESIDUAL_MS"] = ctContinuousTimingStats_.maxFitResidualMs;
    timing["DEVICE_FRAME_LOSS_DETECTED"] = ctContinuousTimingStats_.frameLossDetected;
    timing["DEVICE_FRAME_LOSS_PREVIOUS"] = static_cast<double>(ctContinuousTimingStats_.previousDeviceFrame);
    timing["DEVICE_FRAME_LOSS_CURRENT"] = static_cast<double>(ctContinuousTimingStats_.currentDeviceFrame);
    timing["DEVICE_FRAME_LOSS_MISSING"] = static_cast<double>(ctContinuousTimingStats_.missingDeviceFrames);
    timing["FLY_MAX_ANGLE_TIMING_ERROR_DEG"] = ctSettings_.mode == CtAcquisitionMode::FlyScan
        ? ctSettings_.flySpeedDegPerSec * ctContinuousTimingStats_.maxAbsPhaseErrorMs / 1000.0
        : 0.0;
    timing["FRAME_POOL_CAPACITY"] = ctSettings_.camera.framePoolCapacity;
    timing["FRAME_POOL_PEAK"] = ctFramePoolPeak_;
    timing["PVCAM_RING_CAPACITY"] = ctPvcamRingCapacity_;
    timing["PVCAM_RING_ESTIMATED_UNREAD_FINAL"] = ctPvcamRingEstimatedUnread_;
    timing["PVCAM_RING_ESTIMATED_UNREAD_PEAK"] = ctPvcamRingPeakEstimatedUnread_;
    if (ctSettings_.mode == CtAcquisitionMode::FlyScan)
    {
        timing["FLY_RAW_FRAME_PLAN"] = ctFlyRawFramePlan_;
        timing["FLY_KEPT_TOMO_FRAMES"] = ctFlyFrames_.size();
        timing["FLY_KEPT_TOTAL_FRAMES"] = ctFlyFrames_.size() + (ctCorReferenceCaptured_ ? 1 : 0);
        timing["FLY_COR180_IN_STREAM"] = ctCorReferenceCaptured_;
        timing["FLY_FRAME_INTERVAL_MS"] = ctSettings_.flyFrameIntervalMs;
        timing["FLY_SCAN_TIME_S"] = ctSettings_.flyScanTimeS;
        timing["FLY_SCAN_STARTED_AT"] = ctFlyScanStartedMs_ > 0
            ? QDateTime::fromMSecsSinceEpoch(ctFlyScanStartedMs_).toString(Qt::ISODate)
            : QString();
        timing["FLY_SCAN_FINISHED_AT"] = ctFlyScanFinishedMs_ > 0
            ? QDateTime::fromMSecsSinceEpoch(ctFlyScanFinishedMs_).toString(Qt::ISODate)
            : QString();
    }
    if (ctSettings_.mode == CtAcquisitionMode::TimeSeries2D)
    {
        timing["TIME_SERIES_FRAME_INTERVAL_MS"] = ctSettings_.timeSeriesFrameIntervalMs;
        timing["TIME_SERIES_SAVED_FRAMES"] = ctTimeSeriesFrames_.size();
        timing["INTERVAL_STRATEGY"] = ctContinuousIntervalStrategy_;
        timing["INTERVAL_FALLBACK_REASON"] = ctContinuousIntervalFallbackReason_;
        timing["TIME_SERIES_STARTED_AT"] = ctFlyScanStartedMs_ > 0
            ? QDateTime::fromMSecsSinceEpoch(ctFlyScanStartedMs_).toString(Qt::ISODate)
            : QString();
        timing["TIME_SERIES_FINISHED_AT"] = ctFlyScanFinishedMs_ > 0
            ? QDateTime::fromMSecsSinceEpoch(ctFlyScanFinishedMs_).toString(Qt::ISODate)
            : QString();
    }
    timing["FRAME_BATCH_COUNT"] = ctFrameBatchCount_;
    timing["MOTOR_MOVE_COUNT"] = ctMotorMoveCount_;
    timing["R_MOVE_COUNT"] = ctRMoveCount_;
    timing["Y_MOVE_COUNT"] = ctYMoveCount_;
    timing["AVG_FRAME_CAPTURE_MS"] = ctFrameSavedCount_ > 0
        ? static_cast<double>(frameCaptureMs) / static_cast<double>(ctFrameSavedCount_)
        : 0.0;
    timing["AVG_MOTOR_MOVE_MS"] = ctMotorMoveCount_ > 0
        ? static_cast<double>(motorMs) / static_cast<double>(ctMotorMoveCount_)
        : 0.0;
    timing["AVG_R_MOVE_MS"] = ctRMoveCount_ > 0
        ? static_cast<double>(ctRMoveMs_) / static_cast<double>(ctRMoveCount_)
        : 0.0;
    timing["AVG_Y_MOVE_MS"] = ctYMoveCount_ > 0
        ? static_cast<double>(ctYMoveMs_) / static_cast<double>(ctYMoveCount_)
        : 0.0;
    timing["WRITER_THREADS"] = ctWriterThreads_;
    timing["WRITER_QUEUE_CAPACITY"] = ctWriterQueueCapacity_;
    timing["FRAME_BYTES"] = static_cast<double>(ctWriterFrameBytes_);
    timing["WRITTEN_BYTES_ESTIMATE"] = static_cast<double>(std::max(0, ctFrameSavedCount_))
        * static_cast<double>(std::max<qint64>(0, ctWriterFrameBytes_));
    timing["AVG_WRITE_MIB_PER_S"] = totalMs > 0
        ? (static_cast<double>(std::max(0, ctFrameSavedCount_)) * static_cast<double>(std::max<qint64>(0, ctWriterFrameBytes_)))
            / (1024.0 * 1024.0) / (static_cast<double>(totalMs) / 1000.0)
        : 0.0;
    root["TIMING"] = timing;
    if (writeJsonFileAtomic(ctManifestPath_, root))
    {
        appendLog(QStringLiteral("CT manifest written: %1").arg(ctManifestPath_));
    }
    else
    {
        appendLog(QStringLiteral("Failed to write CT manifest: %1").arg(ctManifestPath_));
    }
}

void MainWindow::freezeMosaicPlan(double sampleY,double period,int stride)
{
    auto &cfg=mosaicSnapshot_;
    cfg.phase.pixelSizeUm=mosaicFormalRecord_.value("CONFIG").toObject().value("PIXEL_UM").toDouble();
    cfg.io.correctionMode=mosaicFormalRecord_.value("FLAT_COUNT").toInt() ? CorrectionMode::Flat : CorrectionMode::None;
    cfg.io.reconMethod=ReconMethod::OfflineFBP;
    cfg.io.saveDepth=SaveDepth::Bit32;
    cfg.io.saveFormat="tiff";
    cfg.preprocess.edgeExtendPx=256;
    cfg.preprocess.taperWidth=0;
    cfg.preprocess.flatGap=mosaicFormalRecord_.value("FLAT_GAP").toInt();
    cfg.preprocess.flatNum=mosaicFormalRecord_.value("FLAT_COUNT").toInt();
    cfg.preprocess.flatGroups.clear();
    cfg.stripe.enable=false;
    cfg.geometry.corAuto=true;
    cfg.geometry.corShift=0;
    cfg.geometry.totalAngles=mosaicFormalRecord_.value("PROJECTION_COUNT").toInt();
    cfg.geometry.volW=cfg.cameraUi.roiWidth;
    cfg.geometry.volH=cfg.cameraUi.roiHeight;
    cfg.geometry.angleOffsetDeg=float(mosaicFormalRecord_.value("BEGINNING_ANGLE_DEG").toDouble());
    recovery::freeze(mosaicFormalRecord_,cfg,reconstructionJobSettings(cfg),sampleY,period,stride);
}

bool MainWindow::enqueueCtReconJob()
{
    const QString outputDir = ctSettings_.reconConfig.io.saveDir;
    if (outputDir.isEmpty())
    {
        appendLog(QStringLiteral("Recon enqueue failed: output directory is empty."));
        return false;
    }
    if (QFileInfo::exists(outputDir) && directoryHasAnyEntries(outputDir))
    {
        appendLog(QStringLiteral("Recon enqueue failed: default Recon directory is not empty: %1").arg(outputDir));
        return false;
    }
    if (!QDir().mkpath(outputDir)) { appendLog("Recon enqueue failed: cannot create " + outputDir); return false; }
    const QString jobPath = QDir(outputDir).filePath(QStringLiteral("reconstruction.json"));
    QJsonObject job;
    job["TYPE"] = "CT_STREAM_RECON_JOB";
    job["VERSION"] = 2;
    job["STATUS"] = "queued";
    job["JOB_SOURCE"] = "CT_ACQUISITION";
    job["CREATED_AT"] = QDateTime::currentDateTime().toString(Qt::ISODate);
    job["PROJECTION_DIR"] = ctSettings_.savePath;
    job["OUTPUT_DIR"] = outputDir;
    job["SCAN_MANIFEST"] = manifestPathForProjectionDir(ctSettings_.savePath);
    job["SOFTWARE_VERSION"] = QStringLiteral(CT_STREAM_VERSION);
    const QJsonObject jobParams = reconstructionJobSettings(ctSettings_.reconConfig);
    job["SETTINGS"] = jobParams;
    if (mosaicFormalMode_ && mosaicFormalRecord_.contains("PLAN_SHA256")) {
        try {
            job=recovery::jobRecord(mosaicRoot_,mosaicFormalRecord_,mosaicFormalTiles_.last(),
                                    QStringLiteral(CT_STREAM_VERSION));
        } catch (const std::exception &e) {
            appendLog(QString::fromUtf8(e.what()));
            return false;
        }
    }
    if (writeJsonFileAtomic(jobPath, job))
    {
        reconQueuePaths_.append(jobPath);
        appendLog(QStringLiteral("Recon job queued: %1").arg(jobPath));
        refreshReconQueue();
        startNextQueuedReconstruction();
        return true;
    }
    else
    {
        appendLog(QStringLiteral("Failed to enqueue recon job: %1").arg(jobPath));
        return false;
    }
}

void MainWindow::enqueueCurrentReconJob()
{
    if (mosaicRunning_) { appendLog("Finish Mosaic acquisition before queueing reconstruction."); return; }
    // Manual recon submission now writes directly beside the selected output
    // directory. The old filesystem queue implementation below is retained
    // only temporarily while this migration is completed; it is unreachable.
    const QString projectionDir = QDir::fromNativeSeparators(watchDirEdit_->text().trimmed());
    if (projectionDir.isEmpty() || !QDir(projectionDir).exists())
    {
        appendLog(QStringLiteral("Queue Current Recon failed: projection directory is unavailable."));
        return;
    }
    const QString manifestPath = manifestPathForProjectionDir(projectionDir);
    QJsonObject manifest;
    QString error;
    if (!readJsonFile(manifestPath, &manifest, &error)
        || !manifest.value(QStringLiteral("COMPLETED")).toBool(false))
    {
        appendLog(QStringLiteral("Queue Current Recon failed: completed scan_manifest.json is required: %1").arg(error));
        return;
    }
    const QString outputDir = QDir::fromNativeSeparators(saveDirEdit_->text().trimmed());
    if (outputDir.isEmpty()) {
        appendLog(QStringLiteral("Queue Current Recon failed: choose a Save Dir."));
        return;
    }
    if (QFileInfo::exists(outputDir) && directoryHasAnyEntries(outputDir))
    {
        appendLog(QStringLiteral("Queue Current Recon failed: output directory is not empty: %1").arg(outputDir));
        return;
    }
    if (!QDir().mkpath(outputDir)) {
        appendLog(QStringLiteral("Queue Current Recon failed: cannot create Save Dir: %1").arg(outputDir));
        return;
    }
    AppConfig cfg = configFromUi();
    const QJsonObject acq = manifest.value(QStringLiteral("ACQUISITION")).toObject();
    cfg.io.watchDir = projectionDir;
    cfg.io.saveDir = outputDir;
    cfg.geometry.totalAngles = acq.value(QStringLiteral("PROJECTION_COUNT")).toInt(cfg.geometry.totalAngles);
    cfg.geometry.volW = acq.value(QStringLiteral("IMAGE_WIDTH")).toInt(cfg.geometry.volW);
    cfg.geometry.volH = acq.value(QStringLiteral("IMAGE_HEIGHT")).toInt(cfg.geometry.volH);
    cfg.geometry.angleOffsetDeg = static_cast<float>(acq.value(QStringLiteral("BEGINNING_ANGLE_DEG")).toDouble(cfg.geometry.angleOffsetDeg));
    cfg.geometry.corAuto = true;
    cfg.geometry.corShift = 0.0f;
    cfg.preprocess.flatGap = acq.value(QStringLiteral("FLAT_GAP")).toInt(cfg.preprocess.flatGap);
    cfg.preprocess.flatNum = acq.value(QStringLiteral("FLAT_NUM")).toInt(cfg.preprocess.flatNum);
    if (cfg.io.reconMethod == ReconMethod::RealTimeFBP)
    {
        cfg.io.reconMethod = ReconMethod::OfflineFBP;
    }
    QJsonObject job;
    job["TYPE"] = QStringLiteral("CT_STREAM_RECON_JOB");
    job["VERSION"] = 2;
    job["STATUS"] = QStringLiteral("queued");
    job["JOB_SOURCE"] = QStringLiteral("MANUAL_QUEUE");
    job["CREATED_AT"] = QDateTime::currentDateTime().toString(Qt::ISODate);
    job["PROJECTION_DIR"] = projectionDir;
    job["OUTPUT_DIR"] = outputDir;
    job["SCAN_MANIFEST"] = manifestPath;
    job["SOFTWARE_VERSION"] = QStringLiteral(CT_STREAM_VERSION);
    job["SETTINGS"] = reconstructionJobSettings(cfg);
    const QString jobPath = QDir(outputDir).filePath(QStringLiteral("reconstruction.json"));
    if (!writeJsonFileAtomic(jobPath, job))
    {
        appendLog(QStringLiteral("Queue Current Recon failed: cannot write %1").arg(jobPath));
        return;
    }
    reconQueuePaths_.append(jobPath);
    appendLog(QStringLiteral("Current reconstruction queued: %1").arg(jobPath));
    refreshReconQueue();
    startNextQueuedReconstruction();
}

void MainWindow::scheduleReconQueueRefresh()
{
    if (reconQueueRefreshTimer_)
    {
        reconQueueRefreshTimer_->start();
    }
}

void MainWindow::refreshReconQueue()
{
    if (!reconQueueList_)
    {
        return;
    }
    const QString selectedPath = reconQueueList_->currentItem()
        ? reconQueueList_->currentItem()->data(Qt::UserRole).toString()
        : QString();
    reconQueueList_->clear();
    for (int index = 0; index < reconQueuePaths_.size(); ++index)
    {
        const QString path = reconQueuePaths_[index];
        QJsonObject job;
        const QString projectionDir = readJsonFile(path, &job)
            ? projectionDirFromJob(job)
            : QString();
        const QString outputDir = job.value(QStringLiteral("OUTPUT_DIR")).toString();
        const QString display = QStringLiteral("%1 / %2")
            .arg(QFileInfo(projectionDir).fileName(), QFileInfo(outputDir).fileName());
        auto* item = new QListWidgetItem(display, reconQueueList_);
        item->setData(Qt::UserRole, path);
        item->setData(Qt::UserRole + 1, index);
        item->setToolTip(QStringLiteral("%1\n%2").arg(projectionDir, outputDir));
        if (path == selectedPath)
        {
            item->setSelected(true);
            reconQueueList_->setCurrentItem(item);
        }
    }
}

void MainWindow::moveSelectedReconQueueJob(int direction)
{
    if (!reconQueueList_ || direction == 0 || !activeQueueJobPath_.isEmpty())
    {
        return;
    }
    QListWidgetItem* selected = reconQueueList_->currentItem();
    if (!selected)
    {
        appendLog(QStringLiteral("Only pending recon jobs can be reordered."));
        return;
    }
    const QString selectedPath = selected->data(Qt::UserRole).toString();
    const int index = selected->data(Qt::UserRole + 1).toInt();
    const int target = index + direction;
    if (index < 0 || target < 0 || target >= reconQueuePaths_.size())
    {
        return;
    }
    reconQueuePaths_.swapItemsAt(index, target);
    refreshReconQueue();
    for (int i = 0; i < reconQueueList_->count(); ++i)
    {
        if (reconQueueList_->item(i)->data(Qt::UserRole).toString() == selectedPath)
        {
            reconQueueList_->setCurrentItem(reconQueueList_->item(i));
            break;
        }
    }
}

void MainWindow::removeSelectedReconQueueJob()
{
    if (!reconQueueList_)
    {
        return;
    }
    QListWidgetItem* selected = reconQueueList_->currentItem();
    if (!selected || !activeQueueJobPath_.isEmpty())
    {
        appendLog(QStringLiteral("Only pending recon jobs can be removed."));
        return;
    }
    const QString sourcePath = selected->data(Qt::UserRole).toString();
    reconQueuePaths_.removeAll(sourcePath);
    appendLog(QStringLiteral("Reconstruction removed from in-memory queue: %1").arg(sourcePath));
    refreshReconQueue();
}

void MainWindow::runLegacyInputValidation()
{
    if (!qEnvironmentVariableIsSet("CT_UI_SMOKE")) return;
    QFile f(qEnvironmentVariable("CT_VALIDATE_RECON_INPUTS"));
    if (!f.open(QIODevice::ReadOnly)) { QCoreApplication::exit(9); return; }
    const auto paths = QJsonDocument::fromJson(f.readAll()).array();
    bool ok = !paths.isEmpty();
    for (const auto &v : paths) ok = startQueuedReconstruction(v.toString()) && ok;
    QFile log(qEnvironmentVariable("CT_UI_SMOKE") + "/input_validation.log");
    if (log.open(QIODevice::WriteOnly)) log.write(logEdit_->toPlainText().toUtf8());
    QCoreApplication::exit(ok ? 0 : 10);
}

void MainWindow::runManualOutputSmoke()
{
    if (!qEnvironmentVariableIsSet("CT_UI_SMOKE")) return;
    const QString root = qEnvironmentVariable("CT_MANUAL_OUTPUT_TEST");
    const QString output = qEnvironmentVariable("CT_MANUAL_OUTPUT_DIR");
    QFile f(QDir(root).filePath("test_config.json"));
    if (!f.open(QIODevice::ReadOnly) || output.isEmpty() || QFileInfo::exists(output)) {
        QCoreApplication::exit(11); return;
    }
    const AppConfig requested = AppConfig::fromJsonObject(QJsonDocument::fromJson(f.readAll()).object());
    applyConfig(requested);
    if (qEnvironmentVariableIsSet("CT_RING_TEST"))
    {
        reconstructionTabs_->setCurrentIndex(0);
        auto* page = qobject_cast<QScrollArea*>(reconstructionTabs_->currentWidget());
        if (!page || !stripeEnableCheck_->isChecked() || !stripeStrengthSpin_->isEnabled()
            || !stripeSigmaSpin_->isEnabled() || !stripeEnableCheck_->isVisibleTo(page)
            || stripeStrengthSpin_->buttonSymbols() != QAbstractSpinBox::NoButtons
            || stripeSigmaSpin_->buttonSymbols() != QAbstractSpinBox::NoButtons
            || configFromUi().stripe.toJsonObject() != requested.stripe.toJsonObject()) {
            QCoreApplication::exit(41); return;
        }
        stripeEnableCheck_->click();
        if (stripeStrengthSpin_->isEnabled() || stripeSigmaSpin_->isEnabled()) {
            QCoreApplication::exit(42); return;
        }
        stripeEnableCheck_->click();
        const QString savedReconMethod = reconMethodCombo_->currentText();
        reconMethodCombo_->setCurrentText(QStringLiteral("RealTimeFBP"));
        QCoreApplication::processEvents();
        if (stripeEnableCheck_->isEnabled() || stripeStrengthSpin_->isEnabled() || stripeSigmaSpin_->isEnabled()) {
            QCoreApplication::exit(43); return;
        }
        reconMethodCombo_->setCurrentText(savedReconMethod);
        QCoreApplication::processEvents();
        if (!stripeEnableCheck_->isEnabled() || !stripeStrengthSpin_->isEnabled() || !stripeSigmaSpin_->isEnabled()) {
            QCoreApplication::exit(44); return;
        }
        page->ensureWidgetVisible(stripeSigmaSpin_);
        page->grab().save(qEnvironmentVariable("CT_UI_SMOKE") + "/ring_controls.png");
    }
    const QString projection = QDir(root).filePath("Tile_0001");
    watchDirEdit_->setText(projection);
    saveDirEdit_->setText(output);
    importScanManifestForUi(projection);
    if (saveDirEdit_->text() != output) { QCoreApplication::exit(12); return; }
    // Both empty and occupied manual outputs must be rejected before job creation.
    saveDirEdit_->clear(); enqueueCurrentReconJob();
    if (!reconQueuePaths_.isEmpty() || controller_.isBusy()) { QCoreApplication::exit(13); return; }
    saveDirEdit_->setText(projection); enqueueCurrentReconJob();
    if (!reconQueuePaths_.isEmpty() || controller_.isBusy()) { QCoreApplication::exit(14); return; }
    saveDirEdit_->setText(output); enqueueCurrentReconJob();
    if (!QFileInfo::exists(QDir(output).filePath("reconstruction.json"))) { QCoreApplication::exit(15); return; }
    const bool testRing = qEnvironmentVariableIsSet("CT_RING_TEST");
    if (testRing) stripeEnableCheck_->setChecked(false); // Verify independence from later edits.
    auto *watch = new QTimer(this);
    connect(watch, &QTimer::timeout, this, [this, output, watch, testRing, requested]() {
        if (controller_.isBusy() || !activeQueueJobPath_.isEmpty() || !reconQueuePaths_.isEmpty()) return;
        watch->stop();
        QJsonObject record;
        const bool ok = readJsonFile(QDir(output).filePath("reconstruction.json"), &record) &&
            record.value("STATUS").toString() == "done" && record.value("OUTPUT_DIR").toString() == output &&
            QDir(output).entryList({"*.json"}, QDir::Files).size() == 1 &&
            (!testRing || (logEdit_->toPlainText().contains(QStringLiteral("Ring removal GROUPED_COLUMN_V1"))
                && record["SETTINGS"].toObject()["STRIPE"].toObject() == requested.stripe.toJsonObject()
                && record["ACTUAL_PARAMETERS"].toObject()["STRIPE"].toObject() == requested.stripe.toJsonObject()
                && record["RING_REMOVAL"].toObject()["APPLIED_ANGLES"].toInt() > 0));
        QFile log(qEnvironmentVariable("CT_UI_SMOKE") + "/manual_output.log");
        if (log.open(QIODevice::WriteOnly)) log.write(logEdit_->toPlainText().toUtf8());
        QCoreApplication::exit(ok ? 0 : 16);
    });
    watch->start(100);
    QTimer::singleShot(60000, this, [] { QCoreApplication::exit(17); });
}

void MainWindow::startNextQueuedReconstruction()
{
    if (mosaicRunning_ && !mosaicFormalMode_) return; // Coverage preview stays isolated; formal CT can reconstruct completed tiles.
    if (!cameraWarmOpenComplete_)
    {
        reconStartDeferredForCameraWarmOpen_ = true;
        writeStartupTrace(QStringLiteral("startNextQueuedReconstruction deferred: camera warm open not complete"));
        return;
    }
    if (cameraWarmOpenCompletedMs_ > 0)
    {
        const qint64 elapsedMs = QDateTime::currentMSecsSinceEpoch() - cameraWarmOpenCompletedMs_;
        if (elapsedMs >= 0 && elapsedMs < kReconQueueCameraSettleMs)
        {
            reconStartDeferredForCameraWarmOpen_ = true;
            const int remainingMs = static_cast<int>(kReconQueueCameraSettleMs - elapsedMs);
            writeStartupTrace(QStringLiteral("startNextQueuedReconstruction deferred: camera settle %1 ms remaining")
                .arg(remainingMs));
            QTimer::singleShot(std::max(1, remainingMs), this, &MainWindow::startNextQueuedReconstruction);
            return;
        }
    }
    if (controller_.isBusy() || !activeQueueJobPath_.isEmpty())
    {
        return;
    }
    if (reconQueuePaths_.isEmpty())
    {
        refreshReconQueue();
        if (mosaicRecoveringJobs_) finishRecoveryQueue();
        return;
    }
    if (qEnvironmentVariableIsSet("CT_UI_SMOKE") && qEnvironmentVariableIsSet("CT_MOSAIC_ACQUISITION_TEST")
        && !qEnvironmentVariableIsSet("CT_MOSAIC_REPLAY_FIXTURE")) {
        const QString path=reconQueuePaths_.first();QJsonObject job;
        if(!readJsonFile(path,&job)){QCoreApplication::exit(31);return;}
        auto started=mosaicFormalRecord_.value("TEST_RECON_STARTED").toArray();
        started.append(QJsonObject{{"PATH",path},{"ACQUIRING",mosaicRunning_},{"CAPTURED",mosaicFormalIndex_}});
        mosaicFormalRecord_["TEST_RECON_STARTED"]=started;
        activeQueueJobPath_=path;activeQueueProjectionDir_=job.value("PROJECTION_DIR").toString();
        activeQueueOutputDir_=job.value("OUTPUT_DIR").toString();activeQueueStartedAt_=QDateTime::currentDateTime().toString(Qt::ISODate);
        job["STATUS"]="running";writeJsonFileAtomic(path,job);setBusy(true);
        QTimer::singleShot(2200,this,[this,path]{
            if(activeQueueJobPath_!=path){QCoreApplication::exit(32);return;}
            auto finished=mosaicFormalRecord_.value("TEST_RECON_FINISHED").toArray();finished.append(path);
            mosaicFormalRecord_["TEST_RECON_FINISHED"]=finished;
            setBusy(false);
            const bool fail=qEnvironmentVariableIsSet("CT_MOSAIC_TEST_RECON_FAIL")&&finished.size()==1;
            finishQueuedReconstruction(!fail,fail?"Simulated reconstruction failure":"Simulated reconstruction complete");
        });return; // Exercise production queue completion, with synthetic worker latency and no GPU use.
    }

    const QString next = reconQueuePaths_.first();
    if (!startQueuedReconstruction(next)) {
        reconQueuePaths_.removeAll(next);
        if (recoveringMosaicJob(next)) {
            mosaicAutoFusionManifest_.clear();
            QTimer::singleShot(0,this,&MainWindow::startNextQueuedReconstruction);
        }
    }
}

bool MainWindow::startQueuedReconstruction(const QString& jobPath)
{
    QJsonObject job;
    QString error;
    if (!readJsonFile(jobPath, &job, &error))
    {
        appendLog(QStringLiteral("Failed to open recon job: %1").arg(error));
        const QJsonObject emptyJob;
        const QString resultPath = writeReconResultJson(jobPath, emptyJob, QStringLiteral("failed"), QStringLiteral("JobParse"),
            QStringLiteral("InvalidJobJson"), error, {}, {}, {}, QDateTime::currentDateTime().toString(Qt::ISODate),
            0.0, 0.0, false, 0.0);
        moveJobToFailed(jobPath, emptyJob, resultPath, QStringLiteral("JobParse"), QStringLiteral("InvalidJobJson"),
            error);
        return false;
    }
    if (!hasSupportedReconMethod(job))
    {
        appendLog("Unsupported reconstruction method. Queue a new OfflineFBP job from the projections: " + jobPath);
        return false;
    }
    QString projectionDir = projectionDirFromJob(job);
    QString outputDir = job.value(QStringLiteral("OUTPUT_DIR")).toString();
    const QString jobSource = job.value(QStringLiteral("JOB_SOURCE")).toString();
    const bool ctAcquisitionJob = jobSource == QStringLiteral("CT_ACQUISITION");
    std::unique_ptr<QLockFile> tileLock;
    if (job.contains("MOSAIC_EXPERIMENT_ID")) {
        auto tile=QFileInfo(jobPath).dir();
        if (!tile.cdUp()) return false;
        tileLock=std::make_unique<QLockFile>(tile.filePath(".mosaic-recon.lock"));
        tileLock->setStaleLockTime(0);
        QJsonObject current;
        if (!ctAcquisitionJob || job["STATUS"]!="queued" ||
            tile!=QDir(projectionDir) || QDir(tile.filePath("Recon"))!=QDir(outputDir) ||
            !tileLock->tryLock(0) || !readJsonFile(jobPath,&current) || current!=job) {
            appendLog("Mosaic reconstruction blocked. Tile is busy, changed or no longer queued: "+jobPath);
            return false;
        }
    }
    if (projectionDir.isEmpty())
    {
        const QString resultPath = writeReconResultJson(jobPath, job, QStringLiteral("failed"), QStringLiteral("JobParse"),
            QStringLiteral("MissingProjectionDir"), QStringLiteral("Recon job has no PROJECTION_DIR."),
            projectionDir, outputDir, {}, QDateTime::currentDateTime().toString(Qt::ISODate),
            0.0, 0.0, false, 0.0);
        moveJobToFailed(jobPath, job, resultPath, QStringLiteral("JobParse"), QStringLiteral("MissingProjectionDir"),
            QStringLiteral("Recon job has no PROJECTION_DIR."));
        return false;
    }
    if (outputDir.isEmpty())
    {
        if (ctAcquisitionJob) outputDir = QDir(projectionDir).filePath(kCtDefaultReconDirName);
        else {
            appendLog("Recon job rejected: OUTPUT_DIR is empty.");
            return false;
        }
    }
    const QString manifestPath = manifestPathForProjectionDir(projectionDir);
    QJsonObject manifest;
    if (!readJsonFile(manifestPath, &manifest, &error))
    {
        const QString resultPath = writeReconResultJson(jobPath, job, QStringLiteral("failed"), QStringLiteral("ManifestLoad"),
            QStringLiteral("ManifestMissing"), error, projectionDir, outputDir, {},
            QDateTime::currentDateTime().toString(Qt::ISODate), 0.0, 0.0, false, 0.0);
        moveJobToFailed(jobPath, job, resultPath, QStringLiteral("ManifestLoad"), QStringLiteral("ManifestMissing"),
            error);
        return false;
    }
    if (!manifest.value(QStringLiteral("COMPLETED")).toBool(false))
    {
        const QString message = QStringLiteral("scan_manifest.json COMPLETED=false.");
        const QString resultPath = writeReconResultJson(jobPath, job, QStringLiteral("failed"), QStringLiteral("ManifestValidate"),
            QStringLiteral("ManifestIncomplete"), QStringLiteral("scan_manifest.json COMPLETED=false."),
            projectionDir, outputDir, {}, QDateTime::currentDateTime().toString(Qt::ISODate),
            0.0, 0.0, false, 0.0);
        moveJobToFailed(jobPath, job, resultPath, QStringLiteral("ManifestValidate"),
            QStringLiteral("ManifestIncomplete"), message);
        return false;
    }

    if (tileLock) {
        try {
            if (job["MOSAIC_EXPERIMENT_ID"]!=manifest["MOSAIC_EXPERIMENT_ID"] ||
                job["MOSAIC_INPUT_SHA256"]!=recovery::inputIdentity(projectionDir,manifest,nullptr,false))
                throw std::runtime_error("Mosaic scan changed after inspection.");
        } catch (const std::exception &e) {
            appendLog("Mosaic cannot start reconstruction: "+QString::fromUtf8(e.what()));
            return false;
        }
    }

    AppConfig cfg = job.contains("MOSAIC_EXPERIMENT_ID") ? AppConfig::defaults() : configFromUi();
    const QJsonObject settings = job.value(QStringLiteral("SETTINGS")).toObject();
    applyJobObjectToConfig(settings.isEmpty() ? job : settings, cfg);
    const QJsonObject io = manifest.value(QStringLiteral("IO")).toObject();
    const QJsonObject acq = manifest.value(QStringLiteral("ACQUISITION")).toObject();
    cfg.io.watchDir = projectionDir;
    cfg.io.saveDir = outputDir.isEmpty() ? QDir(projectionDir).filePath(QStringLiteral("recon")) : outputDir;
    // A completed scan manifest is the source of truth for legacy input
    // naming during offline reconstruction. New acquisitions still write the
    // fixed seven-digit, one-based format above.
    cfg.io.tomoPrefix = io.value(QStringLiteral("TOMO_PREFIX")).toString(kCtTomoPrefix);
    cfg.io.flatPrefix = io.value(QStringLiteral("FLAT_PREFIX")).toString(kCtFlatPrefix);
    cfg.io.darkPrefix = io.value(QStringLiteral("DARK_PREFIX")).toString(kCtDarkPrefix);
    cfg.io.inputPadding = io.value(QStringLiteral("INPUT_PADDING")).toInt(kCtFilePadding);
    cfg.io.inputExt = io.value(QStringLiteral("INPUT_EXT")).toString(kCtFileExtension);
    cfg.io.filePattern0 = io.value(QStringLiteral("FILE_PATTERN_0"))
        .toString(numberedFileName(cfg.io.tomoPrefix, cfg.io.inputPadding, kCtFirstFileIndex, cfg.io.inputExt));
    cfg.io.filePattern180 = io.value(QStringLiteral("FILE_PATTERN_180")).toString(kCtCor180FileName);
    cfg.geometry.totalAngles = acq.value(QStringLiteral("PROJECTION_COUNT")).toInt(cfg.geometry.totalAngles);
    cfg.geometry.volW = acq.value(QStringLiteral("IMAGE_WIDTH")).toInt(cfg.geometry.volW);
    cfg.geometry.volH = acq.value(QStringLiteral("IMAGE_HEIGHT")).toInt(cfg.geometry.volH);
    cfg.geometry.angleOffsetDeg = static_cast<float>(acq.value(QStringLiteral("BEGINNING_ANGLE_DEG")).toDouble(cfg.geometry.angleOffsetDeg));
    Q_UNUSED(ctAcquisitionJob);
    cfg.geometry.corAuto = true;
    cfg.geometry.corShift = 0.0f;
    cfg.preprocess.flatGap = std::max(0, acq.value(QStringLiteral("FLAT_GAP")).toInt(cfg.preprocess.flatGap));
    cfg.preprocess.flatNum = std::max(1, acq.value(QStringLiteral("FLAT_NUM")).toInt(cfg.preprocess.flatNum));
    const QJsonArray manifestFlatGroups = manifest.value(QStringLiteral("FLAT_GROUPS")).toArray();
    if (!manifestFlatGroups.isEmpty())
    {
        cfg.preprocess.flatGroups.clear();
        for (const QJsonValue& value : manifestFlatGroups)
        {
            const QJsonObject obj = value.toObject();
            FlatGroupConfig group;
            group.label = obj.value(QStringLiteral("LABEL")).toString();
            group.afterProjectionCount = obj.value(QStringLiteral("AFTER_PROJECTION_COUNT")).toInt();
            group.firstFlatIndex = obj.value(QStringLiteral("FIRST_FLAT_INDEX")).toInt();
            group.flatCount = obj.value(QStringLiteral("FLAT_COUNT")).toInt();
            if (group.flatCount > 0)
            {
                cfg.preprocess.flatGroups.append(group);
            }
        }
    }
    if (cfg.io.reconMethod == ReconMethod::RealTimeFBP)
    {
        cfg.io.reconMethod = ReconMethod::OfflineFBP;
    }
    if (cfg.geometry.totalAngles <= 0 || cfg.geometry.volW <= 0 || cfg.geometry.volH <= 0)
    {
        const QString message = QStringLiteral("Manifest geometry or angle count is invalid.");
        const QString resultPath = writeReconResultJson(jobPath, job, QStringLiteral("failed"), QStringLiteral("ManifestValidate"),
            QStringLiteral("InvalidGeometry"), QStringLiteral("Manifest geometry or angle count is invalid."),
            projectionDir, cfg.io.saveDir, {}, QDateTime::currentDateTime().toString(Qt::ISODate),
            cfg.geometry.corShift, 0.0, false, cfg.geometry.corShift);
        moveJobToFailed(jobPath, job, resultPath, QStringLiteral("ManifestValidate"),
            QStringLiteral("InvalidGeometry"), message);
        return false;
    }
    const int tomoStartIndex = resolveTomoStartIndexForConfig(cfg);
    const QString firstTomo = QDir(projectionDir).filePath(numberedFileName(cfg.io.tomoPrefix,
        cfg.io.inputPadding, tomoStartIndex, cfg.io.inputExt));
    const QString lastTomo = QDir(projectionDir).filePath(numberedFileName(cfg.io.tomoPrefix,
        cfg.io.inputPadding, tomoStartIndex + cfg.geometry.totalAngles - 1, cfg.io.inputExt));
    if (!QFileInfo::exists(firstTomo) || !QFileInfo::exists(lastTomo))
    {
        const QString message = QStringLiteral("Projection files are incomplete. Missing first or last Tomo file.");
        const QString resultPath = writeReconResultJson(jobPath, job, QStringLiteral("failed"), QStringLiteral("InputScan"),
            QStringLiteral("ProjectionMissing"), message, projectionDir, cfg.io.saveDir, {},
            QDateTime::currentDateTime().toString(Qt::ISODate),
            cfg.geometry.corShift, 0.0, false, cfg.geometry.corShift);
        moveJobToFailed(jobPath, job, resultPath, QStringLiteral("InputScan"),
            QStringLiteral("ProjectionMissing"), message);
        return false;
    }
    if (cfg.io.correctionMode == CorrectionMode::Flat || cfg.io.correctionMode == CorrectionMode::FlatDark)
    {
        QString missingFlat;
        if (!cfg.preprocess.flatGroups.isEmpty())
        {
            for (const FlatGroupConfig& group : cfg.preprocess.flatGroups)
            {
                const QString firstFlat = QDir(projectionDir).filePath(numberedFileName(cfg.io.flatPrefix,
                    cfg.io.inputPadding, group.firstFlatIndex, cfg.io.inputExt));
                const QString lastFlat = QDir(projectionDir).filePath(numberedFileName(cfg.io.flatPrefix,
                    cfg.io.inputPadding, group.firstFlatIndex + group.flatCount - 1, cfg.io.inputExt));
                if (!QFileInfo::exists(firstFlat))
                {
                    missingFlat = firstFlat;
                    break;
                }
                if (!QFileInfo::exists(lastFlat))
                {
                    missingFlat = lastFlat;
                    break;
                }
            }
        }
        else
        {
            int firstFlatIndex = 0;
            bool foundFlat = false;
            for (int index = kCtFirstFileIndex; index < 100000; ++index)
            {
                const QString flatPath = QDir(projectionDir).filePath(numberedFileName(cfg.io.flatPrefix,
                    cfg.io.inputPadding, index, cfg.io.inputExt));
                if (QFileInfo::exists(flatPath))
                {
                    firstFlatIndex = index;
                    foundFlat = true;
                    break;
                }
            }
            const QVector<FlatGroupConfig> inferredGroups = foundFlat ? inferQueueFlatGroups(cfg, firstFlatIndex) : QVector<FlatGroupConfig>();
            if (!foundFlat)
            {
                missingFlat = QDir(projectionDir).filePath(numberedFileName(cfg.io.flatPrefix,
                    cfg.io.inputPadding, kCtFirstFileIndex, cfg.io.inputExt));
            }
            for (const FlatGroupConfig& group : inferredGroups)
            {
                const QString firstFlat = QDir(projectionDir).filePath(numberedFileName(cfg.io.flatPrefix,
                    cfg.io.inputPadding, group.firstFlatIndex, cfg.io.inputExt));
                const QString lastFlat = QDir(projectionDir).filePath(numberedFileName(cfg.io.flatPrefix,
                    cfg.io.inputPadding, group.firstFlatIndex + group.flatCount - 1, cfg.io.inputExt));
                if (!QFileInfo::exists(firstFlat))
                {
                    missingFlat = firstFlat;
                    break;
                }
                if (!QFileInfo::exists(lastFlat))
                {
                    missingFlat = lastFlat;
                    break;
                }
            }
        }
        if (!missingFlat.isEmpty())
        {
            const QString message = QStringLiteral("Flat correction requested but flat file is missing: %1").arg(missingFlat);
            const QString resultPath = writeReconResultJson(jobPath, job, QStringLiteral("failed"), QStringLiteral("ReferenceLoad"),
                QStringLiteral("FlatMissing"), message, projectionDir, cfg.io.saveDir, {},
                QDateTime::currentDateTime().toString(Qt::ISODate),
                cfg.geometry.corShift, 0.0, false, cfg.geometry.corShift);
            moveJobToFailed(jobPath, job, resultPath, QStringLiteral("ReferenceLoad"),
                QStringLiteral("FlatMissing"), message);
            return false;
        }
    }
    if (cfg.geometry.corAuto)
    {
        const QString ref0 = QDir(projectionDir).filePath(cfg.io.filePattern0);
        const QString ref180 = QDir(projectionDir).filePath(cfg.io.filePattern180);
        if (!QFileInfo::exists(ref0) || !QFileInfo::exists(ref180))
        {
            const QString message = QStringLiteral("Auto COR requested but 0/180 reference files are missing.");
            const QString resultPath = writeReconResultJson(jobPath, job, QStringLiteral("failed"), QStringLiteral("ReferenceLoad"),
                QStringLiteral("AutoCorReferenceMissing"), message, projectionDir, cfg.io.saveDir, {},
                QDateTime::currentDateTime().toString(Qt::ISODate),
                cfg.geometry.corShift, 0.0, false, cfg.geometry.corShift);
            moveJobToFailed(jobPath, job, resultPath, QStringLiteral("ReferenceLoad"),
                QStringLiteral("AutoCorReferenceMissing"), message);
            return false;
        }
    }

    if (qEnvironmentVariableIsSet("CT_UI_SMOKE") && qEnvironmentVariableIsSet("CT_VALIDATE_RECON_INPUTS")) {
        for (int i = 0; i < cfg.geometry.totalAngles; ++i)
            if (!QFileInfo::exists(QDir(projectionDir).filePath(numberedFileName(cfg.io.tomoPrefix,
                    cfg.io.inputPadding, tomoStartIndex + i, cfg.io.inputExt)))) return false;
        const auto image = readImageFile(firstTomo);
        const auto last = readImageFile(lastTomo);
        if (image.empty() || last.empty() || image.cols != cfg.geometry.volW || image.rows != cfg.geometry.volH ||
            image.size() != last.size()) return false;
        appendLog(QString("Input validation passed: %1, %2 projections, start=%3, padding=%4")
            .arg(projectionDir).arg(cfg.geometry.totalAngles).arg(tomoStartIndex).arg(cfg.io.inputPadding));
        return true;
    }
    job["STATUS"] = "running";
    job["STARTED_AT"] = QDateTime::currentDateTime().toString(Qt::ISODate);
    job["PROJECTION_DIR"] = projectionDir;
    job["OUTPUT_DIR"] = cfg.io.saveDir;
    // SETTINGS remains the original request; resolved values have their own section.
    job["VERSION"] = 2;
    job["ACTUAL_PARAMETERS"] = cfg.toJsonObject();
    if (!writeJsonFileAtomic(jobPath,job)) {
        appendLog("Failed to record running reconstruction: "+jobPath);
        return false;
    }
    activeMosaicJobLock_=std::move(tileLock);
    activeQueueJobPath_ = jobPath;
    activeQueueProjectionDir_ = projectionDir;
    activeQueueOutputDir_ = cfg.io.saveDir;
    activeQueueStartedAt_ = job.value(QStringLiteral("STARTED_AT")).toString();
    activeQueueFinishedStatusOverride_.clear();
    activeQueueFinishedStageOverride_.clear();
    activeQueueFinishedCodeOverride_.clear();
    activeQueueInitialCorShift_ = cfg.geometry.corShift;
    activeQueueAutoCorShift_ = 0.0;
    activeQueueHasAutoCorShift_ = false;
    // A queued task is self-contained. Do not overwrite the right-side
    // editor with a task that starts while another task is being prepared.
    writeStartupTrace(QStringLiteral("startQueuedReconstruction task config ready: %1").arg(jobPath));
    appendLog(QStringLiteral("Starting queued reconstruction: %1").arg(jobPath));
    writeStartupTrace(QStringLiteral("startQueuedReconstruction refreshReconQueue begin: %1").arg(jobPath));
    refreshReconQueue();
    writeStartupTrace(QStringLiteral("startQueuedReconstruction refreshReconQueue end: %1").arg(jobPath));
    writeStartupTrace(QStringLiteral("startQueuedReconstruction controller start begin: %1").arg(jobPath));
    controller_.startReconstruction(cfg);
    writeStartupTrace(QStringLiteral("startQueuedReconstruction controller start end: %1").arg(jobPath));
    return true;
}

void MainWindow::updateActiveQueueCor(double shift)
{
    if (activeQueueJobPath_.isEmpty())
    {
        return;
    }
    activeQueueAutoCorShift_ = shift;
    activeQueueHasAutoCorShift_ = true;
}

QString MainWindow::writeReconResultJson(const QString& jobPath, const QJsonObject& job, const QString& status,
    const QString& failedStage, const QString& errorCode, const QString& message,
    const QString& projectionDir, const QString& outputDir, const QString& startedAt,
    const QString& finishedAt, double initialCor, double autoCor, bool hasAutoCor, double finalCor)
{
    QJsonObject result;
    result["TYPE"] = "CT_STREAM_RECON_RESULT";
    result["VERSION"] = 1;
    result["SOFTWARE_VERSION"] = QStringLiteral(CT_STREAM_VERSION);
    result["STATUS"] = status;
    result["FAILED_STAGE"] = failedStage;
    result["ERROR_CODE"] = errorCode;
    result["ERROR_MESSAGE"] = message;
    result["JOB_PATH"] = jobPath;
    result["PROJECTION_DIR"] = projectionDir;
    result["OUTPUT_DIR"] = outputDir;
    result["STARTED_AT"] = startedAt;
    result["FINISHED_AT"] = finishedAt;
    result["INITIAL_COR_SHIFT"] = initialCor;
    const bool autoCorMode = job.value(QStringLiteral("SETTINGS")).toObject().value(QStringLiteral("GEOMETRY")).toObject()
        .value(QStringLiteral("COR_AUTO")).toBool(true);
    result["COR_MODE"] = autoCorMode ? QStringLiteral("auto") : QStringLiteral("manual");
    if (hasAutoCor)
    {
        result["AUTO_COR_SHIFT"] = autoCor;
        result["COR_SHIFT_COMPUTED"] = autoCor;
    }
    result["FINAL_COR_SHIFT"] = finalCor;
    result["COR_SHIFT_USED"] = finalCor;
    const auto actual = job.value("ACTUAL_PARAMETERS").toObject();
    result["RECON_METHOD"] = actual.value("IO").toObject().value("RECON_METHOD").toString(
        job.value("SETTINGS").toObject().value("RECON_METHOD").toString());

    QJsonArray tail;
    const int first = std::max(0, static_cast<int>(recentLogLines_.size()) - 40);
    for (int i = first; i < recentLogLines_.size(); ++i)
    {
        tail.append(recentLogLines_[i]);
    }
    result["LOG_TAIL"] = tail;

    try {
        updateReconstructionRecord(jobPath, {{"STATUS", status}, {"FINISHED_AT", finishedAt}, {"RESULT", result}});
    } catch (const std::exception &e) {
        appendLog("Failed to save reconstruction result: " + QString::fromUtf8(e.what()));
    }
    return jobPath;
}

void MainWindow::finishQueuedReconstruction(bool ok, const QString& message, const QString& failedStage, const QString& errorCode)
{
    if (activeQueueJobPath_.isEmpty())
    {
        if (ok)
        {
            startNextQueuedReconstruction();
        }
        return;
    }
    QJsonObject job;
    readJsonFile(activeQueueJobPath_, &job);
    const bool cancelled = activeQueueFinishedStatusOverride_ == QStringLiteral("cancelled");
    const QString status = cancelled ? QStringLiteral("cancelled") : (ok ? QStringLiteral("done") : QStringLiteral("failed"));
    const QString stage = cancelled
        ? (activeQueueFinishedStageOverride_.isEmpty() ? QStringLiteral("UserStopped") : activeQueueFinishedStageOverride_)
        : (ok ? QString() : (failedStage.isEmpty() ? QStringLiteral("Reconstruction") : failedStage));
    const QString code = cancelled
        ? (activeQueueFinishedCodeOverride_.isEmpty() ? QStringLiteral("UserStopped") : activeQueueFinishedCodeOverride_)
        : (ok ? QString() : (errorCode.isEmpty() ? QStringLiteral("ReconstructionFailed") : errorCode));
    const QString finishedAt = QDateTime::currentDateTime().toString(Qt::ISODate);
    const double finalCor = activeQueueHasAutoCorShift_ ? activeQueueAutoCorShift_ : activeQueueInitialCorShift_;
    const QString resultPath = writeReconResultJson(activeQueueJobPath_, job, status, stage, code, message,
        activeQueueProjectionDir_, activeQueueOutputDir_, activeQueueStartedAt_, finishedAt,
        activeQueueInitialCorShift_, activeQueueAutoCorShift_, activeQueueHasAutoCorShift_, finalCor);

    Q_UNUSED(resultPath);
    if (ok && !cancelled && !shuttingDown_)
        submitMosaicNeighbours(activeQueueProjectionDir_,activeQueueOutputDir_);
    if (recoveringMosaicJob(activeQueueJobPath_) && (!ok || cancelled)) mosaicAutoFusionManifest_.clear();
    activeMosaicJobLock_.reset();
    reconQueuePaths_.removeAll(activeQueueJobPath_);
    activeQueueJobPath_.clear();
    activeQueueProjectionDir_.clear();
    activeQueueOutputDir_.clear();
    activeQueueStartedAt_.clear();
    activeQueueFinishedStatusOverride_.clear();
    activeQueueFinishedStageOverride_.clear();
    activeQueueFinishedCodeOverride_.clear();
    activeQueueInitialCorShift_ = 0.0;
    activeQueueAutoCorShift_ = 0.0;
    activeQueueHasAutoCorShift_ = false;
    refreshReconQueue();
    startNextQueuedReconstruction();
}

void MainWindow::stopReconstruction()
{
    stopButton_->setEnabled(false);
    stopButton_->setText(QStringLiteral("Stopping..."));
    controller_.stopReconstruction();
    if (!activeQueueJobPath_.isEmpty())
    {
        activeQueueFinishedStatusOverride_ = QStringLiteral("cancelled");
        activeQueueFinishedStageOverride_ = QStringLiteral("UserStopped");
        activeQueueFinishedCodeOverride_ = QStringLiteral("UserStopped");
        appendLog(QStringLiteral("Queued reconstruction stop requested; waiting for worker to exit."));
    }
}

void MainWindow::saveSlices()
{
    SaveRequest request;
    request.config = controller_.lastConfig();
    request.config.io.saveDir = saveDirEdit_->text();
    request.config.io.filePrefix = savePrefixEdit_->text();
    request.config.io.saveDepth = saveDepthFromString(saveDepthCombo_->currentText());
    request.config.io.saveFormat = saveFormatCombo_->currentText();
    request.config.io.tiffThreads = tiffThreadsSpin_->value();
    request.volume = controller_.latestVolume();
    if (reconHistogramWidget_->hasWindow())
    {
        request.useDisplayWindow = true;
        request.displayMin = static_cast<float>(reconHistogramWidget_->window().lower);
        request.displayMax = static_cast<float>(reconHistogramWidget_->window().upper);
    }
    if (!request.volume)
    {
        appendLog(QStringLiteral("No reconstruction volume available."));
        return;
    }
    controller_.startSave(request);
}

void MainWindow::updatePreviewSlice(const cv::Mat& slice, bool updateHistogram)
{
    showRightImage(slice,updateHistogram,-1);
}

void MainWindow::showRightImage(const cv::Mat& slice, bool updateHistogram, int projectionPhase)
{
    if (slice.empty())
    {
        return;
    }

    if (displayedProjectionPhase_ != projectionPhase)
    {
        displayedProjectionPhase_ = projectionPhase;
        reconHistogramWidget_->resetWindow();
        reconPreviewFitInitialized_ = false;
        updateHistogram = true;
        findChild<QLabel*>("rightHistogramTitle")->setText(projectionPhase < 0
            ? QStringLiteral("Slice Contrast") : QStringLiteral("Projection Contrast"));
        if (projectionPhase < 0)
            findChild<QLabel*>("rightImageTitle")->setText(QStringLiteral("CT Reconstruction Slice"));
    }
    lastRawReconPreviewSlice_ = slice.clone();
    if (updateHistogram)
    {
        reconHistogramWidget_->updateData(lastRawReconPreviewSlice_);
        currentReconPreviewWindow_ = reconHistogramWidget_->window();
    }
    else if (!currentReconPreviewWindow_.isValid() && reconHistogramWidget_->hasWindow())
    {
        currentReconPreviewWindow_ = reconHistogramWidget_->window();
    }
    renderPreviewWithCurrentWindow();
}

void MainWindow::renderPreviewWithCurrentWindow()
{
    if (lastRawReconPreviewSlice_.empty() || !currentReconPreviewWindow_.isValid())
    {
        return;
    }

    const QImage image = PreviewSliceRenderer::renderFloatSlice(lastRawReconPreviewSlice_, currentReconPreviewWindow_);
    if (!image.isNull())
    {
        reconPreviewView_->setImage(QPixmap::fromImage(image));
        if (!reconPreviewFitInitialized_)
        {
            reconPreviewView_->fitWindow();
            reconPreviewFitInitialized_ = true;
        }
    }
}

void MainWindow::updateReconMethodUiState()
{

    if (reconMethodCombo_ == nullptr)
    {
        return;
    }

    const ReconMethod method = reconMethodFromString(reconMethodCombo_->currentText());
    const bool offline = method == ReconMethod::OfflineFBP;

    if (stripeEnableCheck_)
    {
        stripeEnableCheck_->setText(offline ? QStringLiteral("Ring Removal") : QStringLiteral("Ring Removal (OfflineFBP only)"));
        stripeEnableCheck_->setEnabled(offline);
        if (stripeStrengthSpin_) stripeStrengthSpin_->setEnabled(offline && stripeEnableCheck_->isChecked());
        if (stripeSigmaSpin_) stripeSigmaSpin_->setEnabled(offline && stripeEnableCheck_->isChecked());
    }

    if (batchSpin_ != nullptr)
    {
        batchSpin_->setEnabled(true);
        batchSpin_->setToolTip(offline
            ? QStringLiteral("Projection batch size for offline TIFF read/decode and GPU preprocessing before full-angle z-chunk reconstruction.")
            : QStringLiteral("Projection batch size for real-time FBP incremental reconstruction."));
    }
    if (zChunkSpin_ != nullptr)
    {
        zChunkSpin_->setEnabled(true);
        zChunkSpin_->setToolTip(offline
            ? QStringLiteral("Height chunk size for offline sinogram reconstruction.")
            : QStringLiteral("GPU slab height for real-time FBP."));
    }
    if (autoZChunkButton_ != nullptr)
    {
        autoZChunkButton_->setEnabled(true);
        autoZChunkButton_->setToolTip(QStringLiteral("Estimate Z Chunk from current reconstruction method and available GPU memory."));
    }

    if (phaseEnableCheck_ != nullptr)
    {
        phaseEnableCheck_->setEnabled(true);
        phaseEnableCheck_->setToolTip(QStringLiteral("Apply Paganin phase retrieval on the GPU projection batch after flat/dark correction and before log/taper."));
    }

    if (energySpin_ != nullptr) { energySpin_->setEnabled(true); }
    if (distanceSpin_ != nullptr) { distanceSpin_->setEnabled(true); }
    if (pixelSpin_ != nullptr) { pixelSpin_->setEnabled(true); }
    if (alphaSpin_ != nullptr) { alphaSpin_->setEnabled(true); }

}

void MainWindow::autoSelectZChunk()
{
    const int width = volWSpin_->value();
    const int height = volHSpin_->value();
    const int angles = totalAnglesSpin_->value();
    const int gpuIndex = gpuSpin_->value();
    const ReconMethod method = reconMethodFromString(reconMethodCombo_->currentText());

    if (width <= 0 || height <= 0 || angles <= 0)
    {
        appendLog(QStringLiteral("Auto Z Chunk failed: invalid geometry."));
        return;
    }
    if (cudaSetDevice(gpuIndex) != cudaSuccess)
    {
        appendLog(QStringLiteral("Auto Z Chunk failed: cannot select GPU %1.").arg(gpuIndex));
        return;
    }
    size_t freeBytes = 0;
    size_t totalBytes = 0;
    if (cudaMemGetInfo(&freeBytes, &totalBytes) != cudaSuccess)
    {
        appendLog(QStringLiteral("Auto Z Chunk failed: cudaMemGetInfo failed."));
        return;
    }

    const int paddedLength = [&]() {
        int padded = 1;
        while (padded < width * 2) { padded <<= 1; }
        return padded;
    }();
    const int freqWidth = paddedLength / 2 + 1;
    const double safety = 0.75;
    const double usableBytes = static_cast<double>(freeBytes) * safety;
    const double floatBytes = sizeof(float);
    const double complexBytes = sizeof(float) * 2.0;

    const double bytesPerZ =
        static_cast<double>(angles) * width * floatBytes
        + static_cast<double>(angles) * paddedLength * floatBytes
        + static_cast<double>(angles) * freqWidth * complexBytes
        + static_cast<double>(width) * width * floatBytes;

    if (bytesPerZ <= 0.0)
    {
        appendLog(QStringLiteral("Auto Z Chunk failed: invalid memory model."));
        return;
    }

    int recommended = static_cast<int>(std::floor(usableBytes / bytesPerZ));
    recommended = std::clamp(recommended, 1, std::min(height, zChunkSpin_->maximum()));
    if (recommended >= 16)
    {
        recommended = (recommended / 16) * 16;
    }
    zChunkSpin_->setValue(recommended);

    appendLog(QStringLiteral("Auto Z Chunk: method=%1 free=%2 GiB usable=%3 GiB -> Z Chunk=%4.")
        .arg(toString(method))
        .arg(static_cast<double>(freeBytes) / (1024.0 * 1024.0 * 1024.0), 0, 'f', 2)
        .arg(usableBytes / (1024.0 * 1024.0 * 1024.0), 0, 'f', 2)
        .arg(recommended));
}

void MainWindow::startMotorWorker()
{
    kohzuController_ = new KohzuController();
    for (auto it = motorAxes_.begin(); it != motorAxes_.end(); ++it)
    {
        kohzuController_->addAxis(it->axis);
    }
    kohzuController_->moveToThread(&kohzuThread_);
    connect(kohzuController_, &KohzuController::motionFault, this, [this](int, const QString& reason) {
        appendLog(reason);
        motorArmed_ = false;
        if (ctRunning_ && ctSettings_.mode != CtAcquisitionMode::TimeSeries2D) finishCtAcquisition(false, reason);
        else if (mosaicRunning_) abortMosaic(reason);
        updateMotorUiEnabled();
    });
    connect(kohzuController_, &KohzuController::profileChecked, this, [this](int axis, bool ok, const QString& detail) {
        const QString key = motorAxisNamesByNumber_.value(axis);
        if (key.isEmpty()) return;
        auto& a = motorAxes_[key];
        if (!a.profileOk || !ok)
            appendLog(QString("S7_%1 A%2 RTB0/SYS %3  %4").arg(key).arg(axis).arg(ok ? "OK" : "BLOCKED").arg(detail));
        a.profileOk = ok;
        if (!ok)
        {
            a.hasPosition = false;
            a.positionLabel->setText("-");
        }
        if (!ok) a.nameLabel->setStyleSheet("color:#b00020;font-weight:600");
        else a.nameLabel->setStyleSheet((s7::find(axis) || s5::find(axis)) ? "" : "color:#986306");
        a.accelSpin->setToolTip(ok ? detail : "Profile mismatch. Motion blocked. " + detail);
        updateMotorUiEnabled();
    });
    connect(kohzuController_, &KohzuController::connectionChanged, this, [this](bool connected) {
        if (shuttingDown_) { return; }
        motorConnected_ = connected;
        motorArmed_ = false;
        if (!connected)
        {
            for (auto& a : motorAxes_)
            {
                a.profileOk = a.hasPosition = a.active = false;
                a.positionLabel->setText("-");
            }
            if (ctRunning_ && ctSettings_.mode != CtAcquisitionMode::TimeSeries2D)
                finishCtAcquisition(false, "S7 disconnected.");
        }
        if (!connected && mosaicRunning_) abortMosaic(QStringLiteral("Kohzu disconnected during mosaic."));
        motorConnectionLabel_->setText(connected ? QStringLiteral("Connected") : QStringLiteral("Disconnected"));
        updateMotorUiEnabled();
        if (connected && ctRecoveryPending_ && !ctRecoveryConfirmed_)
        {
            appendLog(QStringLiteral("CT recovery: controller connected; checking R/Y idle state."));
            QMetaObject::invokeMethod(kohzuController_, "recoverAfterInterruptedSession", Qt::QueuedConnection);
        }
    });
    connect(kohzuController_, &KohzuController::axisUpdated, this, &MainWindow::updateMotorAxisPosition);
    connect(kohzuController_, &KohzuController::axisActiveChanged, this, &MainWindow::updateMotorAxisActive);
    connect(kohzuController_, &KohzuController::logMessage, this, [this](const QString& text) {
        if (isKohzuErrorLog(text))
        {
            appendLog(text);
        }
    });
    connect(kohzuController_, &KohzuController::commandFinished, this, [this](const QString& label, bool ok, const QString& response) {
        if (ctHardwareStopPending_ && label == QStringLiteral("Kohzu stop all") && ok)
        {
            if (!ctRecoveryPending_)
            {
                ctHardwareStopPending_ = false;
                if (!mosaicRunning_ && !ctRunning_) setMosaicLocked(false);
                writeCtRecoveryState(QStringLiteral("STOPPED"), QStringLiteral("Kohzu controlled stop acknowledged."));
            }
        }
        if (ctRecoveryPending_ && label == QStringLiteral("Kohzu recovery") && ok)
        {
            ctRecoveryConfirmed_ = true;
            ctRecoveryPending_ = false;
            ctHardwareStopPending_ = false;
            if (!mosaicRunning_ && !ctRunning_) setMosaicLocked(false);
            writeCtRecoveryState(QStringLiteral("RECOVERED"), QStringLiteral("S7 idle and position polling completed."));
            appendLog(QStringLiteral("CT recovery confirmed; new acquisitions are enabled."));
        }
        else if (ctRecoveryPending_ && label == QStringLiteral("Kohzu recovery") && !ok)
        {
            appendLog(QStringLiteral("CT recovery remains blocked: %1").arg(response));
        }
    });
    connect(kohzuController_, &KohzuController::commandFinished, this, [this](const QString& label, bool ok, const QString& response) {
        if (shuttingDown_) { return; }
        if (!ok)
        {
            appendLog(QStringLiteral("%1 failed: %2").arg(label, response));
        }
        if (mosaicRunning_ && label == mosaicPendingLabel_ + " verify")
        {
            if (!ok) { abortMosaic(response); return; }
            mosaicPendingAxis_.clear();
            mosaicPendingLabel_.clear();
            mosaicVerifyingPosition_ = false;
            const int generation = mosaicGeneration_;
            QTimer::singleShot(300, this, [this, generation]() {
                if (mosaicRunning_ && generation == mosaicGeneration_)
                    {
                    if (mosaicFormalMode_) advanceMosaicFormalPositioning();
                    else if (mosaicPreviewMode_) advanceMosaicPreview();
                    else abortMosaic(QStringLiteral("Mosaic positioning completed without an active acquisition mode."));
                    }
            });
            return;
        }
        if (mosaicRunning_ && label == mosaicPendingLabel_)
        {
            if (!ok) { abortMosaic(QStringLiteral("Mosaic positioning failed: %1").arg(response)); return; }
            mosaicMoveAccepted_ = true;
        }
        if (ctRunning_ && label.startsWith(QStringLiteral("CT speed table ")))
        {
            if (!ok)
            {
                finishCtAcquisition(false, QStringLiteral("%1 failed: %2").arg(label, response));
                return;
            }
            sendNextCtMotorSpeedTableSetup();
            return;
        }
        if (ctRunning_ && !ctStopRequested_ && ok && label.startsWith(QStringLiteral("CT Fly R scan to")) && cameraWorker_)
        {
            QMetaObject::invokeMethod(cameraWorker_, "armContinuousFrameGate", Qt::DirectConnection);
            appendLog(QStringLiteral("CT fly device-frame gate armed after R sweep command acceptance."));
        }
        if (ctRunning_ && !ok && label.startsWith(QStringLiteral("CT ")))
        {
            finishCtAcquisition(false, QStringLiteral("%1 failed: %2").arg(label, response));
        }
    });
    kohzuThread_.start();
}

void MainWindow::configureMotorAxes()
{
    if (!kohzuController_)
    {
        return;
    }
    QMetaObject::invokeMethod(kohzuController_, "clearAxes", Qt::QueuedConnection);
    for (auto it = motorAxes_.begin(); it != motorAxes_.end(); ++it)
    {
        QMetaObject::invokeMethod(kohzuController_, "addAxis", Qt::QueuedConnection, Q_ARG(int, it->axis));
    }
}

void MainWindow::requestMotorConnect()
{
    if (!kohzuController_ || ctRunning_ || mosaicRunning_) return;
    motorConnectButton_->setEnabled(false);
    if (motorConnected_)
        QMetaObject::invokeMethod(kohzuController_, "shutdown", Qt::QueuedConnection);
    else
    {
        motorConnectionLabel_->setText("Reading ARIES...");
        QMetaObject::invokeMethod(kohzuController_, "connectToController", Qt::QueuedConnection,
            Q_ARG(QString, QString(s7::host)), Q_ARG(quint16, quint16(s7::port)));
    }
}

void MainWindow::updateMotorAxisPosition(int axis, qint64 positionPulse, const QString& statusRaw)
{
    const QString name = motorAxisNamesByNumber_.value(axis);
    if (name.isEmpty() || !motorAxes_.contains(name))
    {
        return;
    }

    MotorAxisUi& axisUi = motorAxes_[name];
    const bool firstPosition = !axisUi.hasPosition;
    const double userValue = static_cast<double>(positionPulse) / axisUi.pulsePerUnit;
    axisUi.currentValue = userValue;
    axisUi.hasPosition = true;
    const bool calibrated = s7::find(axis) || s5::find(axis);
    const int precision = axisUi.unit == "°" ? 4 : ((axis == 20 || axis == 6) ? 2 : 1);
    axisUi.positionLabel->setText(calibrated ? QString::number(userValue, 'f', precision) : QString::number(positionPulse));
    if (!calibrated) axisUi.unitLabel->setText("step");
    if (firstPosition)
    {
        appendLog(QString("%1_%2 A%3: %4 step, %5 %6").arg(activeMotorBank_).arg(name).arg(axis).arg(positionPulse)
            .arg(axisUi.positionLabel->text(),axisUi.unitLabel->text()));
        updateMotorUiEnabled();
    }
    axisUi.positionLabel->setToolTip(QStringLiteral("%1 pulse\n%2").arg(positionPulse).arg(statusRaw));
    if (firstPosition && axisUi.absoluteSpin)
    {
        const QSignalBlocker blocker(axisUi.absoluteSpin);
        axisUi.absoluteSpin->setValue(userValue);
    }
}

void MainWindow::updateMotorAxisActive(int axis, bool active)
{
    const QString name = motorAxisNamesByNumber_.value(axis);
    if (name.isEmpty() || !motorAxes_.contains(name))
    {
        return;
    }

    MotorAxisUi& axisUi = motorAxes_[name];
    axisUi.active = active;
    if (mosaicRunning_ && !ctRunning_ && name == mosaicPendingAxis_)
    {
        if (active) mosaicMoveActiveSeen_ = true;
        else if (mosaicMoveAccepted_ && mosaicMoveActiveSeen_ && !mosaicVerifyingPosition_)
        {
            mosaicVerifyingPosition_ = true;
            QMetaObject::invokeMethod(kohzuController_, "verifyAxisPosition", Qt::QueuedConnection,
                Q_ARG(int, axis), Q_ARG(qint64, mosaicPendingTargetPulse_), Q_ARG(qint64, 1),
                Q_ARG(QString, mosaicPendingLabel_ + " verify"));
        }
    }
    updateMotorUiEnabled();
    if (ctRunning_ && !ctStopRequested_ && ctWaitingForMotor_ && !active && (axis == ctSettings_.rAxis || axis == ctSettings_.yAxis))
    {
        const QString action = ctPendingMotorAction_;
        ctPendingMotorAction_.clear();
        ctWaitingForMotor_ = false;
        finishCtMotorTiming(action);
        if (action == QStringLiteral("flat_out"))
        {
            ctYIsOutForFlat_ = true;
        }
        else if (action == QStringLiteral("flat_return"))
        {
            ctYIsOutForFlat_ = false;
        }
        if (ctSettings_.mode == CtAcquisitionMode::FlyScan)
        {
            if (action == QStringLiteral("r_fly_start"))
            {
                QTimer::singleShot(0, this, &MainWindow::startCtFlyScanMove);
            }
            else if (action == QStringLiteral("r_fly_scan"))
            {
                ctFlyScanMoveDone_ = true;
                appendLog(QStringLiteral("CT fly R scan move completed."));
                if (!ctFlyScanCapturing_)
                {
                    QTimer::singleShot(0, this, &MainWindow::advanceCtFlyAcquisition);
                }
            }
            else
            {
                QTimer::singleShot(0, this, &MainWindow::advanceCtFlyAcquisition);
            }
        }
        else
        {
            QTimer::singleShot(0, this, &MainWindow::advanceCtAcquisition);
        }
    }
}

void MainWindow::moveMotorAxis(const QString& name)
{
    if (gratingActive_) return;
    if (mosaicRunning_ || ctRunning_ || !motorArmed_ || ctHardwareStopPending_ || ctRecoveryPending_) return;
    auto it = motorAxes_.find(name);
    if (it == motorAxes_.end())
    {
        return;
    }
    if (!motorConnected_)
    {
        appendLog(QStringLiteral("Kohzu is not connected."));
        return;
    }
    if (it->active)
    {
        appendLog(QStringLiteral("%1 is still moving or settling.").arg(name));
        return;
    }

    if (!it->hasPosition)
    {
        appendLog(QStringLiteral("%1 current position is not available yet; wait for position polling before moving.").arg(name));
        return;
    }

    const double absolute = it->absoluteSpin->value();
    const double target = absolute;
    if (target < it->softMin || target > it->softMax)
    {
        it->absoluteSpin->setValue(it->currentValue);
        appendLog(QStringLiteral("%1 move exceeds UI soft limit: target %2 %3, allowed [%4, %5] %3. Input reset.")
            .arg(name)
            .arg(target, 0, 'f', 4)
            .arg(it->unit)
            .arg(it->softMin, 0, 'f', 4)
            .arg(it->softMax, 0, 'f', 4));
        return;
    }

    const qint64 pulse = static_cast<qint64>(std::llround(target * it->pulsePerUnit));

    const QString label = QStringLiteral("%1 -> %2 %3")
        .arg(name)
        .arg(target, 0, 'f', 4)
        .arg(it->unit);
    const MotorSpeedTableParams speedParams = makeMotorSpeedTableParams(
        name,
        kMotorManualSpeedTable,
        it->pulsePerUnit,
        it->unit,
        it->baseSpeedSpin ? it->baseSpeedSpin->value() : 1.0,
        it->speedSpin ? it->speedSpin->value() : 2.0,
        it->accelSpin ? it->accelSpin->value() : 0.5);
    it->active = true;
    updateMotorUiEnabled();
    it->goButton->setEnabled(false);
    QMetaObject::invokeMethod(
        kohzuController_,
        "configureSpeedTableAndMoveAbsolute",
        Qt::QueuedConnection,
        Q_ARG(int, it->axis),
        Q_ARG(qint64, pulse),
        Q_ARG(int, speedParams.speedTable),
        Q_ARG(int, speedParams.startSpeedPps),
        Q_ARG(int, speedParams.topSpeedPps),
        Q_ARG(int, speedParams.accelTime10ms),
        Q_ARG(int, speedParams.decelTime10ms),
        Q_ARG(int, speedParams.accelPattern),
        Q_ARG(QString, speedParams.summary),
        Q_ARG(QString, label));
}

void MainWindow::moveMotorAxisRelative(const QString& name, int direction)
{
    if (gratingActive_) return;
    if (mosaicRunning_ || ctRunning_ || !motorArmed_ || ctHardwareStopPending_ || ctRecoveryPending_) return;
    auto it = motorAxes_.find(name);
    if (it == motorAxes_.end())
    {
        return;
    }
    if (!motorConnected_)
    {
        appendLog(QStringLiteral("Kohzu is not connected."));
        return;
    }
    if (it->active)
    {
        appendLog(QStringLiteral("%1 is still moving or settling.").arg(name));
        return;
    }
    if (!it->hasPosition)
    {
        appendLog(QStringLiteral("%1 current position is not available yet; wait for position polling before moving.").arg(name));
        return;
    }

    const double step = std::abs(it->relativeSpin->value());
    if (step <= 0.0)
    {
        appendLog(QStringLiteral("%1 relative move is zero.").arg(name));
        return;
    }
    const double relative = step * (direction < 0 ? -1.0 : 1.0);
    const double target = it->currentValue + relative;
    if (target < it->softMin || target > it->softMax)
    {
        it->relativeSpin->setValue(0.0);
        appendLog(QStringLiteral("%1 relative move exceeds UI soft limit: target %2 %3, allowed [%4, %5] %3. Input reset.")
            .arg(name)
            .arg(target, 0, 'f', 4)
            .arg(it->unit)
            .arg(it->softMin, 0, 'f', 4)
            .arg(it->softMax, 0, 'f', 4));
        return;
    }

    const qint64 pulse = static_cast<qint64>(std::llround(relative * it->pulsePerUnit));
    if (pulse == 0)
    {
        appendLog(QStringLiteral("%1 relative move is too small for pulse conversion.").arg(name));
        return;
    }

    const QString label = QStringLiteral("%1 %2%3 %4")
        .arg(name)
        .arg(relative >= 0.0 ? QStringLiteral("+") : QStringLiteral(""))
        .arg(relative, 0, 'f', 4)
        .arg(it->unit);
    const MotorSpeedTableParams speedParams = makeMotorSpeedTableParams(
        name,
        kMotorManualSpeedTable,
        it->pulsePerUnit,
        it->unit,
        it->baseSpeedSpin ? it->baseSpeedSpin->value() : 1.0,
        it->speedSpin ? it->speedSpin->value() : 2.0,
        it->accelSpin ? it->accelSpin->value() : 0.5);
    it->active = true;
    updateMotorUiEnabled();
    it->relativeMinusButton->setEnabled(false);
    it->relativePlusButton->setEnabled(false);
    it->goButton->setEnabled(false);
    QMetaObject::invokeMethod(
        kohzuController_,
        "configureSpeedTableAndMoveRelative",
        Qt::QueuedConnection,
        Q_ARG(int, it->axis),
        Q_ARG(qint64, pulse),
        Q_ARG(int, speedParams.speedTable),
        Q_ARG(int, speedParams.startSpeedPps),
        Q_ARG(int, speedParams.topSpeedPps),
        Q_ARG(int, speedParams.accelTime10ms),
        Q_ARG(int, speedParams.decelTime10ms),
        Q_ARG(int, speedParams.accelPattern),
        Q_ARG(QString, speedParams.summary),
        Q_ARG(QString, label));
}

void MainWindow::stopMotorAxis(const QString& name)
{
    if (mosaicRunning_) { abortMosaic(QStringLiteral("Axis Stop requested during mosaic.")); return; }
    auto it = motorAxes_.find(name);
    if (it == motorAxes_.end())
    {
        return;
    }
    if (!motorConnected_)
    {
        appendLog(QStringLiteral("Kohzu is not connected."));
        return;
    }

    QMetaObject::invokeMethod(
        kohzuController_,
        "stopAxis",
        Qt::QueuedConnection,
        Q_ARG(int, it->axis),
        Q_ARG(QString, QStringLiteral("%1 stop").arg(name)));
}

void MainWindow::stopAllMotorAxes()
{
    if (mosaicRunning_) { abortMosaic(QStringLiteral("All-axis Stop requested.")); return; }
    if (ctRunning_ && ctSettings_.mode != CtAcquisitionMode::TimeSeries2D) { stopCtAcquisition(); return; }
    if (!motorConnected_) return;
    appendLog(QStringLiteral("Stopping S7 X90, X0, R, Z and Y."));
    QMetaObject::invokeMethod(kohzuController_, "stopAllAxes", Qt::QueuedConnection);
}

void MainWindow::toggleMotorSpeedMode()
{
    motorSpeedMode_ = !motorSpeedMode_;
    motorModeButton_->setText(motorSpeedMode_ ? QStringLiteral("Motion") : QStringLiteral("Speed"));
    motorMotionHeader_->setVisible(!motorSpeedMode_);
    motorSpeedHeader_->setVisible(motorSpeedMode_);
    for (auto it = motorAxes_.begin(); it != motorAxes_.end(); ++it)
    {
        it->positionLabel->setVisible(!motorSpeedMode_);
        it->unitLabel->setVisible(!motorSpeedMode_);
        it->relativeWidget->setVisible(!motorSpeedMode_);
        it->relativeMinusButton->setVisible(!motorSpeedMode_);
        it->relativeSpin->setVisible(!motorSpeedMode_);
        it->relativePlusButton->setVisible(!motorSpeedMode_);
        it->absoluteSpin->setVisible(!motorSpeedMode_);
        it->goButton->setVisible(!motorSpeedMode_);
        it->speedUnitLabel->setVisible(motorSpeedMode_);
        if (it->speedWidget)
        {
            it->speedWidget->setVisible(motorSpeedMode_);
        }
    }
    updateMotorUiEnabled();
}

void MainWindow::updateMotorUiEnabled()
{
    bool moving = false;
    int checked = 0;
    for (const auto& key : activeMotorAxisKeys_)
    {
        const auto& a = motorAxes_[key];
        moving |= a.active;
        if (a.profileOk && a.hasPosition) ++checked;
    }
    const bool busy = gratingActive_ || ctRunning_ || mosaicRunning_ || ctHardwareStopPending_ || ctRecoveryPending_;
    const int activeAxisCount = activeMotorAxisKeys_.size();
    if (motorConnected_ && checked == activeAxisCount && activeAxisCount > 0 && !motorArmed_ && !moving && !busy)
    {
        motorArmed_ = true;
        QMetaObject::invokeMethod(kohzuController_, "setMotionEnabled", Qt::QueuedConnection, Q_ARG(bool, true));
        appendLog(QStringLiteral("%1 startup checks passed; motion controls enabled.").arg(activeMotorBank_));
    }
    motorConnectButton_->setEnabled(!moving && !ctRunning_ && !mosaicRunning_ && !motorArmed_);
    motorConnectButton_->setText(motorConnected_ ? "Disconnect" : QString("Connect %1").arg(activeMotorBank_));
    motorArmButton_->setEnabled(motorConnected_ && checked == activeAxisCount && activeAxisCount > 0 && !moving && !busy);
    motorArmButton_->setText(motorArmed_ ? "Lock motion" : "Enable motion");
    motorConnectionLabel_->setText(!motorConnected_ ? "Disconnected" :
        QString("%1  ·  %2/%3 checked  ·  %4").arg(motorArmed_ ? "Motion enabled" : "Read only")
            .arg(checked).arg(activeAxisCount).arg(activeMotorBank_));
    motorConnectionLabel_->setStyleSheet(motorArmed_ ? "color:#b00020;font-weight:600" : "");
    motorModeButton_->setEnabled(!mosaicRunning_);
    motorStopAllButton_->setEnabled(motorConnected_ && (motorArmed_ || moving));
    for (const auto& key : activeMotorAxisKeys_)
    {
        auto& a = motorAxes_[key];
        const bool ready = motorConnected_ && motorArmed_ && !moving && a.profileOk && a.hasPosition
            && (s7::find(a.axis) || s5::find(a.axis)) && !a.active && !busy && !motorSpeedMode_;
        a.goButton->setEnabled(ready);
        a.relativeMinusButton->setEnabled(ready);
        a.relativePlusButton->setEnabled(ready);
        a.relativeSpin->setEnabled(ready);
        a.absoluteSpin->setEnabled(ready);
    }
}

void MainWindow::closeEvent(QCloseEvent* event)
{
    if (motorConnected_ && (mosaicRunning_ || (ctRunning_ && ctSettings_.mode != CtAcquisitionMode::TimeSeries2D)
        || std::any_of(motorAxes_.cbegin(), motorAxes_.cend(), [](const auto& axis) { return axis.active; })))
    {
        appendLog("S7 motion is active. Stop and verify standstill before closing.");
        event->ignore();
        return;
    }
    writeStartupTrace(QStringLiteral("closeEvent enter"));
    saveSessionConfig();
    shutdownWorkers();
    writeStartupTrace(QStringLiteral("closeEvent accept"));
    event->accept();
}

void MainWindow::shutdownWorkers()
{
    if (mosaicRunning_) abortMosaic(QStringLiteral("Application closing during mosaic."));


    if (shuttingDown_)
    {
        return;
    }
    shuttingDown_ = true;
#ifdef CT_HAS_DCAM
    if (gratingLink_) gratingLink_->cancel("XStream closing");
    if (cameraWorker_) cameraWorker_->requestShutdown();
#endif
    if (cameraSnapThread_.joinable()) cameraSnapThread_.join();
    mosaicCheckCancel_.store(true);
    if (mosaicCheckThread_.joinable()) mosaicCheckThread_.join();
    if (mosaicPairStop_) mosaicPairStop_->store(true);
    mosaicPairWorker_.clear();
    mosaicPairWorker_.waitForDone();
    projectionStitchCancel_.store(true);
    if (projectionStitchThread_.joinable()) projectionStitchThread_.join();
    mosaicReconCancel_.store(true);
    if (mosaicReconThread_.joinable()) mosaicReconThread_.join();

    writeStartupTrace(QStringLiteral("shutdownWorkers begin"));
    controller_.shutdown();
    writeStartupTrace(QStringLiteral("shutdownWorkers controller shutdown done"));

    if (ctReplayWorker_)
    {
        writeStartupTrace(QStringLiteral("shutdownWorkers ctReplay begin"));
        disconnect(ctReplayWorker_, nullptr, this, nullptr);
        QMetaObject::invokeMethod(ctReplayWorker_, "stopReplay", Qt::QueuedConnection);
        ctReplayThread_.quit();
        ctReplayThread_.wait(3000);
        ctReplayWorker_ = nullptr;
        writeStartupTrace(QStringLiteral("shutdownWorkers ctReplay done"));
    }
    else
    {
        ctReplayThread_.quit();
        ctReplayThread_.wait(3000);
    }

    // The continuous camera sink can enqueue directly. Drain it before deleting the writer.
    if (cameraWorker_)
    {
        writeStartupTrace(QStringLiteral("shutdownWorkers camera begin"));
        QMetaObject::invokeMethod(cameraWorker_, "stopCapture", Qt::DirectConnection);
        disconnect(cameraWorker_, nullptr, this, nullptr);
        PvcamCameraWorker* worker = cameraWorker_;
        QThread* guiThread = thread();
        QMetaObject::invokeMethod(worker, [worker]() {
            worker->shutdown();
        }, Qt::BlockingQueuedConnection);
        QMetaObject::invokeMethod(worker, [worker, guiThread]() {
            worker->moveToThread(guiThread);
        }, Qt::BlockingQueuedConnection);
        cameraWorker_ = nullptr;
        cameraThread_.quit();
        cameraThread_.wait(7000);
        delete worker;
        writeStartupTrace(QStringLiteral("shutdownWorkers camera done"));
    }
    else
    {
        cameraThread_.quit();
        cameraThread_.wait(7000);
    }

    if (ctWriter_)
    {
        writeStartupTrace(QStringLiteral("shutdownWorkers ctWriter begin"));
        disconnect(ctWriter_, nullptr, this, nullptr);
        CtTiffWriter* writer = ctWriter_;
        QThread* guiThread = thread();
        QMetaObject::invokeMethod(writer, [writer]() {
            writer->stop();
        }, Qt::BlockingQueuedConnection);
        QMetaObject::invokeMethod(writer, [writer, guiThread]() {
            writer->moveToThread(guiThread);
        }, Qt::BlockingQueuedConnection);
        ctWriter_ = nullptr;
        ctWriterThread_.quit();
        ctWriterThread_.wait(3000);
        delete writer;
        writeStartupTrace(QStringLiteral("shutdownWorkers ctWriter done"));
    }
    else
    {
        ctWriterThread_.quit();
        ctWriterThread_.wait(3000);
    }

    if (kohzuController_)
    {
        writeStartupTrace(QStringLiteral("shutdownWorkers kohzu begin"));
        disconnect(kohzuController_, nullptr, this, nullptr);
        KohzuController* controller = kohzuController_;
        QThread* guiThread = thread();
        QMetaObject::invokeMethod(controller, [controller]() {
            controller->shutdown();
        }, Qt::BlockingQueuedConnection);
        QMetaObject::invokeMethod(controller, [controller, guiThread]() {
            controller->moveToThread(guiThread);
        }, Qt::BlockingQueuedConnection);
        kohzuController_ = nullptr;
        kohzuThread_.quit();
        kohzuThread_.wait(1500);
        delete controller;
        writeStartupTrace(QStringLiteral("shutdownWorkers kohzu done"));
    }
    else
    {
        kohzuThread_.quit();
        kohzuThread_.wait(1500);
    }
    writeStartupTrace(QStringLiteral("shutdownWorkers end"));
}

} // namespace ct
