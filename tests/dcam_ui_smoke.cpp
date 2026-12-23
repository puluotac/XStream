// Manual integration test for an attached C13440. Uses the real buttons,
// worker thread, preview, timing calculator, TIFF writer and frame router.
#include "ui/MainWindow.h"
#include "core/io/ImageFileIo.h"
#include <QApplication>
#include <QComboBox>
#include <QDir>
#include <QFile>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QSpinBox>
#include <QTabWidget>
#include <QTextEdit>
#include <QTimer>
#include <cmath>

namespace ct
{
void MainWindow::runDcamUiSmoke(const QString& path, bool longTest)
{
    const QDir out(path);
    const int count = longTest ? 1080 : 12;
    const int stride = longTest ? 1 : 2;
    cameraSaveDirEdit_->setText(out.path());
    cameraSnapPrefixEdit_->setText("orca_");
    cameraSnapIndexSpin_->setValue(0);
    cameraSnapPaddingSpin_->setValue(4);
    cameraExposureUnitCombo_->setCurrentText("ms");
    cameraExposureSpin_->setValue(10);
    cameraResetRoiButton_->click();
    auto* timer = new QTimer(this);
    connect(timer, &QTimer::timeout, this, [this, timer, out, count, stride, phase = 0, ticks = 0]() mutable {
        auto finish = [&](int result, const QString& text) {
            timer->stop();
            QFile report(out.filePath("ui-result.txt"));
            if (report.open(QIODevice::WriteOnly)) {
                report.write(QString("%1 phase=%2 %3\n%4\n%5\n").arg(result).arg(phase).arg(text)
                    .arg(cameraStateLabel_->text(), logEdit_->toPlainText()).toUtf8());
            }
            QCoreApplication::exit(result);
        };
        auto live = [&](int w, int h) {
            return cameraLiveRunning_ && cameraPreviewFitInitialized_ && cameraPreviewFrameCount_ >= 4
                && lastCameraSaveFrame_.type() == CV_16UC1 && lastCameraSaveFrame_.cols == w
                && lastCameraSaveFrame_.rows == h && cameraLiveButton_->text() == "Close Live";
        };
        auto verifyTiff = [&](const QString& name, int w, int h) {
            const auto pixels = readImageFile(out.filePath(name));
            return pixels.type() == CV_16UC1 && pixels.cols == w && pixels.rows == h;
        };
        if (++ticks > (phase == 9 ? 2500 : 450) || cameraStateLabel_->text().startsWith("Error")) {
            finish(21, "Timeout or DCAM failure");
            return;
        }
        try {
            switch (phase) {
            case 0:
                cameraLiveButton_->click();
                break;
            case 1:
                if (!live(2048, 2048)) return;
                if (!grab().save(out.filePath("live.png"))) return finish(22, "Screenshot failed");
                cameraSnapButton_->click();
                break;
            case 2:
                if (cameraSnapSaveInProgress_) return;
                if (!verifyTiff("orca_0000.tiff", 2048, 2048)) return finish(23, "Live Snap");
                cameraRoiXSpin_->setValue(405);
                cameraRoiYSpin_->setValue(611);
                cameraRoiWidthSpin_->setValue(642);
                cameraRoiHeightSpin_->setValue(481);
                cameraApplyRoiButton_->click();
                break;
            case 3:
                if (!live(640, 480)) return;
                if (cameraRoiXSpin_->value() != 404 || cameraRoiYSpin_->value() != 608)
                    return finish(24, "ROI alignment");
                cameraExposureSpin_->setValue(20);
                break;
            case 4:
                if (!live(640, 480) || (!cameraStateLabel_->text().contains("20.")
                    && !cameraStateLabel_->text().contains("19.99"))) return;
                cameraResetRoiButton_->click();
                break;
            case 5:
                if (!live(2048, 2048)) return;
                cameraLiveButton_->click();
                break;
            case 6:
                if (cameraLiveRunning_ || !cameraLiveButton_->isEnabled()) return;
                cameraExposureSpin_->setValue(10);
                cameraSnapButton_->click();
                break;
            case 7:
                if (!cameraLiveButton_->isEnabled()) return;
                if (!verifyTiff("orca_0001.tiff", 2048, 2048)) return finish(25, "Single Snap");
                ctModeTabs_->setCurrentIndex(1);
                ctTimingCalibrateButton_->click();
                break;
            case 8:
                if (timingCalibrationRunning_) return;
                if (!timingCalibrationValid_) return finish(26, "Timing calibration");
                if (timingCalibrationResult_.readout.pulseUs != 33334 ||
                    std::abs(timingCalibrationResult_.readout.estimatedRowSpanMs(0, 2048) - 9.9685) > 0.01)
                    return finish(31, "Unexpected ORCA line timing");
                if (!grab().save(out.filePath("timing.png"))) return finish(32, "Timing screenshot failed");
                // Exercise the calibrated Fly calculation only; never start motion.
                ctModeTabs_->setCurrentIndex(2);
                ctProjectionNumSpin_->setValue(1080);
                ctFlyAllowedBlurSpin_->setValue(1.0);
                updateCtFlyDerivedParams();
                if (ctModeTabs_->currentIndex() != 2 || ctFlyRawFrameStride_ != 2
                    || std::abs(ctFlyDerivedSpeedDegPerSec_ - 2.5) > 0.01)
                    return finish(33, "Unexpected rolling-shutter Fly plan");
                if (!grab().save(out.filePath("fly-plan.png"))) return finish(34, "Fly screenshot failed");
                ctModeTabs_->setCurrentIndex(3);
                ctSavePathEdit_->setText(out.filePath("series"));
                ctProjectionNumSpin_->setValue(count);
                ctTimeSeriesRawFrameStrideSpin_->setValue(stride);
                if (ctModeTabs_->currentIndex() != 3 || !ctStartButton_->isEnabled())
                    return finish(27, "2D not available");
                ctStartButton_->click();
                break;
            case 9: {
                if (ctRunning_) return;
                const auto files = QDir(out.filePath("series")).entryList({"Frame_*.tif"}, QDir::Files);
                if (files.size() != count || ctTimeSeriesFrames_.size() != count || ctContinuousDeviceDroppedFrames_ != 0
                    || ctContinuousRawFrames_ != (count - 1) * stride + 1)
                    return finish(28, "2D writer or metadata");
                qint64 previous = -1;
                for (const auto& frame : ctTimeSeriesFrames_) {
                    const qint64 us = frame.value("DEVICE_TIMESTAMP_US").toInteger();
                    if (us <= previous || frame.value("BOF_TIMESTAMP_NS").toInteger() != us * 1000
                        || frame.value("EOF_TIMESTAMP_NS").toInteger() != 0
                        || (previous >= 0 && std::abs(us - previous - 33334LL * stride) > 100))
                        return finish(35, "Unexpected ORCA device timestamp");
                    previous = us;
                }
                for (const auto& file : files)
                    if (!verifyTiff("series/" + file, 2048, 2048)) return finish(29, "Invalid 2D TIFF");
                cameraLiveButton_->click();
                break;
            }
            case 10:
                if (!live(2048, 2048)) return;
                cameraExposureSpin_->setValue(1);
                break;
            case 11:
                if (!live(2048, 2048) || !cameraStateLabel_->text().contains("| 1.00")) return;
                cameraExposureSpin_->setValue(10);
                break;
            case 12:
                if (!live(2048, 2048) || !cameraStateLabel_->text().contains("| 10.00")) return;
                // Exit with live streaming to exercise the window shutdown path.
                return finish(0, "PASS Live, Snap, ROI, exposure, reset, close, single, timing, Fly plan only, 2D, timestamps, reopen");
            }
        } catch (const std::exception& e) {
            return finish(30, QString::fromUtf8(e.what()));
        }
        ++phase;
        ticks = 0;
    });
    timer->start(60);
}
} // namespace ct
