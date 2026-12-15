#include "ui/MainWindow.h"
#include "core/stitch/Mosaic.h"
#include <QFileDialog>
#include <QFileInfo>
#include <QDir>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QDoubleSpinBox>
#include <QJsonObject>
#include <QPushButton>
#include <QScrollArea>
#include <QTimer>
#include <QCoreApplication>
#include <QFile>
#include <QJsonDocument>
#include "core/common/SliceGeometry.h"

namespace ct {
QWidget* MainWindow::createMosaicReconstructionPage()
{
    auto* page = new QWidget;
    auto* form = new QFormLayout(page);
    form->setRowWrapPolicy(QFormLayout::WrapLongRows);
    auto* note = new QLabel(QStringLiteral("Select mosaic_manifest.json after OfflineFBP finishes. Mosaic uses matched float32 slices to refine measured positions. Multi-height scans also use the shared Z overlap. Output is saved in MosaicRecon_Rxxxx beside the manifest."), page);
    note->setWordWrap(true); form->addRow(note);
    auto* row = new QWidget(page); auto* layout = new QHBoxLayout(row); layout->setContentsMargins(0,0,0,0);
    mosaicReconManifestEdit_ = new QLineEdit(row); auto* browse = new QPushButton(QStringLiteral("Browse"), row);
    layout->addWidget(mosaicReconManifestEdit_, 1); layout->addWidget(browse); form->addRow(QStringLiteral("Mosaic manifest"), row);
    connect(browse, &QPushButton::clicked, this, [this] {
        const QString p = QFileDialog::getOpenFileName(this, QStringLiteral("Select mosaic_manifest.json"), {}, QStringLiteral("JSON (*.json)"));
        if (!p.isEmpty()) mosaicReconManifestEdit_->setText(QDir::toNativeSeparators(p));
    });
    mosaicReconRadius_ = new QDoubleSpinBox(page); mosaicReconRadius_->setRange(1, 100000); mosaicReconRadius_->setDecimals(0); mosaicReconRadius_->setSingleStep(10); mosaicReconRadius_->setValue(1600);
    mosaicReconRadius_->setButtonSymbols(QAbstractSpinBox::NoButtons);
    connect(mosaicReconRadius_,qOverload<double>(&QDoubleSpinBox::valueChanged),this,[this] { updateMosaicPlan(); });
    updateMosaicPlan();
    mosaicReconRadius_->setToolTip(QStringLiteral("Trusted circular radius in pixels. To cover the center of a rectangular grid cell, use R greater than half its diagonal.")); form->addRow(QStringLiteral("拼接 R（像素）"), mosaicReconRadius_);
    auto* buttons = new QWidget(page); auto* bl = new QHBoxLayout(buttons); bl->setContentsMargins(0,0,0,0);
    mosaicReconStartButton_ = new QPushButton(QStringLiteral("Start Mosaic Recon"), buttons); mosaicReconStopButton_ = new QPushButton(QStringLiteral("Stop"), buttons); mosaicReconStopButton_->setEnabled(false);
    bl->addWidget(mosaicReconStartButton_); bl->addWidget(mosaicReconStopButton_); form->addRow(buttons);
    connect(mosaicReconStartButton_, &QPushButton::clicked, this, &MainWindow::startMosaicReconstruction); connect(mosaicReconStopButton_, &QPushButton::clicked, this, &MainWindow::stopMosaicReconstruction);
    mosaicReconStatus_ = new QLabel(QStringLiteral("Select a completed Mosaic manifest."), page); mosaicReconStatus_->setWordWrap(true); form->addRow(mosaicReconStatus_);
    auto* scroll = new QScrollArea; scroll->setObjectName(QStringLiteral("mosaicReconstructionPage")); scroll->setWidgetResizable(true); scroll->setWidget(page); return scroll;
}

void MainWindow::startMosaicReconstruction()
{
    if (shuttingDown_ || mosaicReconBusy_) return;
    const QString manifest = QFileInfo(mosaicReconManifestEdit_->text().trimmed()).absoluteFilePath();
    if (!QFileInfo(manifest).isFile()) { mosaicReconStatus_->setText(QStringLiteral("Mosaic manifest does not exist.")); return; }
    const int radius = qMax(1, qRound(mosaicReconRadius_->value()));
    const QString output = QDir(QFileInfo(manifest).absolutePath()).filePath(QStringLiteral("MosaicRecon_R%1").arg(radius));
    if (QFileInfo::exists(output)) { mosaicReconStatus_->setText(QStringLiteral("Output already exists. Move it or choose another R: %1").arg(output)); return; }
    QJsonObject processing{{"RECONSTRUCTION_RADIUS_PX", radius}, {"RECONSTRUCTION_FEATHER_PX", 0.0}};
    if (mosaicReconThread_.joinable()) mosaicReconThread_.join(); mosaicReconCancel_.store(false); mosaicReconBusy_ = true; mosaicReconStartButton_->setEnabled(false); mosaicReconStopButton_->setEnabled(true); mosaicReconStatus_->setText(QStringLiteral("Mosaic reconstruction running...\nOutput: %1").arg(output));
    // A coverage preview can start independently while a formal volume is being saved.
    // Its generation counter must never discard this worker's completion callback.
    mosaicReconThread_ = std::thread([this, manifest, output, processing] {
        QString error;
        try {
            stitchMosaic(manifest, output, QStringLiteral("Recon"), mosaicReconCancel_, [this](const QString& line) {
                QMetaObject::invokeMethod(this, [this, line] {
                    if (shuttingDown_) return;
                    mosaicReconStatus_->setText(line);
                    appendLog(QStringLiteral("Mosaic recon: ") + line);
                }, Qt::QueuedConnection);
            }, processing);
        }
        catch (const std::exception& e) { error = QString::fromUtf8(e.what()); }
        QMetaObject::invokeMethod(this, [this, error, output] {
            if (!shuttingDown_) finishMosaicReconstruction(error.isEmpty(), error, output);
        }, Qt::QueuedConnection);
    });
}

void MainWindow::stopMosaicReconstruction()
{
    if (!mosaicReconBusy_) return; mosaicReconCancel_.store(true); mosaicReconStopButton_->setEnabled(false); mosaicReconStatus_->setText(QStringLiteral("Stopping Mosaic..."));
}

void MainWindow::runMosaicStitchSmoke()
{
    if (!qEnvironmentVariableIsSet("CT_UI_SMOKE") || !qEnvironmentVariableIsSet("CT_MOSAIC_STITCH_TEST"))
        return;
    const auto manifest = qEnvironmentVariable("CT_MOSAIC_STITCH_TEST");
    const int radius = qEnvironmentVariableIntValue("CT_MOSAIC_TEST_RADIUS");
    if (radius > 0) mosaicReconRadius_->setValue(radius);
    const QDir output(QFileInfo(manifest).dir().filePath(QStringLiteral("MosaicRecon_R%1").arg(qRound(mosaicReconRadius_->value()))));
    if (output.exists()) { QCoreApplication::exit(41); return; }
    mosaicReconManifestEdit_->setText(manifest);
    mosaicReconStartButton_->click();
    if (!mosaicReconBusy_ || mosaicReconStartButton_->isEnabled()) { QCoreApplication::exit(42); return; }
    // Simulate a changed preview source while the formal worker is running.
    ++projectionStitchGeneration_;
    auto *poll = new QTimer(this);
    connect(poll, &QTimer::timeout, this, [this, poll, output] {
        if (mosaicReconBusy_) return;
        poll->stop();
        QFile record(output.filePath("reconstruction.json"));
        QJsonObject result;
        if (record.open(QIODevice::ReadOnly)) result = QJsonDocument::fromJson(record.readAll()).object();
        const QString warning = result["COVERAGE"].toObject().value("WARNING").toString();
        const bool ok = result["COMPLETED"].toBool()
            && result["SLICE_COORDINATE_SYSTEM"] == sliceGeometry::coordinateSystem
            && result["SLICES"].toInt() == output.entryList({"Slice_*.tif"}, QDir::Files).size()
            && (warning.isEmpty() || mosaicReconStatus_->text().contains(warning))
            && mosaicReconStartButton_->isEnabled() && !mosaicReconStopButton_->isEnabled();
        grab().save(QDir(qEnvironmentVariable("CT_UI_SMOKE")).filePath("mosaic_finished.png"));
        QCoreApplication::exit(ok ? 0 : 43);
    });
    poll->start(100);
    QTimer::singleShot(600000, this, [] { QCoreApplication::exit(44); });
}

void MainWindow::finishMosaicReconstruction(bool ok, const QString& message, const QString& output)
{
    if (mosaicReconThread_.joinable()) mosaicReconThread_.join(); mosaicReconBusy_ = false; mosaicReconStartButton_->setEnabled(true); mosaicReconStopButton_->setEnabled(false);
    if (ok) {
        const QString completed = QStringLiteral("Mosaic reconstruction completed: %1").arg(output);
        QFile record(QDir(output).filePath("reconstruction.json"));
        QString warning;
        if (record.open(QIODevice::ReadOnly)) {
            const auto result = QJsonDocument::fromJson(record.readAll()).object();
            warning = result.value("REGISTRATION_WARNING").toString();
            const auto coverage = result.value("COVERAGE").toObject().value("WARNING").toString();
            if (!coverage.isEmpty()) warning += (warning.isEmpty() ? QString() : QStringLiteral("\n")) + coverage;
        }
        mosaicReconStatus_->setText(warning.isEmpty() ? completed : completed + '\n' + warning);
        appendLog(completed);
    }
    else { mosaicReconStatus_->setText(QStringLiteral("Mosaic reconstruction failed: %1").arg(message)); appendLog(QStringLiteral("Mosaic reconstruction failed: ") + message); }
}
}
