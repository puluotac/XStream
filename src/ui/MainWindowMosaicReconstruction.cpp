#include "ui/MainWindow.h"
#include "core/stitch/Mosaic.h"
#include "core/stitch/MosaicPairs.h"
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
#ifdef Q_OS_WIN
#include <qt_windows.h>
#endif
#include "core/common/SliceGeometry.h"

namespace ct {
namespace {
class BackgroundIoPriority
{
public:
#ifdef Q_OS_WIN
    BackgroundIoPriority()
        : lowered_(SetThreadPriority(GetCurrentThread(), THREAD_MODE_BACKGROUND_BEGIN)!=0) {}
    ~BackgroundIoPriority()
    {
        if (lowered_) SetThreadPriority(GetCurrentThread(), THREAD_MODE_BACKGROUND_END);
    }
private:
    bool lowered_;
#endif
};
} // namespace

QWidget* MainWindow::createMosaicReconstructionPage()
{
    mosaicPairWorker_.setMaxThreadCount(1);
    mosaicPairWorker_.setThreadPriority(QThread::LowPriority);
    mosaicPairs_=std::make_shared<mosaic::PairCache>();
    mosaicPairStop_=std::make_shared<std::atomic_bool>(false);
    auto* page = new QWidget;
    auto* form = new QFormLayout(page);
    form->setRowWrapPolicy(QFormLayout::WrapLongRows);
    auto* note = new QLabel(QStringLiteral("选择实验的 mosaic_manifest.json。继续计算会检查投影和重建，按原参数补齐单套，再恢复配准与大切片。"), page);
    note->setWordWrap(true); form->addRow(note);
    auto* row = new QWidget(page); auto* layout = new QHBoxLayout(row); layout->setContentsMargins(0,0,0,0);
    mosaicReconManifestEdit_ = new QLineEdit(row); auto* browse = new QPushButton(QStringLiteral("Browse"), row);
    layout->addWidget(mosaicReconManifestEdit_, 1); layout->addWidget(browse); form->addRow(QStringLiteral("Mosaic manifest"), row);
    connect(browse, &QPushButton::clicked, this, [this] {
        if (mosaicRecoveringJobs_ || mosaicReconBusy_ || mosaicChecking_) return;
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
    mosaicReconResumeButton_=new QPushButton(QStringLiteral("检查并继续重建、配准和拼接"),page);
    form->addRow(mosaicReconResumeButton_);
    connect(mosaicReconResumeButton_,&QPushButton::clicked,this,[this]{inspectMosaic(recovery::Check::Compute);});
    connect(mosaicReconStartButton_, &QPushButton::clicked, this, &MainWindow::startMosaicReconstruction); connect(mosaicReconStopButton_, &QPushButton::clicked, this, &MainWindow::stopMosaicReconstruction);
    mosaicReconStatus_ = new QLabel(QStringLiteral("Select a completed Mosaic manifest."), page); mosaicReconStatus_->setWordWrap(true); form->addRow(mosaicReconStatus_);
    auto* scroll = new QScrollArea; scroll->setObjectName(QStringLiteral("mosaicReconstructionPage")); scroll->setWidgetResizable(true); scroll->setWidget(page); return scroll;
}

void MainWindow::submitMosaicNeighbours(const QString &projection,const QString &output)
{
    const QDir tile(projection);
    if (!mosaicPairStop_ || mosaicReconBusy_ || projection.isEmpty() || !tile.dirName().startsWith("Tile_") ||
        QDir(output)!=QDir(tile.filePath("Recon"))) return;
    auto root=tile;
    if (!root.cdUp()) return;
    const auto manifest=root.absoluteFilePath("mosaic_manifest.json");
    if (!QFileInfo::exists(manifest)) return;
    const auto dir=tile.dirName();
    const double radius=mosaicReconRadius_->value();
    const auto cancel=mosaicPairStop_;
    const auto pairs=mosaicPairs_;
    // At most one low priority CPU matcher. Never block the reconstruction
    // queue or make a failed speculative match fail a successful scan.
    mosaicPairWorker_.start([this,manifest,dir,radius,cancel,pairs] {
        const BackgroundIoPriority priority;
        QString message;
        QElapsedTimer timer;
        timer.start();
        try {
            const auto count=prepareMosaicPairs(manifest,dir,radius,*pairs,*cancel);
            if (count) message=QString("Mosaic %1: prepared %2 neighbour match(es) in %3 s.")
                .arg(dir).arg(count).arg(timer.elapsed()/1000.,0,'f',1);
        } catch (const std::exception &e) {
            message=QString("Mosaic %1: deferred matching to final registration (%2).").arg(dir,QString::fromUtf8(e.what()));
        }
        if (!message.isEmpty() && !cancel->load())
            QMetaObject::invokeMethod(this,[this,message] { if (!shuttingDown_) appendLog(message); },Qt::QueuedConnection);
    });
}

void MainWindow::startMosaicReconstruction()
{
    launchMosaicFusion(false);
}

void MainWindow::launchMosaicFusion(bool resume,bool newVersion)
{
    if (shuttingDown_ || mosaicReconBusy_ || mosaicRecoveringJobs_ || mosaicChecking_) return;
    const QString manifest = QFileInfo(mosaicReconManifestEdit_->text().trimmed()).absoluteFilePath();
    if (!QFileInfo(manifest).isFile()) { mosaicReconStatus_->setText(QStringLiteral("Mosaic manifest does not exist.")); return; }
    const int radius = qMax(1, qRound(mosaicReconRadius_->value()));
    const auto root=QFileInfo(manifest).absolutePath();
    const QString output=recovery::outputFolder(root,radius,newVersion);
    if (!resume && QFileInfo::exists(output)) {
        mosaicReconStatus_->setText(QStringLiteral("已有输出，请点击下方的继续按钮。%1").arg(output));
        return;
    }
    QJsonObject processing{{"RECONSTRUCTION_RADIUS_PX", radius}, {"RECONSTRUCTION_FEATHER_PX", 0.0},
                           {"RESUME",resume}};
    if (ctRunning_ || mosaicRunning_ || controller_.isBusy() || !reconQueuePaths_.isEmpty()) {
        processing["FUSION_BACKEND"]="cpu";
        processing["SLICE_CACHE_MIB"]=2048;
        processing["READ_THREADS"]=2;
        processing["WRITE_QUEUE_BLOCKS"]=2;
        processing["TIFF_WRITERS"]=1;
        processing["MATCH_WORKERS"]=1;
    }
    // Stop speculative work without waiting on the UI. Any unfinished edge
    // is refitted during the complete global solve, using the current R.
    mosaicPairStop_->store(true);
    mosaicPairWorker_.clear();
    mosaicPairStop_=std::make_shared<std::atomic_bool>(false);
    if (mosaicReconThread_.joinable()) mosaicReconThread_.join(); mosaicReconCancel_.store(false); mosaicReconBusy_ = true; mosaicReconStartButton_->setEnabled(false); mosaicReconStopButton_->setEnabled(true); mosaicReconStatus_->setText(QStringLiteral("Mosaic reconstruction running...\nOutput: %1").arg(output));
    // A coverage preview can start independently while a formal volume is being saved.
    // Its generation counter must never discard this worker's completion callback.
    mosaicReconResumeButton_->setEnabled(false);
    mosaicReconThread_ = std::thread([this, manifest, output, processing,radius,root,resume] {
        QString error;
        auto actual=output;
        const auto log=[this](const QString& line) {
            QMetaObject::invokeMethod(this, [this, line] {
                if (shuttingDown_) return;
                mosaicReconStatus_->setText(line);
                appendLog(QStringLiteral("Mosaic recon: ") + line);
            }, Qt::QueuedConnection);
        };
        try {
            try {
                stitchMosaic(manifest,actual,"Recon",mosaicReconCancel_,log,processing,mosaicPairs_.get());
            } catch (const MosaicInputsChanged &) {
                if (!resume || mosaicReconCancel_) throw;
                actual=recovery::outputFolder(root,radius,true);
                log("Mosaic inputs changed. Original output preserved. Starting new fusion in "+actual);
                stitchMosaic(manifest,actual,"Recon",mosaicReconCancel_,log,processing,mosaicPairs_.get());
            }
        }
        catch (const std::exception& e) { error = QString::fromUtf8(e.what()); }
        QMetaObject::invokeMethod(this, [this, error, actual] {
            if (!shuttingDown_) finishMosaicReconstruction(error.isEmpty(), error, actual);
        }, Qt::QueuedConnection);
    });
}

void MainWindow::stopMosaicReconstruction()
{
    if (mosaicRecoveringJobs_) {
        mosaicAutoFusionManifest_.clear();
        for (int i=int(reconQueuePaths_.size())-1;i>=0;--i) {
            const auto &path=reconQueuePaths_.at(i);
            if (path!=activeQueueJobPath_ && recoveringMosaicJob(path)) reconQueuePaths_.removeAt(i);
        }
        if (recoveringMosaicJob(activeQueueJobPath_)) stopReconstruction();
        else finishRecoveryQueue();
        refreshReconQueue();
        return;
    }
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
    if (!mosaicRunning_) mosaicExperimentLock_.reset();
    mosaicReconResumeButton_->setEnabled(true);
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
