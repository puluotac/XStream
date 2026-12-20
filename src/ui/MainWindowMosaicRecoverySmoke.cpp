#include "ui/MainWindow.h"
#include "core/io/ImageFileIo.h"
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFile>
#include <QLineEdit>
#include <QPushButton>
#include <QSpinBox>
#include <QTextEdit>
#include <QTimer>

namespace ct
{
void MainWindow::runMosaicRecoverySmoke()
{
    if (!qEnvironmentVariableIsSet("CT_UI_SMOKE") || !qEnvironmentVariableIsSet("CT_MOSAIC_RECOVERY_TEST")) return;
    const auto root=QDir(qEnvironmentVariable("CT_UI_SMOKE"));
    const bool chain=qEnvironmentVariableIsSet("CT_MOSAIC_REPLAY_FIXTURE");
    const auto path=root.filePath(chain ? "synthetic-acquisition/mosaic_manifest.json" : "fixture/mosaic_manifest.json");
    try {
        const auto m=recovery::readJson(path);
        if (chain ? m["TEST_ENQUEUED_COUNT"]!=4 : m["SOFTWARE_VERSION"]!="test")
            throw std::runtime_error("Expected a synthetic fixture.");
    } catch (...) {QCoreApplication::exit(60);return;}
    cameraWarmOpenComplete_=true;
    cameraWarmOpenCompletedMs_=0;
    mosaicReconManifestEdit_->setText(path);
    mosaicReconRadius_->setValue(128);
    alphaSpin_->setValue(99); // Settings frozen in fixture should win.
    mosaicReconResumeButton_->click();
    auto *poll=new QTimer(this);
    connect(poll,&QTimer::timeout,this,[this,poll,root,path]{
        if (QApplication::activeModalWidget() || mosaicChecking_ || mosaicRecoveringJobs_ || mosaicReconBusy_ || controller_.isBusy() ||
            !activeQueueJobPath_.isEmpty() || !reconQueuePaths_.isEmpty()) return;
        poll->stop();
        QFile log(root.filePath("recovery.log"));
        if (log.open(QIODevice::WriteOnly)) log.write(logEdit_->toPlainText().toUtf8());
        try {
            auto plan=recovery::inspect(path,recovery::Check::Compute,std::atomic_bool(false));
            const auto dir=recovery::outputFolder(plan.root,128);
            const auto report=recovery::readJson(QDir(dir).filePath("reconstruction.json"));
            grab().save(root.filePath("recovery_complete.png"));
            QCoreApplication::exit(plan.done==4 && report["COMPLETED"].toBool() &&
                report["TILE_SETTINGS"].toObject()["PHASE"].toObject()["ALPHA_RATIO"]==37 &&
                report["SLICES"].toInt()==QDir(dir).entryList({"Slice_*.tif"},QDir::Files).size() ? 0 : 62);
        } catch (...) {QCoreApplication::exit(61);}
    });
    poll->start(100);
    QTimer::singleShot(180000,this,[]{QCoreApplication::exit(63);});
}
// Only the motor responses and camera source are simulated here. The real
// router, writer, beam monitor and GUI stop/finish callbacks stay connected.
void MainWindow::simulateMonitoredMosaicTile()
{
    const auto &m=mosaicFormalRecord_;
    const auto dir=ctSettings_.savePath;
    const auto n=m.value("PROJECTION_COUNT").toInt();
    const bool fly=m.value("SCAN_MODE")=="FlyScan",reverse=mosaicFormalTileReverse_;
    ctSettings_.mode=fly ? CtAcquisitionMode::FlyScan : CtAcquisitionMode::StepAndShoot;
    ctSettings_.logicalBeginningAngleDeg=ctBeginningAngleSpin_->value();
    ctSettings_.reverseAngle=reverse;
    ctSettings_.beginningAngleDeg=ctBeginningAngleSpin_->value()+(reverse?180:0);
    ctSettings_.projectionCount=n;
    ctSettings_.flatCount=m.value("FLAT_COUNT").toInt();
    ctSettings_.flatGap=m.value("FLAT_GAP").toInt();
    ctSettings_.flatMoveDistanceUm=mosaicFormalFlatMove_->value();
    auto &cam=ctSettings_.camera;
    cam.roiWidth=m.value("IMAGE_WIDTH").toInt();
    cam.roiHeight=m.value("IMAGE_HEIGHT").toInt();
    ctSettings_.reconConfig.geometry.volW=cam.roiWidth;
    ctSettings_.reconConfig.geometry.volH=cam.roiHeight;
    cam.roiX=cameraRoiXSpin_->value();
    cam.roiY=cameraRoiYSpin_->value();
    cam.exposureValue=cameraExposureSpin_->value();
    cam.exposureUnit=PvcamExposureUnit::Milliseconds;
    cam.rawFrameStride=ctSettings_.rawFrameStride=m.value("RAW_STRIDE").toInt();
    cam.baselineRawFramePeriodMs=ctSettings_.rawFramePeriodMs=m.value("RAW_PERIOD_MS").toDouble();
    ctSettings_.reconConfig.io.filePattern180="alignment180.tif";
    ctProjectionIndex_=ctFrameSavedCount_=0;
    actualCtImageSizeKnown_=true;
    actualCtImageWidth_=cam.roiWidth;
    actualCtImageHeight_=cam.roiHeight;
    ctManifestPath_=QDir(dir).filePath("scan_manifest.json");
    ctFlyFrames_.clear();
    ctCor180Frame_={};
    ctCorReferenceCaptured_=ctStopRequested_=false;
    ctPendingFinishErrorMessage_.clear();
    ctWriterFinishRequestedMs_=0;
    ctRunning_=true;
    mosaicWriterPending_=true;
    ctAcquisitionStartedMs_=QDateTime::currentMSecsSinceEpoch();
    BeamScan scan{dir,n,reverse,ctSettings_.logicalBeginningAngleDeg,m.value("LAST_GOOD_FLAT_P99").toDouble()};
    // Exercise back-pressure with a small step queue. Continuous acquisition
    // uses the normal bounded writer and must still reject a full queue.
    ctWriterThreads_=fly ? kAcquisitionWriterThreadLimit : 2;
    ctWriterQueueCapacity_=fly ? kCtFramePoolCapacity-ctWriterThreads_-2 : 32;
    QMetaObject::invokeMethod(ctWriter_,[this,scan] {
        ctWriter_->configure(ctWriterThreads_,ctWriterQueueCapacity_);
        ctWriter_->startMonitored(scan);
    },Qt::BlockingQueuedConnection);
    if (fly) {
        ContinuousFrameRouteSettings route;
        route.savePath=dir;
        route.flyScan=route.autoCor=true;
        route.reverseAngle=reverse;
        route.projectionCount=n;
        route.extension="tif";
        route.padding=7;
        route.previewEnabled=false;
        route.alignment180Path=QDir(dir).filePath("alignment180.tif");
        ctContinuousRouter_->configure(route,ctWriter_);
        ctContinuousRouter_->start();
    }
    // Positive entries are projection numbers, negatives are flats, zero is the endpoint.
    QVector<int> order;
    int flatIndex=0;
    ctFlatGroups_.clear();
    auto flats=[&](int after) {
        if (ctSettings_.flatCount>0)
            ctFlatGroups_.append({after==0 ? "start" : after==n ? "end" : "interval",
                                  after,flatIndex+1,ctSettings_.flatCount,ctSettings_.flatMoveDistanceUm});
        for (int i=0;i<ctSettings_.flatCount;++i) order.append(-(++flatIndex));
    };
    if (reverse && !fly) order.append(0);
    flats(0);
    if (reverse && fly) order.append(0);
    for (int i=0;i<n;++i) {
        if (i && ctSettings_.flatGap && i%ctSettings_.flatGap==0) flats(i);
        order.append(reverse ? n-i : i+1);
    }
    if (!reverse) order.append(0);
    flats(n);
    QString source;
    if (qEnvironmentVariableIsSet("CT_MOSAIC_REPLAY_FIXTURE"))
        source=QDir(qEnvironmentVariable("CT_UI_SMOKE")).filePath("source/"+
            recovery::tileName(mosaicFormalTiles_.last().value("INDEX").toInt()));
    const auto stage=qEnvironmentVariable("CT_MOSAIC_TEST_RECOVER");
    const bool blackout=stage=="loss" && mosaicFormalIndex_==2;
    if (stage=="camera") {
        finishCtAcquisition(false,"Simulated Kinetix setup failed before first frame");
        // A late completion must not schedule an initial move or rearm.
        startCtInitialMotorMove();
        startCtFlyInitialMove();
        if (ctWaitingForMotor_) QCoreApplication::exit(75);
        return;
    }
    auto *timer=new QTimer(this);
    connect(timer,&QTimer::timeout,this,[this,timer,dir,order,fly,blackout,n,stage,source,
                                        index=0,stream=0]() mutable {
        if (!ctRunning_ || ctStopRequested_ || ctSettings_.savePath!=dir) {
            timer->stop();
            timer->deleteLater();
            return;
        }
        if (index==order.size()) {
            timer->stop();
            timer->deleteLater();
            ctWriterFinishRequestedMs_=QDateTime::currentMSecsSinceEpoch();
            QMetaObject::invokeMethod(ctWriter_,"finish",Qt::QueuedConnection);
            return;
        }
        const int file=order[index++];
        if (stage=="stop" && file==4) {
            stopCtAcquisition();
            return;
        }
        const bool dark=(blackout && file>=4) || (stage=="single" && file==6);
        cv::Mat image;
        if (source.isEmpty() || dark) {
            image=cv::Mat(actualCtImageHeight_,actualCtImageWidth_,CV_16U,cv::Scalar(dark?500:10000));
        } else {
            const QString name=file<0 ? "Flat_0000001.tif" : file==0 ? "alignment180.tif" :
                QString("Tomo_%1.tif").arg(file,7,10,QLatin1Char('0'));
            image=readRaw16Tiff(QDir(source).filePath(name));
            if (image.empty()) {QCoreApplication::exit(76);return;}
        }
        if (fly && file>=0) {
            CameraFrame frame;
            frame.logicalIndex=stream;
            frame.frameIndex=100+stream*ctSettings_.rawFrameStride;
            frame.deviceFrameNumber=1000+stream*ctSettings_.rawFrameStride;
            frame.image=image;
            QString error;
            if (!ctContinuousRouter_->submitContinuousFrame(frame,&error)) {
                timer->stop();
                QFile log(QDir(qEnvironmentVariable("CT_UI_SMOKE")).filePath(stage+".log"));
                if (log.open(QIODevice::WriteOnly)) log.write((logEdit_->toPlainText()+"\n"+error).toUtf8());
                QCoreApplication::exit(73);
                return;
            }
            if (++stream==n+1) ctContinuousRouter_->continuousCaptureFinished(true,"simulated stream");
        } else {
            CtFrameSaveItem item;
            item.captureTimeMs=QDateTime::currentMSecsSinceEpoch();
            item.rawIndex=index;
            item.filePath=QDir(dir).filePath(file==0 ? "alignment180.tif" :
                QString("%1_%2.tif").arg(file<0?"Flat":"Tomo").arg(std::abs(file),7,10,QLatin1Char('0')));
            item.ownedImage=std::make_shared<cv::Mat>(image);
            ctWriter_->enqueue(item);
            if (file>0) ++ctProjectionIndex_;
            if (!file) ctCorReferenceCaptured_=true;
            ++ctFrameSavedCount_;
        }
    });
    timer->start(12);
}

// Hardware-free, separate-process acquisition test. The normal smoke
// dispatcher substitutes both motor replies and image capture. Only exercise
// a private child of the explicitly selected smoke-test directory.
void MainWindow::runResumeAcquisitionSmoke()
{
    if (!qEnvironmentVariableIsSet("CT_UI_SMOKE") || !qEnvironmentVariableIsSet("CT_MOSAIC_ACQUISITION_TEST")
        || motorConnected_) {QCoreApplication::exit(70);return;}
    QDir lab(qEnvironmentVariable("CT_UI_SMOKE"));
    const QString root=lab.filePath("synthetic-acquisition");
    const auto manifest=QDir(root).filePath("mosaic_manifest.json");
    const auto stage=qEnvironmentVariable("CT_MOSAIC_TEST_RECOVER");
    const bool fly=qEnvironmentVariable("CT_MOSAIC_TEST_MODE")=="fly";
    const bool chain=qEnvironmentVariableIsSet("CT_MOSAIC_REPLAY_FIXTURE");
    auto fail=[this,lab,stage](const QString &reason) {
        QFile f(lab.filePath(stage+".log"));
        if (f.open(QIODevice::WriteOnly)) f.write((logEdit_->toPlainText()+"\n"+reason).toUtf8());
        QCoreApplication::exit(71);
    };
    try {
        // A crash should restore the experiment path AND block acquisition
        // until the normal hardware recovery callback. A paused or recovered
        // session restores the same path without demanding a second stop.
        if (stage!="pause") {
            const auto prior=recovery::readJson(ctRecoveryStatePath());
            const bool interrupted=prior["STATE"]=="RUNNING" || prior["STATE"]=="STOPPING";
            if (interrupted!=ctRecoveryPending_)
                throw std::runtime_error("Restart ignored hardware recovery status.");
            if (prior["STATE"]!="COMPLETED" &&
                (QDir(ctSavePathEdit_->text())!=QDir(root) || QFileInfo(mosaicReconManifestEdit_->text())!=QFileInfo(manifest)))
                throw std::runtime_error("Experiment not located after restart.");
            if (interrupted) {
                emit kohzuController_->commandFinished("Kohzu recovery",true,"simulated idle");
                if (ctRecoveryPending_ || QFileInfo(recovery::readJson(ctRecoveryStatePath())["MOSAIC_MANIFEST"].toString())!=QFileInfo(manifest))
                    throw std::runtime_error("Lost experiment after hardware recovery.");
            }
        }
        motorConnected_=true;
        for (auto &a:motorAxes_) {a.active=false;a.hasPosition=true;a.currentValue=0.;}
        motorAxes_["Y"].currentValue=stage=="pause" ? 1500 : 3500;
        motorAxes_["R"].speedSpin->setValue(15.);
        cameraWarmOpenComplete_=true;
        cameraWarmOpenCompletedMs_=0;
        cameraRoiWidthSpin_->setValue(8);
        cameraRoiHeightSpin_->setValue(8);
        cameraRoiXSpin_->setValue(16);
        cameraRoiYSpin_->setValue(24);
        cameraExposureUnitCombo_->setCurrentText("ms");
        cameraExposureSpin_->setValue(200.);
        ctBeginningAngleSpin_->setValue(13.25);
        ctProjectionNumSpin_->setValue(8);
        ctFlyAllowedBlurSpin_->setValue(.1);
        mosaicFormalProjectionCount_->setValue(8);
        mosaicPreviewX0Count_->setValue(2);mosaicPreviewX90Count_->setValue(2);mosaicPreviewZCount_->setValue(1);
        mosaicPreviewX0Start_->setValue(50);mosaicPreviewX90Start_->setValue(60);mosaicPreviewZStart_->setValue(10);
        mosaicPreviewX0Step_->setValue(-10);mosaicPreviewX90Step_->setValue(10);
        mosaicFormalScanMode_->setCurrentIndex(fly?1:0);
        mosaicFormalFlatMove_->setValue(2000);
        mosaicFormalFlyFlatCount_->setValue(3);
        mosaicFormalFlatCount_->setValue(2);
        mosaicFormalFlatGap_->setValue(3);
        if (chain) {
            const auto fixture=recovery::readJson(lab.filePath("source/mosaic_manifest.json"));
            if (fixture["SOFTWARE_VERSION"]!="test" || fixture["PROJECTION_COUNT"]!=64)
                throw std::runtime_error("Only replay a generated phantom.");
            cameraRoiWidthSpin_->setValue(256);
            cameraRoiHeightSpin_->setValue(64);
            ctBeginningAngleSpin_->setValue(12.);
            ctProjectionNumSpin_->setValue(64);
            ctFlyAllowedBlurSpin_->setValue(1.);
            mosaicFormalProjectionCount_->setValue(64);
            mosaicFormalFlyFlatCount_->setValue(1);
            mosaicFormalFlatCount_->setValue(1);
            mosaicFormalFlatGap_->setValue(16);
            mosaicPreviewX0Step_->setValue(-88.4);
            mosaicPreviewX90Step_->setValue(-88.4);
            mosaicPixelSpin_->setValue(.65);
            mosaicReconRadius_->setValue(128);
            phaseEnableCheck_->setChecked(stage=="pause");
            energySpin_->setValue(18.54);
            distanceSpin_->setValue(.05);
            batchSpin_->setValue(8);
            zChunkSpin_->setValue(16);
        }
        timingCalibrationSettings_=timingCalibrationSettingsFromUi();
        timingCalibrationResult_.analysis.fittedPeriodMs=202.;
        timingCalibrationResult_.analysis.valid=true;
        timingCalibrationValid_=true;
        updateCtFlyDerivedParams();
        ctSavePathEdit_->setText(root);
        if (stage=="pause") {
            if (QFileInfo::exists(root)) throw std::runtime_error("Test needs a new directory.");
            alphaSpin_->setValue(37);
            startMosaicFormalAcquisition();
            if (mosaicRunning_) mosaicPauseButton_->click();
        } else {
            auto plan=recovery::inspect(manifest,recovery::Check::Acquisition,std::atomic_bool(false));
            if (plan.tiles.size()!=4 || plan.manifest["IMAGE_WIDTH"]!=(chain?256:8) ||
                plan.manifest["IMAGE_HEIGHT"]!=(chain?64:8) ||
                !plan.manifest["TEST_ENQUEUED_COUNT"].isDouble())
                throw std::runtime_error("Not an isolated recovery fixture.");
            alphaSpin_->setValue(93);
            mosaicPreviewX0Start_->setValue(307);
            ctBeginningAngleSpin_->setValue(56.);
            if (stage=="loss" && plan.good!=1) throw std::runtime_error("Pause state lost.");
            if (stage=="resume" && (plan.good!=2 || plan.tiles[2].quality["STATUS"]!="PROBABLE_LOSS"))
                throw std::runtime_error("Bad tile not identified after restarting.");
            if (stage=="repair" && plan.good!=4) throw std::runtime_error("Repairs did not complete.");
            if (stage=="redo" && (plan.good!=3 || plan.done!=3))
                throw std::runtime_error("Unexpected recovery point after a writer interruption.");
            mosaicResumeButton_->click();
        }
        if (!mosaicRunning_ && !mosaicChecking_) {fail("Formal acquisition did not start.");return;}
        auto *poll=new QTimer(this);
        connect(poll,&QTimer::timeout,this,[this,poll,stage,manifest,lab,fail,chain] {
            if (QApplication::activeModalWidget() || mosaicChecking_ || mosaicRunning_ || ctRunning_ ||
                !activeQueueJobPath_.isEmpty() || !reconQueuePaths_.isEmpty()) return;
            poll->stop();
            try {
                auto p=recovery::inspect(manifest,recovery::Check::Acquisition,std::atomic_bool(false));
                const bool partial=stage=="camera" || stage=="stop" || stage=="single";
                const int expected=stage=="pause" || stage=="bad_axis" ? 1 : stage=="loss"?2:partial?3:4;
                const int enqueued=stage=="repair" || partial ? 5 : stage=="finish" ? 6 : expected;
                auto m=p.manifest;
                const auto state=recovery::readJson(ctRecoveryStatePath());
                if (expected==4 ? state.contains("MOSAIC_MANIFEST") :
                    QFileInfo(state["MOSAIC_MANIFEST"].toString())!=QFileInfo(manifest))
                    throw std::runtime_error("Unexpected saved restart address.");
                if (p.good!=expected || (chain && p.done!=expected) || m["COMPLETED"].toBool()!=(expected==4) ||
                    m["TEST_ENQUEUED_COUNT"].toInt()!=enqueued)
                    throw std::runtime_error("Incorrect count after "+stage.toStdString()+": "+p.description().toStdString());
                if (stage=="loss" && p.tiles[2].quality["STATUS"]!="PROBABLE_LOSS")
                    throw std::runtime_error("Beam failure not isolated.");
                if (stage=="bad_axis" && (!m["ERROR"].toString().contains("stale Z") ||
                    QFileInfo::exists(p.root+"/Tile_0002") || motorAxes_["Y"].currentValue!=3500))
                    throw std::runtime_error("Motion started with unconfirmed Z.");
                if (partial) {
                    const auto scan=recovery::readJson(p.root+"/"+p.tiles.last().name()+"/scan_manifest.json");
                    const auto expectedCode=stage=="camera" ? "AcquisitionFailed" :
                        stage=="stop" ? "UserStopped" : "BeamQuality_REVIEW";
                    if (scan["FAILURE_CODE"]!=expectedCode || m["TILES"].toArray().size()!=4 ||
                        scan["COMPLETED"].toBool() || !m["PENDING_RETAKES"].toArray().contains(3))
                        throw std::runtime_error("Attempt lost or failure misclassified.");
                }
                if (stage=="finish" && p.tiles.last().name()!="Tile_0003_Take_05")
                    throw std::runtime_error("Did not resume the interrupted retake.");
                if (stage=="redo" && p.tiles.last().name()!="Tile_0003_Take_02")
                    throw std::runtime_error("Interrupted tile was not isolated.");
                for (auto &t:p.tiles) {
                    if (!t.acquired) continue;
                    auto r=t.record;
                    if (r["Y_SAMPLE_UM"]!=1500 || r["X0_UM"]!=50-t.cell.ix*(chain?88.4:10.) ||
                        r["LOGICAL_BEGINNING_ANGLE_DEG"]!=(chain?12.:13.25) || r["ACQUISITION_ORDER"]!=t.ordinal+1 ||
                        r["R_DIRECTION"]!=(t.reverse()?"reverse":"forward"))
                        throw std::runtime_error("Position, absolute Y, direction or angle changed.");
                    if (expected==4 && (t.cell.number==4 || (stage=="repair" && t.cell.number==2)) &&
                        !t.name().endsWith("_Take_02")) throw std::runtime_error("Original scan overwritten.");
                    const auto job=recovery::readJson(QDir(p.root).filePath(t.name()+"/Recon/reconstruction.json"));
                    if (job["SETTINGS"].toObject()["PHASE"].toObject()["ALPHA_RATIO"]!=37)
                        throw std::runtime_error("UI leaked into recovery job.");
                }
                QFile f(lab.filePath(stage+".log"));
                if (f.open(QIODevice::WriteOnly)) f.write((logEdit_->toPlainText()+"\nPASS "+p.description()).toUtf8());
                QCoreApplication::exit(0);
            } catch (const std::exception &e) {fail(QString::fromUtf8(e.what()));}
        });
        poll->start(50);
        QTimer::singleShot(90000,this,[]{QCoreApplication::exit(72);});
    } catch (const std::exception &e) {fail(QString::fromUtf8(e.what()));}
}
} // namespace ct
