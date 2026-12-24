#include "ui/MainWindow.h"
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonDocument>
#include <QJsonArray>
#include <QLabel>
#include <QLineEdit>
#include <QDoubleSpinBox>
#include <QSpinBox>
#include <QTimer>
#include <QCoreApplication>
#include <algorithm>

namespace ct {
void MainWindow::requestProjectionStitch(const QString& path,bool save) {
    if(path.trimmed().isEmpty()){appendLog("Select mosaic_preview_manifest.json first.");return;}
    if(shuttingDown_)return;
    const QString clean=QFileInfo(path).absoluteFilePath();
    if(projectionStitchPath_!=clean){projectionStitchSave_=false;projectionMaps_={};
        if(projectionStitchBusy_)projectionStitchCancel_.store(true);++projectionStitchGeneration_;}
    projectionStitchPath_=clean;
    projectionStitchPending_=true;projectionStitchSave_=projectionStitchSave_||save;
    if(!projectionStitchBusy_)startPendingProjectionStitch();
}
void MainWindow::startPendingProjectionStitch() {
    if(shuttingDown_||projectionStitchBusy_||!projectionStitchPending_)return;
    if(projectionStitchThread_.joinable())projectionStitchThread_.join();
    QFile file(projectionStitchPath_);QJsonParseError error;
    if(!file.open(QIODevice::ReadOnly)){appendLog("Cannot read preview manifest.");projectionStitchPending_=false;return;}
    const auto manifest=QJsonDocument::fromJson(file.readAll(),&error).object();
    if(error.error!=QJsonParseError::NoError||manifest.value("TYPE").toString()!="CT_STREAM_MOSAIC_PREVIEW"){
        appendLog("Select mosaic_preview_manifest.json (projection preview, not formal CT).");projectionStitchPending_=false;return;}
    const auto path=projectionStitchPath_;const bool save=projectionStitchSave_;const double pixel=mosaicPixelSpin_->value();
    const int generation=projectionStitchGeneration_;projectionStitchPending_=false;projectionStitchSave_=false;
    projectionStitchBusy_=true;projectionStitchCancel_.store(false);
    projectionStitchThread_=std::thread([this,path,manifest,pixel,save,generation]{
        QString failure,output;
        try{
            auto result=stitchProjectionPreview(path,manifest,pixel,save,projectionStitchCancel_,[this,generation](int phase,const ProjectionMap& map){
                QMetaObject::invokeMethod(this,[this,generation,phase,map]{if(shuttingDown_||generation!=projectionStitchGeneration_)return;
                    const bool firstMap=projectionMaps_[phase].image.empty();
                    projectionMaps_[phase]=map;
                    // R0 is recomputed on each R90 update. Never flash the
                    // completed first view over the newer second view.
                    if ((phase==0 && !projectionMaps_[1].image.empty()) || controller_.isBusy() ||
                        mosaicReconBusy_ || mosaicFormalMode_ || ctRunning_) return;
                    if (firstMap) reconPreviewFitInitialized_=false;
                    findChild<QLabel*>("rightImageTitle")->setText(
                        QStringLiteral("Mosaic %1/Z  ·  %2/%3")
                            .arg(phase ? "X90" : "X0")
                            .arg(map.report.value("CAPTURED").toInt())
                            .arg(map.report.value("PLANNED").toInt()));
                    showRightImage(map.image,true,phase);
                },Qt::QueuedConnection);
            });output=result.outputDirectory;
        }catch(const std::exception& e){failure=QString::fromUtf8(e.what());}
        QMetaObject::invokeMethod(this,[this,generation,failure,output]{
            if(shuttingDown_)return;
            if(projectionStitchThread_.joinable())projectionStitchThread_.join();projectionStitchBusy_=false;
            if(generation==projectionStitchGeneration_){
                if(!failure.isEmpty())appendLog("Projection preview stitching: "+failure);
                else if(!output.isEmpty())appendLog("Projection overviews saved: "+output);
            }
            startPendingProjectionStitch();
        },Qt::QueuedConnection);
    });
}
void MainWindow::runProjectionPreviewSmoke(){
    if(!qEnvironmentVariableIsSet("CT_UI_SMOKE"))return;
    if(qEnvironmentVariableIsSet("CT_PREVIEW_FLAT_TEST")){
        const auto mode=qEnvironmentVariable("CT_PREVIEW_FLAT_TEST");
        motorConnected_=true;ctRecoveryPending_=false;ctRecoveryConfirmed_=true;ctHardwareStopPending_=false;
        for(const auto& axis:{QString("X0"),QString("X90"),QString("Z"),QString("R"),QString("Y")}){motorAxes_[axis].hasPosition=true;motorAxes_[axis].active=false;motorAxes_[axis].currentValue=0;}
        motorAxes_["Y"].currentValue=100;
        mosaicPreviewX0Start_->setValue(123);mosaicPreviewX90Start_->setValue(456);mosaicPreviewZStart_->setValue(789);
        mosaicPreviewX0Step_->setValue(100);mosaicPreviewX90Step_->setValue(-100);mosaicPreviewZStep_->setValue(-80);
        mosaicPreviewX0Count_->setValue(3);mosaicPreviewX90Count_->setValue(3);mosaicPreviewZCount_->setValue(1);
        mosaicFormalFlatMove_->setValue(mode=="zero"?0:mode=="limits"?150000:-50);
        ctBeginningAngleSpin_->setValue(12.5);cameraRoiWidthSpin_->setValue(256);cameraRoiHeightSpin_->setValue(200);
        cameraRoiXSpin_->setValue(0);cameraRoiYSpin_->setValue(0);mosaicPixelSpin_->setValue(0.65);
        // Deliberately disagree with Phase Pixel: Mosaic must be independent.
        pixelSpin_->setValue(1.3);
        ctSavePathEdit_->setText(QDir(qEnvironmentVariable("CT_UI_SMOKE")).filePath("acquisition"));
        startMosaicAcquisition();
        auto* poll=new QTimer(this);connect(poll,&QTimer::timeout,this,[this,poll,mode]{
            if(mosaicRunning_||projectionStitchBusy_||projectionStitchPending_)return;poll->stop();
            bool ok=false;auto flats=mosaicPreviewRecord_.value("FLATS").toObject();
            if(mode=="zero"||mode=="limits")ok=mosaicPreviewRecord_.isEmpty();
            else if(mode=="dark"||mode=="dark90"){
                const auto error=mosaicPreviewRecord_.value("ERROR").toString();
                ok=!mosaicPreviewRecord_.value("COMPLETED").toBool()&&mosaicPreviewTiles_.size()==(mode=="dark"?0:4)
                    &&error.startsWith(mode=="dark"?"R0":"R90")&&error.contains(QStringLiteral("接近无光"))
                    &&error.contains(QStringLiteral("Y 未自动回位"))&&motorAxes_["Y"].currentValue==50;
                if(mode=="dark90")ok=ok&&displayedProjectionPhase_==0&&!lastRawReconPreviewSlice_.empty();
            }
            else if(mode!="ok"&&mode!="clipped")ok=!mosaicPreviewRecord_.value("COMPLETED").toBool()&&mosaicPreviewTiles_.isEmpty();
            else{
                ok=mosaicPreviewRecord_.value("COMPLETED").toBool()&&mosaicPreviewTiles_.size()==8&&flats.size()==2&&motorAxes_["Y"].currentValue==100;
                ok=ok&&mosaicPreviewRecord_.value("X0_COUNT").toInt()==4&&mosaicPreviewRecord_.value("X90_COUNT").toInt()==4;
                ok=ok&&mosaicPreviewRecord_.value("PIXEL_UM").toDouble()==0.65;
                ok=ok&&mosaicConfigFromUi().pixelUm==0.65&&pixelSpin_->value()==1.3;
                int exposures=0,flatCount=0;
                for(auto v:mosaicPreviewRecord_.value("TEST_TRACE").toArray()){auto t=v.toObject();if(!t.contains("CAPTURE"))continue;
                    const bool flat=t["FLAT"].toBool();ok=ok&&(t["Y"].toDouble()==(flat?50:100));
                    if(flat){ok=ok&&(exposures==0||exposures==5);++flatCount;}++exposures;}
                ok=ok&&exposures==10&&flatCount==2;
                ok=ok&&displayedProjectionPhase_==1&&!lastRawReconPreviewSlice_.empty()
                    &&findChild<QLabel*>("rightImageTitle")->text().contains("X90/Z")
                    &&findChild<QLabel*>("rightImageTitle")->text().endsWith("4/4");
                for(const auto& phase:{QString("R0"),QString("R90")}){auto f=flats.value(phase).toObject();ok=ok&&f["COMPLETED"].toBool()&&f["X0_UM"].toDouble()==123&&f["X90_UM"].toDouble()==456&&f["Z_UM"].toDouble()==789;}
                ok=ok&&motorAxes_["X0"].currentValue==123&&motorAxes_["X90"].currentValue==456&&motorAxes_["Z"].currentValue==789&&motorAxes_["R"].currentValue==12.5;
                for(int phase=0;phase<2;++phase)ok=ok&&projectionMaps_[phase].report.value("FLAT_CORRECTION").toObject().value("APPLIED").toBool()
                    &&projectionMaps_[phase].report.value("PIXEL_UM").toDouble()==0.65;
                const auto outputs=QDir(mosaicRoot_).entryList({"PreviewStitch_*"},QDir::Dirs|QDir::NoDotAndDotDot);
                ok=ok&&outputs.size()==1;
                if(outputs.size()==1){
                    const QDir saved(QDir(mosaicRoot_).filePath(outputs.first()));
                    for(const auto* name:{"R0_overview.tif","R90_overview.tif","preview_stitch.json"})
                        ok=ok&&QFileInfo(saved.filePath(name)).size()>0;
                }
            }
            grab().save(QDir(qEnvironmentVariable("CT_UI_SMOKE")).filePath("flat_acquisition.png"));QCoreApplication::exit(ok?0:22);
        });poll->start(100);QTimer::singleShot(60000,this,[]{QCoreApplication::exit(23);});return;
    }
    if (qEnvironmentVariableIsSet("CT_PREVIEW_RETURN_TEST")) {
        mosaicRoot_ = qEnvironmentVariable("CT_UI_SMOKE");
        mosaicPreviewRecord_ = {{"TYPE","CT_STREAM_MOSAIC_PREVIEW"},{"BEGINNING_ANGLE_DEG",12.5},
            {"X0_START_UM",123.0},{"X90_START_UM",456.0},{"Z_START_UM",789.0},{"RETURN_TO_START","pending"}};
        mosaicPreviewMode_=true;mosaicFormalMode_=false;mosaicRunning_=true;mosaicRestoreLive_=false;
        mosaicPreviewReturnStage_=0;mosaicPreviewPhase_=1;mosaicPreviewZIndex_=mosaicPreviewZCount_->value();
        mosaicPendingAxis_.clear();mosaicPreviewTiles_.clear();++mosaicGeneration_;
        returnMosaicPreviewToStart();
        auto* poll = new QTimer(this);
        connect(poll,&QTimer::timeout,this,[this,poll] {
            if(mosaicRunning_)return;poll->stop();
            bool ok = qEnvironmentVariable("CT_PREVIEW_RETURN_TEST")=="fail"
                ? !mosaicPreviewRecord_.value("COMPLETED").toBool() && mosaicPreviewRecord_.value("RETURN_TO_START").toString()=="failed_or_stopped"
                : mosaicPreviewRecord_.value("COMPLETED").toBool() && motorAxes_["X0"].currentValue==123.
                    && motorAxes_["X90"].currentValue==456. && motorAxes_["Z"].currentValue==789. && motorAxes_["R"].currentValue==12.5;
            QCoreApplication::exit(ok?0:14);
        });poll->start(100);QTimer::singleShot(15000,this,[]{QCoreApplication::exit(15);});return;
    }
    requestProjectionStitch(qEnvironmentVariable("CT_PROJECTION_PREVIEW_TEST"),true);
    auto* poll=new QTimer(this);connect(poll,&QTimer::timeout,this,[this,poll]{if(projectionStitchBusy_||projectionStitchPending_)return;
        poll->stop();bool ok=!projectionMaps_[0].image.empty()&&!projectionMaps_[1].image.empty()
            &&displayedProjectionPhase_==1&&!lastRawReconPreviewSlice_.empty()&&currentReconPreviewWindow_.isValid();
        grab().save(QDir(qEnvironmentVariable("CT_UI_SMOKE")).filePath("projection_maps.png"));
        updatePreviewSlice(cv::Mat(32,32,CV_32F,cv::Scalar(0.2)),true);
        ok=ok&&displayedProjectionPhase_==-1&&findChild<QLabel*>("rightImageTitle")->text()=="CT Reconstruction Slice"
            &&findChild<QLabel*>("rightHistogramTitle")->text()=="Slice Contrast";
        QCoreApplication::exit(ok?0:12);});poll->start(100);
    QTimer::singleShot(120000,this,[]{QCoreApplication::exit(13);});
}
}
