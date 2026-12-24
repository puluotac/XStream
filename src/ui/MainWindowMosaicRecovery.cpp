#include "ui/MainWindow.h"
#include <QComboBox>
#include <QFile>
#include <QTimer>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QProgressDialog>
#include <QPushButton>
#include <QSpinBox>
#include <QTableWidget>
#include <QVBoxLayout>
#include <cmath>

namespace ct
{
void MainWindow::pauseMosaicBetweenTiles()
{
    if (!mosaicRunning_ || ctRunning_ || !mosaicPendingAxis_.isEmpty()) return;
    if (!writeMosaicPreviewManifest(false,"Paused after completed tile.")) return;
    mosaicFormalMode_=false;
    mosaicRunning_=false;
    mosaicPauseRequested_=false;
    ++mosaicGeneration_;
    mosaicExperimentLock_.reset();
    setMosaicLocked(false);
    writeCtRecoveryState("STOPPED","Paused between complete Mosaic tiles.");
    ctSavePathEdit_->setText(mosaicRoot_);
    ctStatusLabel_->setText(QStringLiteral("已暂停，可继续采集"));
    appendLog("Mosaic paused after CT. Completed tile reconstruction and matching continue.");
    startNextQueuedReconstruction();
}

void MainWindow::applyRecoveryControls(const QJsonObject &m)
{
    recovery::verifyPlan(m);
    const auto snapshot=m.value("SNAPSHOT").toObject();
    const auto cam=snapshot.value("CAMERA").toObject();
    const auto real=[](QDoubleSpinBox *s,const QJsonValue &v) {
        s->setValue(v.toDouble());
        if (!v.isDouble() || std::abs(s->value()-v.toDouble())>1.e-6)
            throw std::runtime_error("Saved value exceeds current hardware control range.");
    };
    const auto integer=[](QSpinBox *s,const QJsonValue &v) {
        s->setValue(v.toInt());
        if (v!=s->value()) throw std::runtime_error("Saved integer exceeds current hardware control range.");
    };
    if (cameraLiveRunning_) stopCameraLivePreview(false);
    cameraExposureUnitCombo_->setCurrentText(cam["EXPOSURE_UNIT"].toString());
    if (cameraExposureUnitCombo_->currentText()!=cam["EXPOSURE_UNIT"].toString())
        throw std::runtime_error("Incompatible exposure unit.");
    real(cameraExposureSpin_,cam["EXPOSURE_VALUE"]);
    // A temporary change to an already matching ROI invalidates a live
    // timing measurement, even when the final ROI is identical.
    if (cameraRoiWidthSpin_->value()!=cam["ROI_WIDTH"].toInt()) cameraRoiXSpin_->setValue(0);
    if (cameraRoiHeightSpin_->value()!=cam["ROI_HEIGHT"].toInt()) cameraRoiYSpin_->setValue(0);
    integer(cameraRoiWidthSpin_,cam["ROI_WIDTH"]);
    integer(cameraRoiHeightSpin_,cam["ROI_HEIGHT"]);
    integer(cameraRoiXSpin_,cam["ROI_X"]);
    integer(cameraRoiYSpin_,cam["ROI_Y"]);
    real(ctBeginningAngleSpin_,m["BEGINNING_ANGLE_DEG"]);
    real(mosaicPixelSpin_,m["CONFIG"].toObject()["PIXEL_UM"]);
    real(mosaicPreviewX0Start_,m["X0_START_UM"]);
    real(mosaicPreviewX90Start_,m["X90_START_UM"]);
    real(mosaicPreviewZStart_,m["Z_START_UM"]);
    real(mosaicPreviewX0Step_,m["X0_STEP_UM"]);
    real(mosaicPreviewX90Step_,m["X90_STEP_UM"]);
    real(mosaicPreviewZStep_,m["Z_STEP_UM"]);
    integer(mosaicPreviewX0Count_,m["X0_COUNT"].toInt()-1);
    integer(mosaicPreviewX90Count_,m["X90_COUNT"].toInt()-1);
    integer(mosaicPreviewZCount_,m["Z_COUNT"]);
    integer(mosaicFormalProjectionCount_,m["PROJECTION_COUNT"]);
    integer(ctProjectionNumSpin_,m["PROJECTION_COUNT"]);
    const bool fly=m["SCAN_MODE"]=="FlyScan";
    mosaicFormalScanMode_->setCurrentIndex(fly?1:0);
    real(mosaicFormalFlatMove_,m["FLAT_MOVE_UM"]);
    integer(fly ? mosaicFormalFlyFlatCount_ : mosaicFormalFlatCount_,m["FLAT_COUNT"]);
    if (fly) {
        real(ctFlyAllowedBlurSpin_,snapshot["CT_FLY"].toObject()["ALLOWED_BLUR_PX"]);
        if (!timingCalibrationValid_ || !timingCalibrationMatchesCurrentUi())
            restoreTimingProfileForCurrentUi(true);
    } else integer(mosaicFormalFlatGap_,m["FLAT_GAP"]);
    updateCtFlyDerivedParams();
}

void MainWindow::inspectMosaic(recovery::Check mode)
{
    using recovery::Check;
    if (mosaicChecking_ || mosaicRunning_ || ctRunning_ || mosaicReconBusy_ || mosaicRecoveringJobs_ ||
        shuttingDown_ || timingCalibrationRunning_) {
        appendLog("Finish the current operation before inspecting Mosaic.");
        return;
    }
    const bool compute=mode==Check::Compute;
    QString input=QDir::fromNativeSeparators((compute ? mosaicReconManifestEdit_ : ctSavePathEdit_)->text().trimmed());
    if (!input.isEmpty() && QFileInfo(input).isDir()) {
        QDir directory(input);
        if (directory.dirName().startsWith("Tile_") && !directory.exists("mosaic_manifest.json") &&
            directory.exists("../mosaic_manifest.json")) directory.cdUp();
        input=directory.filePath("mosaic_manifest.json");
    }
    if (QFileInfo(input).fileName()!="mosaic_manifest.json" || !QFileInfo(input).isFile())
        input=QFileDialog::getOpenFileName(this,QStringLiteral("选择实验的 mosaic_manifest.json"),
                                          QFileInfo(input).absolutePath(),"Mosaic (mosaic_manifest.json)");
    if (input.isEmpty()) return;
    if (compute) mosaicReconManifestEdit_->setText(input);
    else if (mode==Check::Acquisition) ctSavePathEdit_->setText(QFileInfo(input).absolutePath());
    if (mosaicCheckThread_.joinable()) mosaicCheckThread_.join();
    mosaicChecking_=true;
    mosaicCheckCancel_=false;
    auto *progress=new QProgressDialog(QStringLiteral("正在检查实验…"),QStringLiteral("取消"),0,0,this);
    progress->setWindowTitle(mode==Check::AuditBeam ? QStringLiteral("逐帧复查掉光") : QStringLiteral("检查断点"));
    progress->setWindowModality(Qt::WindowModal);
    progress->setMinimumDuration(0);
    progress->setAutoClose(false);
    connect(progress,&QProgressDialog::canceled,this,[this]{mosaicCheckCancel_=true;});
    progress->show();
    // Check tens of thousands of TIFF headers off the GUI thread. All UI
    // and motion decisions are deferred until the user sees the result.
    mosaicCheckThread_=std::thread([this,input,mode,progress] {
        auto result=std::make_shared<recovery::Inspection>();
        QString error;
        try {
            *result=recovery::inspect(input,mode,mosaicCheckCancel_,[this,progress](const QString &line) {
                QMetaObject::invokeMethod(this,[progress,line]{progress->setLabelText(line);},Qt::QueuedConnection);
            });
        } catch (const std::exception &e) { error=QString::fromUtf8(e.what()); }
        QMetaObject::invokeMethod(this,[this,result,error,progress,mode] {
            mosaicChecking_=false;
            progress->hide();
            progress->deleteLater();
            if (shuttingDown_ || mosaicCheckCancel_) return;
            try {
                if (!error.isEmpty()) throw std::runtime_error(error.toStdString());
                handleInspection(*result,mode);
            } catch (const std::exception &e) {
                const auto message="Mosaic recovery: "+QString::fromUtf8(e.what());
                appendLog(message);
                mosaicReconStatus_->setText(message);
                if (!mosaicRunning_ && !mosaicRecoveringJobs_) mosaicExperimentLock_.reset();
                QMessageBox::warning(this,QStringLiteral("无法继续"),message);
            }
        },Qt::QueuedConnection);
    });
}

void MainWindow::handleInspection(const recovery::Inspection &plan,recovery::Check mode)
{
    const bool audit=mode==recovery::Check::AuditBeam,acquire=mode==recovery::Check::Acquisition;
    QDialog dialog(this);
    dialog.resize(1040,540);
    dialog.setWindowTitle(audit ? QStringLiteral("历史投影复查 · 只读") :
                          acquire ? QStringLiteral("检查并续采 / 指定整套补拍") : QStringLiteral("继续重建与拼接"));
    auto *layout=new QVBoxLayout(&dialog);
    auto summary=QString("%1\n%2").arg(QDir::toNativeSeparators(plan.root),
        audit ? QStringLiteral("通过检查 %1 / %2 套").arg(plan.good).arg(plan.tiles.size()) : plan.description());
    if (acquire) {
        const auto &m=plan.manifest;
        const auto camera=m["SNAPSHOT"].toObject()["CAMERA"].toObject();
        summary+=QStringLiteral("\n%1  ·  %2 × %3  ·  %4 %5  ·  每套 %6 张  ·  起始角 %7°  ·  Y 样品位置 %8 μm")
                     .arg(m["SCAN_MODE"].toString()).arg(m["IMAGE_WIDTH"].toInt()).arg(m["IMAGE_HEIGHT"].toInt())
                     .arg(camera["EXPOSURE_VALUE"].toDouble()).arg(camera["EXPOSURE_UNIT"].toString())
                     .arg(m["PROJECTION_COUNT"].toInt()).arg(m["BEGINNING_ANGLE_DEG"].toDouble())
                     .arg(m["SAMPLE_Y_UM"].toDouble());
        summary+=QStringLiteral("\n异常和未拍的套将整套重拍。可额外勾选已完成的套。原始数据保留。"
                                "\n请确认光束稳定、样品未移动、物镜及坐标原点未变，Y 回样品位置及其余轴运动路径安全。");
        const auto &y=motorAxes_["Y"];
        const double delta=y.currentValue-m["SAMPLE_Y_UM"].toDouble();
        if (y.hasPosition && std::abs(delta)>7.5 && std::abs(delta-m["FLAT_MOVE_UM"].toDouble())>7.5)
            summary+=QStringLiteral("\n注意，当前 Y = %1 μm，偏离原样品位置和平场位置，请核对后再继续。").arg(y.currentValue);
    }
    if (!audit && !acquire) {
        summary+=plan.good==plan.tiles.size() ?
            QStringLiteral("\n按原参数补齐缺失重建，随后继续配准和拼接。旧的中断结果将保留。") :
            QStringLiteral("\n本次仅重建已通过检查的套。仍须补拍，暂不融合。");
        const int radius=qRound(mosaicReconRadius_->value());
        const QDir output(recovery::outputFolder(plan.root,radius));
        summary+=QStringLiteral("\n拼接 R = %1 px，当前结果目录 %2。").arg(radius).arg(output.dirName());
        if (output.exists("reconstruction.json")) {
            QJsonObject prior;
            try { prior=recovery::readJson(output.filePath("reconstruction.json")); }
            catch (const std::exception &) {
                summary+=QStringLiteral("现有记录无法读取，请检查目录。");
            }
            if (prior["TYPE"]=="CT_STREAM_MOSAIC_RECON") {
                summary+=QStringLiteral("上次记录 %1 / %2 层，续做时逐层核对。")
                    .arg(prior["WRITTEN_SLICES"].toInt()).arg(prior["SLICES"].toInt());
            }
        } else {
            const auto dirs=QDir(plan.root).entryList({"MosaicRecon_R*"},QDir::Dirs,QDir::Time);
            if (!dirs.isEmpty()) summary+=QStringLiteral("如需继续 %1，请先检查右侧 R。").arg(dirs.first());
        }
    }
    auto *label=new QLabel(summary,&dialog);
    label->setWordWrap(true);
    label->setTextFormat(Qt::PlainText);
    layout->addWidget(label);
    auto *table=new QTableWidget(int(plan.tiles.size()),6,&dialog);
    table->setHorizontalHeaderLabels({QStringLiteral("采集顺序"),"Tile","X0/X90/Z","R",
                                      QStringLiteral("采集与光强"),QStringLiteral("重建")});
    table->setEditTriggers(QAbstractItemView::NoEditTriggers);
    table->verticalHeader()->hide();
    table->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    table->horizontalHeader()->setSectionResizeMode(4,QHeaderView::Stretch);
    table->setColumnHidden(5,audit);
    table->setSelectionBehavior(QAbstractItemView::SelectRows);
    table->setWordWrap(true);
    layout->addWidget(table);
    int firstProblem=-1;
    for (const auto &t:plan.tiles) {
        auto put=[&](int column,const QString &text) {
            auto *item=new QTableWidgetItem(text);
            item->setToolTip(text);
            table->setItem(t.ordinal,column,item);
            return item;
        };
        put(0,QString::number(t.ordinal+1));
        auto *choice=put(1,t.name().isEmpty() ? recovery::tileName(t.cell.number) : t.name());
        if (acquire) {
            choice->setCheckState(t.acquired ? Qt::Unchecked : Qt::Checked);
            if (!t.acquired) choice->setFlags(choice->flags() & ~Qt::ItemIsUserCheckable);
        }
        put(2,QString("%1 / %2 / %3").arg(t.cell.ix+1).arg(t.cell.iy+1).arg(t.cell.iz+1));
        put(3,t.reverse() ? QStringLiteral("反向") : QStringLiteral("正向"));
        QString quality=t.acquired ? QStringLiteral("通过") : t.scanError;
        if (quality=="Not acquired") quality=QStringLiteral("未采集");
        if (quality=="Scheduled for retake") quality=QStringLiteral("已指定整套补拍");
        const auto status=t.quality.value("STATUS").toString();
        const auto ranges=t.quality.value("RANGES").toArray();
        if ((status=="PROBABLE_LOSS" || status=="REVIEW") && !ranges.isEmpty()) {
            quality=status=="PROBABLE_LOSS" ? QStringLiteral("高度疑似掉光") : QStringLiteral("疑似亮度突降");
            const auto first=t.quality.contains("LOSS_START") ? t.quality["LOSS_START"].toObject() :
                ranges.first().toObject()["FIRST"].toObject();
            quality+=QStringLiteral("，共 %1 帧异常").arg(t.quality.value("SUSPECT_COUNT").toInt());
            if (first.contains("ANGLE_DEG")) quality+=QStringLiteral("，%1 %2°")
                .arg(status=="PROBABLE_LOSS" ? QStringLiteral("连续异常始于") : QStringLiteral("首次"))
                .arg(first["ANGLE_DEG"].toDouble(),0,'f',4);
        }
        QString detail;
        for (auto v:ranges) {
            const auto o=v.toObject();
            const auto first=o["FIRST"].toObject()["FILE"].toString(),last=o["LAST"].toObject()["FILE"].toString();
            detail+="\n"+first+(first==last ? "" : " – "+last);
        }
        if (ranges.size()>3) quality+=QStringLiteral("，%1 段，悬停查看文件名").arg(ranges.size());
        else quality+=detail;
        auto *state=put(4,quality);
        if (!t.acquired) state->setToolTip(t.scanError+detail);
        if (!t.acquired) {
            state->setForeground(QColor("#c32819"));
            if (firstProblem<0) firstProblem=t.ordinal;
            appendLog(QString("Mosaic %1: %2").arg(choice->text(),quality));
        }
        auto *recon=put(5,t.reconstructed ? QStringLiteral("完成") : t.acquired ? QStringLiteral("待重建") : "—");
        recon->setToolTip(t.reconError);
    }
    table->horizontalHeader()->setMinimumSectionSize(54);
    table->setMinimumHeight(200);
    table->verticalHeader()->setMinimumSectionSize(27);
    table->verticalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    if (firstProblem>=0) table->scrollToItem(table->item(firstProblem,1));
    auto *buttons=new QDialogButtonBox(QDialogButtonBox::Cancel,&dialog);
    buttons->button(QDialogButtonBox::Cancel)->setText(audit ? QStringLiteral("关闭") : QStringLiteral("取消"));
    if (!audit) {
        auto *ok=buttons->addButton(acquire ? QStringLiteral("确认并开始整套续采") : QStringLiteral("继续计算"),
                                    QDialogButtonBox::AcceptRole);
        ok->setAutoDefault(false);
        buttons->button(QDialogButtonBox::Cancel)->setDefault(true);
    }
    connect(buttons,&QDialogButtonBox::accepted,&dialog,&QDialog::accept);
    connect(buttons,&QDialogButtonBox::rejected,&dialog,&QDialog::reject);
    layout->addWidget(buttons);
    if (qEnvironmentVariableIsSet("CT_UI_SMOKE") && qEnvironmentVariableIsSet("CT_MOSAIC_RECOVERY_TEST") &&
        mode==recovery::Check::Compute && (plan.manifest["SOFTWARE_VERSION"]=="test" ||
        (qEnvironmentVariableIsSet("CT_MOSAIC_REPLAY_FIXTURE") && plan.manifest["TEST_ENQUEUED_COUNT"]==4 &&
         QDir(plan.root)==QDir(QDir(qEnvironmentVariable("CT_UI_SMOKE")).filePath("synthetic-acquisition"))))) {
        QTimer::singleShot(50,&dialog,[&dialog] {
            dialog.grab().save(QDir(qEnvironmentVariable("CT_UI_SMOKE")).filePath("recovery_check.png"));
            dialog.accept();
        });
    }
    if (acquire && qEnvironmentVariableIsSet("CT_UI_SMOKE") &&
        qEnvironmentVariableIsSet("CT_MOSAIC_ACQUISITION_TEST") && plan.manifest.contains("TEST_ENQUEUED_COUNT") &&
        QDir(plan.root)==QDir(QDir(qEnvironmentVariable("CT_UI_SMOKE")).filePath("synthetic-acquisition"))) {
        const auto stage=qEnvironmentVariable("CT_MOSAIC_TEST_RECOVER");
        QTimer::singleShot(30,&dialog,[&dialog,table,stage,buttons] {
            if (stage=="repair") table->item(1,1)->setCheckState(Qt::Checked);
            if (stage=="camera") table->item(3,1)->setCheckState(Qt::Checked);
            dialog.grab().save(QDir(qEnvironmentVariable("CT_UI_SMOKE")).filePath(stage+"_check.png"));
            buttons->button(QDialogButtonBox::Cancel)->clearFocus();
            for (auto *button:buttons->buttons())
                if (buttons->buttonRole(button)==QDialogButtonBox::AcceptRole) button->click();
        });
    }
    if (dialog.exec()!=QDialog::Accepted || audit || shuttingDown_) return;

    if (acquire) {
        QSet<int> selected;
        for (const auto &t:plan.tiles)
            if (t.acquired && table->item(t.ordinal,1)->checkState()==Qt::Checked) selected.insert(t.cell.number);
        if (selected.isEmpty() && plan.good==plan.tiles.size()) {
            appendLog("All Mosaic tiles are complete. No motion requested.");
            return;
        }
        beginFormal(&plan,selected);
        return;
    }
    if (!plan.good) throw std::runtime_error("No complete CT available. Resume acquisition first.");
    if (!plan.canMove && plan.done<plan.good)
        throw std::runtime_error("Legacy tiles have no frozen FBP snapshot. Reconstruct missing tiles manually.");
    auto lock=std::make_unique<QLockFile>(QDir(plan.root).filePath(".mosaic-session.lock"));
    lock->setStaleLockTime(0);
    if (!lock->tryLock(0)) throw std::runtime_error("Mosaic experiment is busy or read-only.");
    if (plan.canMove) {
        const auto resolved=plan.good==plan.tiles.size() ? recovery::reconcile(plan) : plan.manifest;
        recovery::commitReconciled(plan,resolved);
    }
    mosaicExperimentLock_=std::move(lock);
    resumeMosaicJobs(plan,{},true);
}

void MainWindow::resumeMosaicJobs(const recovery::Inspection &plan,const QSet<int> &exclude,bool fuse)
{
    const QString manifest=QDir(plan.root).filePath("mosaic_manifest.json");
    QStringList additions;
    for (const auto &t:plan.tiles) {
        if (!t.acquired || t.reconstructed || exclude.contains(t.cell.number)) continue;
        const QString path=QDir(plan.root).filePath(t.name()+"/Recon/reconstruction.json");
        const auto same=[&](const QString &job) {return !job.isEmpty() && QFileInfo(job)==QFileInfo(path);};
        if (same(activeQueueJobPath_) || std::any_of(reconQueuePaths_.cbegin(),reconQueuePaths_.cend(),same)) continue;
        // A running job may finish while the operator reviews the checklist.
        if (QFileInfo::exists(path)) {
            const auto job=recovery::readJson(path);
            if (job["STATUS"]=="done" && t.reconError.startsWith("Recon ")) {
                appendLog("Mosaic: job finished during inspection. Keeping "+path);
                continue;
            }
        }
        const auto created=recovery::queueMissing(plan,t,QStringLiteral(CT_STREAM_VERSION));
        if (!created.isEmpty()) additions.append(created);
    }
    // Publish the in-memory batch together. If a folder was unavailable,
    // the queued records can be reopened on the next inspection.
    reconQueuePaths_.append(additions);
    const int queued=int(additions.size());
    appendLog(QString("Mosaic %1. Queued %2 missing tile(s).").arg(plan.description()).arg(queued));
    if (fuse) {
        mosaicRecoveringJobs_=true;
        mosaicRecoveryQueueRoot_=plan.root;
        mosaicAutoFusionManifest_=plan.good==plan.tiles.size() ? manifest : QString();
        mosaicNewFusion_=queued>0;
        mosaicReconResumeButton_->setEnabled(false);
        mosaicReconStartButton_->setEnabled(false);
        mosaicReconManifestEdit_->parentWidget()->setEnabled(false);
        mosaicReconRadius_->setEnabled(false);
        mosaicReconStopButton_->setEnabled(true);
        mosaicReconStatus_->setText(QStringLiteral("继续重建 %1 套。%2").arg(queued).arg(plan.description()));
    }
    refreshReconQueue();
    startNextQueuedReconstruction();
}

bool MainWindow::recoveringMosaicJob(const QString &path) const
{
    if (!mosaicRecoveringJobs_ || path.isEmpty() || mosaicRecoveryQueueRoot_.isEmpty()) return false;
    auto dir=QFileInfo(path).dir();
    return dir.dirName()=="Recon" && dir.cdUp() && dir.dirName().startsWith("Tile_") &&
           dir.cdUp() && dir==QDir(mosaicRecoveryQueueRoot_);
}

void MainWindow::finishRecoveryQueue()
{
    const auto manifest=mosaicAutoFusionManifest_;
    mosaicRecoveringJobs_=false;
    mosaicAutoFusionManifest_.clear();
    mosaicRecoveryQueueRoot_.clear();
    mosaicReconStartButton_->setEnabled(true);
    mosaicReconResumeButton_->setEnabled(true);
    mosaicReconManifestEdit_->parentWidget()->setEnabled(true);
    mosaicReconRadius_->setEnabled(true);
    mosaicReconStopButton_->setEnabled(false);
    if (manifest.isEmpty() || shuttingDown_) {
        mosaicExperimentLock_.reset();
        mosaicReconStatus_->setText(QStringLiteral("队列已结束。仍有待补拍、已取消或失败的套，请检查后再继续。"));
        return;
    }
    mosaicReconManifestEdit_->setText(manifest);
    launchMosaicFusion(true,mosaicNewFusion_);
    if (!mosaicReconBusy_) mosaicExperimentLock_.reset();
}
} // namespace ct
