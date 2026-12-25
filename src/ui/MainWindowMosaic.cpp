#include "core/io/ImageFileIo.h"
#include "ui/MainWindow.h"
#include <QCheckBox>
#include <QComboBox>
#include <QCoreApplication>
#include <QCryptographicHash>
#include <QDateTime>
#include <QUuid>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QJsonArray>
#include <QJsonDocument>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QSaveFile>
#include <QScrollArea>
#include <QSpinBox>
#include <QStorageInfo>
#include <QTabWidget>
#include <QTimer>
#include <QDialog>
#include <QDialogButtonBox>
#include <QTableWidget>
#include <QHeaderView>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace ct
{
namespace
{
int mosaicPositionCount(int moveCount)
{
    return std::max(1, moveCount + 1);
}

QString mosaicAcquisitionDirectory(const QString& input)
{
    const QString trimmed = input.trimmed();
    if (trimmed.isEmpty())
        throw std::runtime_error("Save Path is empty.");
    const QString path = QDir::cleanPath(QDir::fromNativeSeparators(trimmed));
    const QFileInfo info(path);
    if (info.exists() && !info.isDir())
        throw std::runtime_error(QString("Save Path is not a directory: %1").arg(path).toStdString());
    if (info.isDir() && !QDir(path).entryList(
            QDir::AllEntries | QDir::NoDotAndDotDot | QDir::Hidden | QDir::System).isEmpty())
        throw std::runtime_error(QString("Save Path contains existing data; choose an empty or new directory: %1")
                                     .arg(path).toStdString());
    return path;
}

PvcamExposureUnit mosaicExposureUnitFromText(const QString& text)
{
    if (text.compare(QStringLiteral("us"), Qt::CaseInsensitive) == 0)
        return PvcamExposureUnit::Microseconds;
    if (text.compare(QStringLiteral("s"), Qt::CaseInsensitive) == 0)
        return PvcamExposureUnit::Seconds;
    return PvcamExposureUnit::Milliseconds;
}

bool atomicJson(const QString &path, const QJsonObject &o)
{
    QSaveFile f(path);
    if (!f.open(QIODevice::WriteOnly))
        return false;
    auto b = QJsonDocument(o).toJson();
    return f.write(b) == b.size() && f.commit();
}
} // namespace
QWidget *MainWindow::createMosaicPage()
{
    auto *page = new QWidget(ctModeTabs_);
    auto *form = new QFormLayout(page);
    form->setRowWrapPolicy(QFormLayout::WrapLongRows);
    form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    auto real = [&](double low, double high, int decimals, double value) {
        auto *s = new QDoubleSpinBox(page);
        s->setRange(low, high); s->setDecimals(decimals); s->setValue(value);
        s->setButtonSymbols(QAbstractSpinBox::NoButtons);
        connect(s, qOverload<double>(&QDoubleSpinBox::valueChanged), this, [this]() { updateMosaicPlan(); });
        return s;
    };
    auto integer = [&](int low, int high, int value) {
        auto *s = new QSpinBox(page);
        s->setRange(low, high); s->setValue(value); s->setButtonSymbols(QAbstractSpinBox::NoButtons);
        connect(s, qOverload<int>(&QSpinBox::valueChanged), this, [this]() { updateMosaicPlan(); });
        return s;
    };
    form->addRow(new QLabel("Mosaic pre-acquisition: 0° X0/Z and 90° X90/Z projection maps", page));
    mosaicPixelSpin_ = real(0.000001, 10000, 6, 0.65);
    mosaicPixelSpin_->setObjectName("mosaicPixelSizeUm");
    mosaicPixelSpin_->setToolTip(QStringLiteral("样品平面有效像素尺寸，供 Mosaic 预览、正式采集和重建使用。"));
    form->addRow(QStringLiteral("像素尺寸（μm/像素）"), mosaicPixelSpin_);
    form->addRow(new QLabel("One projection per position. Z uses the same origin, step and count in both phases. Signed steps define direction; odd Z rows run in reverse order.", page));
    mosaicPreviewX0Start_ = real(-100000, 100000, 3, 0); mosaicPreviewX0Step_ = real(-100000, 100000, 3, 1000); mosaicPreviewX0Count_ = integer(0, 1000, 0);
    mosaicPreviewX90Start_ = real(-100000, 100000, 3, 0); mosaicPreviewX90Step_ = real(-100000, 100000, 3, 1000); mosaicPreviewX90Count_ = integer(0, 1000, 0);
    mosaicPreviewZStart_ = real(-100000, 100000, 3, 0); mosaicPreviewZStep_ = real(-100000, 100000, 3, 1000); mosaicPreviewZCount_ = integer(1, 1000, 1);
    form->addRow(new QLabel("At R=0° (X0/Z map)", page));
    form->addRow("X0 start (um)", mosaicPreviewX0Start_); form->addRow("X0 step (um, signed)", mosaicPreviewX0Step_); form->addRow("X0 moves from start", mosaicPreviewX0Count_);
    form->addRow(new QLabel("At R=90° (X90/Z map)", page));
    form->addRow("X90 start (um)", mosaicPreviewX90Start_); form->addRow("X90 step (um, signed)", mosaicPreviewX90Step_); form->addRow("X90 moves from start", mosaicPreviewX90Count_);
    form->addRow(new QLabel("Shared height rows", page));
    form->addRow("Z start (um)", mosaicPreviewZStart_); form->addRow("Z step (um, signed)", mosaicPreviewZStep_); form->addRow("Z positions", mosaicPreviewZCount_);
    mosaicPreviewPlanLabel_ = new QLabel(page);
    mosaicPreviewPlanLabel_->setObjectName("mosaicCoveragePlan");
    mosaicPreviewPlanLabel_->setWordWrap(true);
    form->addRow(mosaicPreviewPlanLabel_);
    for (auto *spin : {cameraRoiWidthSpin_,cameraRoiHeightSpin_})
        connect(spin,qOverload<int>(&QSpinBox::valueChanged),this,[this] { updateMosaicPlan(); });
    mosaicPreviewStartButton_ = new QPushButton("Start projection coverage preview", page);
    connect(mosaicPreviewStartButton_, &QPushButton::clicked, this, &MainWindow::startMosaicAcquisition); form->addRow(mosaicPreviewStartButton_);
    mosaicFormalStartButton_ = new QPushButton("Start formal Mosaic CT (X90 × X0 × Z)", page);
    connect(mosaicFormalStartButton_, &QPushButton::clicked, this, &MainWindow::startMosaicFormalAcquisition); form->addRow(mosaicFormalStartButton_);
    mosaicResumeButton_=new QPushButton(QStringLiteral("检查并续采 / 指定整套补拍"),page);
    mosaicAuditButton_=new QPushButton(QStringLiteral("复查历史投影掉光（只读）"),page);
    form->addRow(mosaicResumeButton_);
    form->addRow(mosaicAuditButton_);
    connect(mosaicResumeButton_,&QPushButton::clicked,this,[this]{inspectMosaic(recovery::Check::Acquisition);});
    connect(mosaicAuditButton_,&QPushButton::clicked,this,[this]{inspectMosaic(recovery::Check::AuditBeam);});
    mosaicFormalProjectionCount_ = integer(1, 20000, 1080);
    form->addRow("Formal CT projections", mosaicFormalProjectionCount_);
    mosaicFormalScanMode_ = new QComboBox(page);
    mosaicFormalScanMode_->setObjectName("mosaicFormalScanMode");
    mosaicFormalScanMode_->addItems({"Step CT", "Fly CT"});
    form->addRow("Formal scan mode", mosaicFormalScanMode_);
    mosaicFormalFlatMove_ = real(-150000, 150000, 3, 10000);
    mosaicFormalFlatCount_ = integer(0, 10000, 10);
    mosaicFormalFlatGap_ = integer(0, 20000, 0);
    mosaicFormalFlyFlatCount_ = integer(0, 10000, 10);
    mosaicFormalFlatGap_->setObjectName("mosaicStepFlatGap");
    mosaicFormalFlatCount_->setObjectName("mosaicStepFlatCount");
    mosaicFormalFlyFlatCount_->setObjectName("mosaicFlyFlatCount");
    mosaicFormalFlatGap_->setToolTip("Start/end flats are always taken when enabled. 0 disables intermediate flats.");
    mosaicFormalFlyFlatCount_->setToolTip("Number of flats at EACH end of every tile; 0 disables flats.");
    form->addRow("Shared Y flat move (um)", mosaicFormalFlatMove_);
    form->addRow("Step: flats every N projections", mosaicFormalFlatGap_);
    form->addRow("Step: flats per group", mosaicFormalFlatCount_);
    form->addRow("Fly: flats at each end", mosaicFormalFlyFlatCount_);
    auto updateMode = [this, form]() {
        const bool fly = mosaicFormalScanMode_->currentIndex() == 1;
        form->setRowVisible(mosaicFormalFlatGap_, !fly);
        form->setRowVisible(mosaicFormalFlatCount_, !fly);
        form->setRowVisible(mosaicFormalFlyFlatCount_, fly);
    };
    connect(mosaicFormalScanMode_, qOverload<int>(&QComboBox::currentIndexChanged), this, updateMode);
    updateMode();
    auto *preview = new QPushButton("Preview planned positions (no motion)", page); connect(preview, &QPushButton::clicked, this, &MainWindow::previewMosaicPlan); form->addRow(preview);
    auto *note = new QLabel("Coverage preview takes one flat at each direction start using Shared Y flat move, then one projection per position. Formal CT reconstructs verified tiles sequentially while acquiring subsequent tiles. Fly uses the current Timing calibration and Fly allowed-blur setting.", page); note->setWordWrap(true); form->addRow(note);
    for (auto* label : page->findChildren<QLabel*>()) label->setWordWrap(true);
    auto *scroll = new QScrollArea(ctModeTabs_); scroll->setObjectName("mosaicPage"); scroll->setWidgetResizable(true); scroll->setFrameShape(QFrame::NoFrame); scroll->setWidget(page); scroll->setMinimumHeight(200); scroll->setMaximumHeight(500);
    updateMosaicPlan(); return scroll;
}void MainWindow::previewMosaicPlan()
{
    QDialog dialog(this); dialog.setWindowTitle("Mosaic preview positions (no motion)");
    auto *layout = new QVBoxLayout(&dialog);
    auto *note = new QLabel("Targets are absolute positions entered in the preview page. Signed steps control direction; Z rows are shared and serpentine.", &dialog); note->setWordWrap(true); layout->addWidget(note);
    const int nx0 = mosaicPositionCount(mosaicPreviewX0Count_->value()), nx90 = mosaicPositionCount(mosaicPreviewX90Count_->value()), nz = mosaicPreviewZCount_->value();
    auto *table = new QTableWidget(nx0 * nz + nx90 * nz, 7, &dialog);
    table->setHorizontalHeaderLabels({"Index", "Phase", "X index", "Z index", "R deg", "Transverse um", "Z um"}); table->setEditTriggers(QAbstractItemView::NoEditTriggers);
    int row = 0;
    for (int phase = 0; phase < 2; ++phase) {
        const int nx = phase == 0 ? nx0 : nx90; const double start = phase == 0 ? mosaicPreviewX0Start_->value() : mosaicPreviewX90Start_->value(); const double step = phase == 0 ? mosaicPreviewX0Step_->value() : mosaicPreviewX90Step_->value();
        for (int iz = 0; iz < nz; ++iz) for (int seq = 0; seq < nx; ++seq) {
            const int ix = (iz & 1) ? nx - 1 - seq : seq;
            table->setItem(row,0,new QTableWidgetItem(QString::number(row+1))); table->setItem(row,1,new QTableWidgetItem(phase == 0 ? "R0/X0" : "R90/X90")); table->setItem(row,2,new QTableWidgetItem(QString::number(ix+1))); table->setItem(row,3,new QTableWidgetItem(QString::number(iz+1))); table->setItem(row,4,new QTableWidgetItem(QString::number(ctBeginningAngleSpin_->value() + (phase ? 90. : 0.), 'f', 4))); table->setItem(row,5,new QTableWidgetItem(QString::number(start + ix * step, 'f', 3))); table->setItem(row,6,new QTableWidgetItem(QString::number(mosaicPreviewZStart_->value() + iz * mosaicPreviewZStep_->value(), 'f', 3))); ++row;
        }
    }
    table->resizeColumnsToContents(); layout->addWidget(table); auto *buttons = new QDialogButtonBox(QDialogButtonBox::Close, &dialog); connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject); layout->addWidget(buttons); dialog.resize(850,500); dialog.exec();
}
MosaicConfig MainWindow::mosaicConfigFromUi() const
{
    MosaicConfig c;
    if (!mosaicPreviewX0Start_) return c;
    c.pixelUm = mosaicPixelSpin_->value();
    if (mosaicReconRadius_) c.reconstructionRadiusPx=mosaicReconRadius_->value();
    c.flatMoveUm = mosaicFormalFlatMove_->value();
    c.flatCount = mosaicFormalFlatCount_->value();
    c.previewX0StartUm = mosaicPreviewX0Start_->value(); c.previewX0StepUm = mosaicPreviewX0Step_->value(); c.previewX0Count = mosaicPositionCount(mosaicPreviewX0Count_->value()); c.previewX90StartUm = mosaicPreviewX90Start_->value(); c.previewX90StepUm = mosaicPreviewX90Step_->value(); c.previewX90Count = mosaicPositionCount(mosaicPreviewX90Count_->value()); c.previewZStartUm = mosaicPreviewZStart_->value(); c.previewZStepUm = mosaicPreviewZStep_->value(); c.previewZCount = mosaicPreviewZCount_->value(); return c;
}
void MainWindow::applyMosaicConfig(const MosaicConfig &c)
{
    if (mosaicReconRadius_ && c.reconstructionRadiusPx>0)
        mosaicReconRadius_->setValue(c.reconstructionRadiusPx);
    mosaicPixelSpin_->setValue(c.pixelUm);
    mosaicFormalFlatMove_->setValue(c.flatMoveUm);
    mosaicFormalFlatCount_->setValue(c.flatCount);
    if (!mosaicPreviewX0Start_) return;
    mosaicPreviewX0Start_->setValue(c.previewX0StartUm); mosaicPreviewX0Step_->setValue(c.previewX0StepUm); mosaicPreviewX0Count_->setValue(std::max(0,c.previewX0Count-1)); mosaicPreviewX90Start_->setValue(c.previewX90StartUm); mosaicPreviewX90Step_->setValue(c.previewX90StepUm); mosaicPreviewX90Count_->setValue(std::max(0,c.previewX90Count-1)); mosaicPreviewZStart_->setValue(c.previewZStartUm); mosaicPreviewZStep_->setValue(c.previewZStepUm); mosaicPreviewZCount_->setValue(c.previewZCount); updateMosaicPlan();
}
void MainWindow::updateMosaicPlan()
{
    if (!mosaicPreviewPlanLabel_) return;
    const int n0 = mosaicPositionCount(mosaicPreviewX0Count_->value()) * mosaicPreviewZCount_->value(), n90 = mosaicPositionCount(mosaicPreviewX90Count_->value()) * mosaicPreviewZCount_->value();
    const auto c=mosaicConfigFromUi();
    const int height=cameraRoiHeightSpin_->value();
    const auto plan=mosaicCoveragePlan(c,cameraRoiWidthSpin_->value(),height);
    QStringList lines;
    lines << QStringLiteral("预览 %1 + %2 张，另拍 2 张平场。正式采集 %3 套 CT。")
        .arg(n0).arg(n90).arg(qint64(c.previewX0Count)*c.previewX90Count*c.previewZCount);
    if (plan.hasXY) {
        const double requested=mosaicReconRadius_ ? mosaicReconRadius_->value() : 1600.;
        const double used=std::min(requested,plan.maximumRadius);
        const double margin=used-plan.radiusThreshold;
        if (plan.maximumRadius<=plan.radiusThreshold)
            lines << QStringLiteral("横向覆盖不足，请缩小步距。需要 R > %1 px，最大 %2 px。")
                .arg(plan.radiusThreshold,0,'f',2).arg(plan.maximumRadius,0,'f',1);
        else
            lines << QStringLiteral("理想网格建议 R ≥ %1 px，当前半径余量 %2 px。%3")
                .arg(std::floor(plan.radiusThreshold)+1,0,'f',0).arg(margin,0,'f',1)
                .arg(margin<=0 ? QStringLiteral("有缺口风险。") :
                     margin<plan.maximumRadius*.02 ? QStringLiteral("余量较小。") : QString());
    }
    if (plan.hasZ) {
        if (plan.zOverlap <= 0)
            lines << QStringLiteral("Z 没有重叠，请缩小步距。");
        else
            lines << QStringLiteral("Z 重叠 %1 层（%2%）。%3")
                .arg(plan.zOverlap, 0, 'f', 1).arg(100. * plan.zOverlap / height, 0, 'f', 1)
                .arg(plan.zOverlap < 16 ? QStringLiteral("可用于配准的层数较少。") : QString());
    }
    if (plan.repeatedPosition) lines << QStringLiteral("步距为零，同一位置会重复采集。");
    mosaicPreviewPlanLabel_->setText(lines.join('\n'));
}

void MainWindow::setMosaicLocked(bool locked)
{
    mosaicPauseButton_->setVisible(mosaicFormalMode_ && mosaicRunning_);
    for (auto *w : {static_cast<QWidget *>(ctModeTabs_), static_cast<QWidget *>(ctSavePathEdit_),
                    static_cast<QWidget *>(ctProjectionNumSpin_), static_cast<QWidget *>(ctBeginningAngleSpin_),
                    static_cast<QWidget *>(cameraExposureSpin_), static_cast<QWidget *>(cameraExposureUnitCombo_),
                    static_cast<QWidget *>(cameraRoiWidthSpin_), static_cast<QWidget *>(cameraRoiHeightSpin_),
                    static_cast<QWidget *>(cameraApplyRoiButton_), static_cast<QWidget *>(cameraResetRoiButton_),
                    static_cast<QWidget *>(cameraRoiXSpin_), static_cast<QWidget *>(cameraRoiYSpin_)})
        w->setEnabled(!locked);
    ctStartButton_->setEnabled(!locked && !ctHardwareStopPending_ && !ctRecoveryPending_);
    ctStopButton_->setEnabled(locked && (mosaicRunning_ || ctRunning_));
    cameraSnapButton_->setEnabled(!locked);
    cameraLiveButton_->setEnabled(!locked);
    updateMotorUiEnabled();
}
void MainWindow::startMosaicAcquisition()
{
    if (gratingActive_) return;
    if (mosaicRunning_ || ctRunning_ || timingCalibrationRunning_ || controller_.isBusy())
    { appendLog("Finish active acquisition/reconstruction jobs before starting Mosaic preview."); return; }
    try
    {
        if (!qEnvironmentVariableIsSet("CT_UI_SMOKE") && !motorArmed_)
            throw std::runtime_error("S7 is read only. Verify the stage before enabling motion.");
        if (!motorConnected_ || !cameraWorker_ || ctHardwareStopPending_ || (ctRecoveryPending_ && !ctRecoveryConfirmed_))
            throw std::runtime_error("Hardware is not ready or recovery is pending.");
        const QString root = mosaicAcquisitionDirectory(ctSavePathEdit_->text());
        const QStringList axes{"R", "X0", "X90", "Z", "Y"};
        for (const QString& name : axes)
            if (!motorAxes_.contains(name) || !motorAxes_[name].hasPosition || motorAxes_[name].active)
                throw std::runtime_error("R/X0/X90/Z/Y positions must be known and idle.");
        const int nx0=mosaicPositionCount(mosaicPreviewX0Count_->value());
        const int nx90=mosaicPositionCount(mosaicPreviewX90Count_->value());
        const int total = nx0 * mosaicPreviewZCount_->value() + nx90 * mosaicPreviewZCount_->value();
        if (total <= 0 || total > 10000) throw std::runtime_error("Preview grid is invalid.");
        auto check = [&](const QString& axis, double start, double step, int count) {
            const auto& a = motorAxes_[axis];
            const double end = start + (count - 1) * step;
            if (start < a.softMin || start > a.softMax || end < a.softMin || end > a.softMax)
                throw std::runtime_error(QString("%1 preview range exceeds travel limits.").arg(axis).toStdString());
        };
        check("X0", mosaicPreviewX0Start_->value(), mosaicPreviewX0Step_->value(), nx0);
        check("X90", mosaicPreviewX90Start_->value(), mosaicPreviewX90Step_->value(), nx90);
        check("Z", mosaicPreviewZStart_->value(), mosaicPreviewZStep_->value(), mosaicPreviewZCount_->value());
        const auto& r = motorAxes_["R"];
        const double begin = ctBeginningAngleSpin_->value();
        if (mosaicPixelSpin_->value() <= 0) throw std::runtime_error("Set Mosaic pixel size before preview acquisition.");
        if (begin < r.softMin || begin + 90 > r.softMax) throw std::runtime_error("Preview R range exceeds limits.");
        const double flatMove=mosaicFormalFlatMove_->value(), yStart=motorAxes_["Y"].currentValue;
        if(!std::isfinite(flatMove)||std::abs(flatMove)<1e-9)throw std::runtime_error("Preview Shared Y flat move must be non-zero.");
        check("Y",yStart,flatMove,2);
        if (!QDir().mkpath(root)) throw std::runtime_error("Cannot create Mosaic preview directory.");
        if (!QDir().mkpath(QDir(root).filePath("R0")) || !QDir().mkpath(QDir(root).filePath("R90")))
            throw std::runtime_error("Cannot create Mosaic preview phase directories.");
        mosaicRoot_ = root;
        mosaicPreviewOriginX0_ = mosaicPreviewX0Start_->value();
        mosaicPreviewOriginX90_ = mosaicPreviewX90Start_->value();
        mosaicPreviewOriginZ_ = mosaicPreviewZStart_->value();
        mosaicPreviewReturnStage_ = -1; mosaicPreviewInitStage_ = 0; mosaicPreviewFlatStage_ = 0; mosaicPreviewCapturePending_ = false;
        mosaicPreviewImageWidth_=0; mosaicPreviewImageHeight_=0;
        projectionMaps_ = {};
        ++projectionStitchGeneration_; projectionStitchCancel_.store(true);
        projectionStitchPending_ = false; projectionStitchSave_ = false;
        mosaicPreviewTiles_.clear(); mosaicPreviewIndex_ = 0; mosaicPreviewPhase_ = 0;
        mosaicPreviewXIndex_ = 0; mosaicPreviewZIndex_ = 0; mosaicPositionStage_ = 0;
        mosaicFormalMode_ = false; mosaicPreviewMode_ = true; mosaicRunning_ = true; ++mosaicGeneration_;
        mosaicRestoreLive_ = cameraLiveRunning_;
        if (cameraLiveRunning_) stopCameraLivePreview(false);
        mosaicPreviewRecord_ = QJsonObject{{"TYPE", "CT_STREAM_MOSAIC_PREVIEW"}, {"VERSION", 2},
            {"Y_START_UM",yStart},{"FLAT_MOVE_UM",flatMove},{"FLATS",QJsonObject{}},
            {"EXPOSURE_VALUE",cameraExposureSpin_->value()},{"EXPOSURE_UNIT",cameraExposureUnitCombo_->currentText()},
            {"ROI_X",cameraRoiXSpin_->value()},{"ROI_Y",cameraRoiYSpin_->value()},
            {"SOFTWARE_VERSION", QStringLiteral(CT_STREAM_VERSION)}, {"BEGINNING_ANGLE_DEG", begin},
            {"PIXEL_UM", mosaicPixelSpin_->value()}, {"RETURN_TO_START", "pending"},
            {"IMAGE_WIDTH", cameraRoiWidthSpin_->value()}, {"IMAGE_HEIGHT", cameraRoiHeightSpin_->value()},
            {"X0_START_UM", mosaicPreviewOriginX0_}, {"X0_STEP_UM", mosaicPreviewX0Step_->value()}, {"X0_COUNT", nx0},
            {"X90_START_UM", mosaicPreviewOriginX90_}, {"X90_STEP_UM", mosaicPreviewX90Step_->value()}, {"X90_COUNT", nx90},
            {"Z_START_UM", mosaicPreviewOriginZ_}, {"Z_STEP_UM", mosaicPreviewZStep_->value()}, {"Z_COUNT", mosaicPreviewZCount_->value()},
            {"COMPLETED", false}};
        if (!writeMosaicPreviewManifest(false)) return;
        writeCtRecoveryState("RUNNING", "Mosaic preview positioning started.");
        setMosaicLocked(true);
        ctStatusLabel_->setText(QString("Mosaic preview 0/%1").arg(total));
        appendLog(QString("Mosaic projection preview started: %1 positions (R=0 and R=90), including each start position, one TIFF per position plus one flat per direction.").arg(total));
        advanceMosaicPreview();
    }
    catch (const std::exception& e) { appendLog("Mosaic preview start failed: " + QString::fromUtf8(e.what())); }
}

void MainWindow::startMosaicFormalAcquisition()
{
    beginFormal(nullptr,{});
}

void MainWindow::beginFormal(const recovery::Inspection *resume,const QSet<int> &requested)
{
    if (gratingActive_) return;
    if (mosaicRunning_ || ctRunning_ || timingCalibrationRunning_ || mosaicRecoveringJobs_ || mosaicChecking_ ||
        mosaicReconBusy_ || shuttingDown_ ||
        (!resume && controller_.isBusy()))
    { appendLog("Finish active work before starting formal Mosaic CT."); return; }
    try {
        if (!qEnvironmentVariableIsSet("CT_UI_SMOKE") && !motorArmed_)
            throw std::runtime_error("S7 is read only. Verify the stage before enabling motion.");
        if (!motorConnected_ || !cameraWorker_ || !ctWriter_ || ctHardwareStopPending_ || (ctRecoveryPending_ && !ctRecoveryConfirmed_))
            throw std::runtime_error("Hardware is not ready or recovery is pending.");
        const QString root = resume ? resume->root : mosaicAcquisitionDirectory(ctSavePathEdit_->text());
        if (resume) applyRecoveryControls(resume->manifest);
        if (mosaicFormalScanMode_->currentIndex() != 0 && !qEnvironmentVariableIsSet("CT_UI_SMOKE"))
            throw std::runtime_error("S7 Fly is unavailable with the stored positioning profile.");
        for (const QString& axis : {QString("R"), QString("X0"), QString("X90"), QString("Z"), QString("Y")})
            if (!motorAxes_.contains(axis) || !motorAxes_[axis].hasPosition || motorAxes_[axis].active)
                throw std::runtime_error("R/X0/X90/Z/Y positions must be known and idle.");
        mosaicResumeChecks_.clear();
        if (resume) {
            for (const auto &axis:QStringList{"R","Y","X0","X90","Z"}) {
                const auto &a=motorAxes_[axis];
                mosaicResumeChecks_.append({axis,qint64(std::llround(a.currentValue*a.pulsePerUnit))});
            }
        }
        const int nx0 = mosaicPositionCount(mosaicPreviewX0Count_->value()), nx90 = mosaicPositionCount(mosaicPreviewX90Count_->value()), nz = mosaicPreviewZCount_->value();
        mosaicFormalTotalTiles_ = nx0 * nx90 * nz;
        if (mosaicFormalTotalTiles_ <= 0 || mosaicFormalTotalTiles_ > 10000) throw std::runtime_error("Formal Mosaic grid is invalid.");
        auto check = [&](const QString& axis, double start, double step, int count) {
            const auto& a = motorAxes_[axis]; const double end = start + (count - 1) * step;
            if (start < a.softMin || start > a.softMax || end < a.softMin || end > a.softMax)
                throw std::runtime_error(QString("%1 formal Mosaic range exceeds travel limits.").arg(axis).toStdString());
        };
        check("X0", mosaicPreviewX0Start_->value(), mosaicPreviewX0Step_->value(), nx0);
        check("X90", mosaicPreviewX90Start_->value(), mosaicPreviewX90Step_->value(), nx90);
        check("Z", mosaicPreviewZStart_->value(), mosaicPreviewZStep_->value(), nz);
        const bool fly = mosaicFormalScanMode_->currentIndex() == 1;
        const int flatCount = fly ? mosaicFormalFlyFlatCount_->value() : mosaicFormalFlatCount_->value();
        ctProjectionNumSpin_->setValue(mosaicFormalProjectionCount_->value());
        updateCtFlyDerivedParams();
        if (fly && (!(timingCalibrationValid_ && timingCalibrationMatchesCurrentUi())
            || ctFlyDerivedSpeedDegPerSec_ <= 0.0 || ctFlyDerivedScanTimeS_ <= 0.0
            || ctFlyDerivedLeadAngleDeg_ >= 90.0))
            throw std::runtime_error("Fly Mosaic requires valid Timing calibration for the current exposure/ROI.");
        const auto& r = motorAxes_["R"]; const double logical = ctBeginningAngleSpin_->value();
        if (fly && (!r.speedSpin || ctFlyDerivedSpeedDegPerSec_ > r.speedSpin->value()
            || logical - ctFlyDerivedLeadAngleDeg_ < r.softMin
            || logical + 180.0 + ctFlyDerivedLeadAngleDeg_ > r.softMax))
            throw std::runtime_error("Fly Mosaic speed or lead/sweep range exceeds R limits.");
        const auto& y = motorAxes_["Y"];
        const double sampleY=resume ? resume->manifest.value("SAMPLE_Y_UM").toDouble() : y.currentValue;
        if (sampleY<y.softMin || sampleY>y.softMax || (flatCount > 0 &&
            (sampleY + mosaicFormalFlatMove_->value() < y.softMin || sampleY + mosaicFormalFlatMove_->value() > y.softMax)))
            throw std::runtime_error("Mosaic flat Y move exceeds travel limits.");
        if (resume && fly && (ctFlyRawFrameStride_!=resume->manifest.value("RAW_STRIDE").toInt() ||
            std::abs(timingCalibrationResult_.analysis.fittedPeriodMs/
                     resume->manifest.value("RAW_PERIOD_MS").toDouble()-1.)>=.005))
            throw std::runtime_error("Fly timing changed. Check exposure, ROI and timing calibration before resume.");
        if (logical < r.softMin || logical + 180 > r.softMax) throw std::runtime_error("Formal Mosaic R range exceeds limits.");
        if (flatCount > 0 && std::abs(mosaicFormalFlatMove_->value()) < 1e-9)
            throw std::runtime_error("Formal flat move must be non-zero when flats are enabled.");
        if (!QDir().mkpath(root)) throw std::runtime_error("Cannot create formal Mosaic directory.");
        auto lock=std::make_unique<QLockFile>(QDir(root).filePath(".mosaic-session.lock"));
        lock->setStaleLockTime(0);
        if (!lock->tryLock(0)) throw std::runtime_error("Mosaic experiment is busy or read-only.");
        mosaicPauseRequested_=false;
        mosaicPauseButton_->setChecked(false);
        mosaicPauseButton_->setText(QStringLiteral("拍完本套暂停"));
        mosaicBeamReport_={};
        mosaicSnapshot_ = configFromUi(); // Freeze reconstruction settings once for the whole acquisition.
        mosaicRoot_ = root; mosaicFormalTiles_.clear(); mosaicFormalIndex_ = 0; mosaicFormalXIndex_ = 0; mosaicFormalX90Index_ = 0; mosaicFormalZIndex_ = 0; mosaicPositionStage_ = 0;
        if (resume) {
            mosaicFormalRecord_=recovery::reconcile(*resume,requested);
            mosaicSnapshot_=AppConfig::fromJsonObject(mosaicFormalRecord_.value("SNAPSHOT").toObject());
            for (const auto &v:mosaicFormalRecord_.value("TILES").toArray()) mosaicFormalTiles_.append(v.toObject());
            mosaicPositionStage_=-1;
            if (mosaicFormalRecord_.value("PENDING_RETAKES").toArray().isEmpty())
                throw std::runtime_error("All tiles verified. Use Resume Reconstruction.");
            recovery::commitReconciled(*resume,mosaicFormalRecord_);
        } else {
            auto config=mosaicConfigFromUi();
            config.flatCount=flatCount;
            mosaicSnapshot_.mosaic=config;
            mosaicFormalRecord_={
                {"TYPE","CT_STREAM_MOSAIC"},{"SOFTWARE_VERSION",QStringLiteral(CT_STREAM_VERSION)},
                {"COMPLETED",false},{"AUTO_RECONSTRUCTION",true},
                {"SCAN_MODE",fly ? "FlyScan" : "StepAndShoot"},{"BEGINNING_ANGLE_DEG",logical},
                {"PROJECTION_COUNT",mosaicFormalProjectionCount_->value()},
                {"IMAGE_WIDTH",cameraRoiWidthSpin_->value()},{"IMAGE_HEIGHT",cameraRoiHeightSpin_->value()},
                {"FLAT_GAP",fly ? 0 : mosaicFormalFlatGap_->value()},{"FLAT_COUNT",flatCount},
                {"FLAT_MOVE_UM",config.flatMoveUm},{"CONFIG",config.toJson()},
                {"X0_START_UM",config.previewX0StartUm},{"X0_STEP_UM",config.previewX0StepUm},{"X0_COUNT",nx0},
                {"X90_START_UM",config.previewX90StartUm},{"X90_STEP_UM",config.previewX90StepUm},{"X90_COUNT",nx90},
                {"Z_START_UM",config.previewZStartUm},{"Z_STEP_UM",config.previewZStepUm},{"Z_COUNT",nz},
                {"ORIGIN_CONTROLLER_UM",QJsonArray{config.previewX0StartUm,config.previewX90StartUm,config.previewZStartUm}}
            };
            freezeMosaicPlan(sampleY,fly ? timingCalibrationResult_.analysis.fittedPeriodMs : 0.,
                             fly ? ctFlyRawFrameStride_ : 1);
        }
        mosaicExperimentLock_=std::move(lock);
        mosaicPreviewMode_ = false; mosaicFormalMode_ = true; mosaicRunning_ = true; ++mosaicGeneration_; mosaicRestoreLive_ = cameraLiveRunning_;
        if (cameraLiveRunning_) stopCameraLivePreview(false);
        mosaicReconManifestEdit_->setText(QDir(root).filePath("mosaic_manifest.json"));
        if (ctModeTabs_) ctModeTabs_->setCurrentIndex(4);
        if (!writeMosaicPreviewManifest(false)) return;
        writeCtRecoveryState("RUNNING", "Formal Mosaic CT positioning started."); setMosaicLocked(true);
        if (resume) resumeMosaicJobs(*resume,requested,false);
        appendLog(QString("Formal Mosaic CT started: %1 tiles (%2 X90 rows x %3 X0 columns x %4 Z layers), alternating R direction.").arg(mosaicFormalTotalTiles_).arg(nx90).arg(nx0).arg(nz));
        advanceMosaicFormalPositioning();
    } catch (const std::exception& e) {
        const auto message="Formal Mosaic start failed: " + QString::fromUtf8(e.what());
        if (mosaicRunning_) abortMosaic(message);
        else appendLog(message);
    }
}

void MainWindow::nextMosaicOrdinal()
{
    ++mosaicFormalIndex_;
    const int nx=mosaicPositionCount(mosaicPreviewX0Count_->value()),ny=mosaicPositionCount(mosaicPreviewX90Count_->value());
    mosaicFormalXIndex_=mosaicFormalIndex_%nx;
    mosaicFormalX90Index_=mosaicFormalIndex_/nx%ny;
    mosaicFormalZIndex_=mosaicFormalIndex_/nx/ny;
}

void MainWindow::advanceMosaicFormalPositioning()
{
    if (!mosaicRunning_ || !mosaicFormalMode_ || ctRunning_ || !mosaicPendingAxis_.isEmpty()) return;
    // Recheck the state that the operator approved. No WTB/APS is sent
    // before all five fresh STR and RDP responses agree with the snapshot.
    if (!mosaicResumeChecks_.isEmpty()) {
        const auto check=mosaicResumeChecks_.takeFirst();
        mosaicPendingAxis_=check.first;
        mosaicPendingTargetPulse_=check.second;
        mosaicPendingLabel_=QString("Mosaic resume %1 %2").arg(mosaicGeneration_).arg(check.first);
        mosaicVerifyingPosition_=true;
        const QString label=mosaicPendingLabel_+" verify";
        if (qEnvironmentVariableIsSet("CT_UI_SMOKE") && qEnvironmentVariableIsSet("CT_MOSAIC_ACQUISITION_TEST")) {
            const bool ok=qEnvironmentVariable("CT_MOSAIC_TEST_RECOVER")!="bad_axis" || check.first!="Z";
            QTimer::singleShot(0,this,[this,label,ok] {
                emit kohzuController_->commandFinished(label,ok,ok?"simulated idle":"simulated stale Z position");
            });
        } else {
            QMetaObject::invokeMethod(kohzuController_,"verifyAxisPosition",Qt::QueuedConnection,
                Q_ARG(int,motorAxes_[check.first].axis),Q_ARG(qint64,check.second),Q_ARG(qint64,1),Q_ARG(QString,label));
        }
        return;
    }
    const int nx0 = mosaicPositionCount(mosaicPreviewX0Count_->value()), nx90 = mosaicPositionCount(mosaicPreviewX90Count_->value()), nz = mosaicPreviewZCount_->value();
    if (mosaicPositionStage_<=0 && mosaicFormalRecord_.contains("PENDING_RETAKES")) {
        const auto pending=mosaicFormalRecord_.value("PENDING_RETAKES").toArray();
        while (mosaicFormalZIndex_<nz &&
               !pending.contains(mosaicSnakeCell(mosaicFormalXIndex_,mosaicFormalX90Index_,mosaicFormalZIndex_,nx0,nx90).number))
            nextMosaicOrdinal();
    }
    if (mosaicFormalZIndex_<nz && mosaicPositionStage_==0 && mosaicPauseRequested_ &&
        mosaicFormalIndex_>0 && mosaicPendingAxis_.isEmpty()) { pauseMosaicBetweenTiles(); return; }
    if (mosaicFormalZIndex_ >= nz) {
        if (mosaicFormalTotalTiles_ <= 0 || mosaicFormalIndex_ != mosaicFormalTotalTiles_
            || mosaicFormalTiles_.size() != mosaicFormalTotalTiles_) {
            abortMosaic("Formal Mosaic tile count is incomplete; refusing success."); return;
        }
        for (const auto& tile : mosaicFormalTiles_)
            if (!tile.value("COMPLETED").toBool()) { abortMosaic("Formal Mosaic has an incomplete tile."); return; }
        mosaicFormalRecord_.remove("PENDING_RETAKES");
        if (!writeMosaicPreviewManifest(true)) return;
        mosaicExperimentLock_.reset();
        mosaicFormalMode_=false; mosaicRunning_=false; ++mosaicGeneration_;
        writeCtRecoveryState("COMPLETED","Formal Mosaic CT finished.");
        setMosaicLocked(false); ctModeTabs_->setCurrentIndex(4); ctSavePathEdit_->setText(mosaicRoot_);
        ctStatusLabel_->setText("Formal Mosaic CT complete");
        appendLog(QString("Formal Mosaic CT complete: %1 tiles acquired.").arg(mosaicFormalTiles_.size()));
        if (mosaicRestoreLive_) toggleCameraLivePreview();
        refreshReconQueue(); startNextQueuedReconstruction(); return;
    }
    const auto cell = mosaicSnakeCell(mosaicFormalXIndex_, mosaicFormalX90Index_, mosaicFormalZIndex_, nx0, nx90);
    const int rowOrder = cell.iy, colOrder = cell.ix;
    const int tileLinear = cell.number - 1;
    if (mosaicPositionStage_ < 4) {
        QString axis; double target = 0;
        if (mosaicPositionStage_ == -1) { axis = "Y"; target=mosaicFormalRecord_.value("SAMPLE_Y_UM").toDouble(); }
        else if (mosaicPositionStage_ == 0) { axis = "R"; mosaicFormalTileReverse_ = (mosaicFormalIndex_ & 1) != 0; target = ctBeginningAngleSpin_->value() + (mosaicFormalTileReverse_ ? 180.0 : 0.0); }
        else if (mosaicPositionStage_ == 1) { axis = "Z"; target = mosaicPreviewZStart_->value() + mosaicFormalZIndex_ * mosaicPreviewZStep_->value(); }
        else if (mosaicPositionStage_ == 2) { axis = "X90"; target = mosaicPreviewX90Start_->value() + rowOrder * mosaicPreviewX90Step_->value(); }
        else { axis = "X0"; target = mosaicPreviewX0Start_->value() + colOrder * mosaicPreviewX0Step_->value(); }
        auto& a = motorAxes_[axis]; ++mosaicPositionStage_; mosaicPendingAxis_ = axis; mosaicPendingLabel_ = QString("Mosaic formal tile %1 %2").arg(tileLinear + 1).arg(axis); mosaicMoveAccepted_ = false; mosaicMoveActiveSeen_ = false; mosaicVerifyingPosition_ = false; mosaicPendingTargetPulse_ = qint64(std::llround(target * a.pulsePerUnit));
        if (qEnvironmentVariableIsSet("CT_UI_SMOKE") && qEnvironmentVariableIsSet("CT_MOSAIC_ACQUISITION_TEST")) {
            a.currentValue = target;
            const QString label = mosaicPendingLabel_ + " verify";
            QTimer::singleShot(0, this, [this, label]() { emit kohzuController_->commandFinished(label, true, "simulated idle and position"); });
            return;
        }
        const int basePps = int(std::clamp<qint64>(std::llround(a.baseSpeedSpin->value() * a.pulsePerUnit), 1, 2500000)); const int topPps = int(std::max<qint64>(2 * basePps, std::clamp<qint64>(std::llround(a.speedSpin->value() * a.pulsePerUnit), 2, 5000000))); const int acc = int(std::clamp<qint64>(std::llround(a.accelSpin->value() * 100), 1, 10000));
        if (std::abs(target - a.currentValue) < 0.5 / a.pulsePerUnit) { mosaicVerifyingPosition_ = true; QMetaObject::invokeMethod(kohzuController_, "verifyAxisPosition", Qt::QueuedConnection, Q_ARG(int, a.axis), Q_ARG(qint64, mosaicPendingTargetPulse_), Q_ARG(qint64, 1), Q_ARG(QString, mosaicPendingLabel_ + " verify")); } else QMetaObject::invokeMethod(kohzuController_, "configureSpeedTableAndMoveAbsolute", Qt::QueuedConnection, Q_ARG(int, a.axis), Q_ARG(qint64, mosaicPendingTargetPulse_), Q_ARG(int, 0), Q_ARG(int, basePps), Q_ARG(int, topPps), Q_ARG(int, acc), Q_ARG(int, acc), Q_ARG(int, 2), Q_ARG(QString, mosaicPendingLabel_ + " speed"), Q_ARG(QString, mosaicPendingLabel_));
        return;
    }
    QString tileDir;
    try { tileDir=recovery::newTake(mosaicRoot_,tileLinear+1); }
    catch (const std::exception &e) { abortMosaic(QString::fromUtf8(e.what())); return; }
    mosaicBeamReport_={};
    ctSavePathEdit_->setText(tileDir);
    ctProjectionNumSpin_->setValue(mosaicFormalProjectionCount_->value());
    mosaicSnapshot_.ctAcquisitionUi.beginningAngleDeg = ctBeginningAngleSpin_->value();
    mosaicSnapshot_.ctAcquisitionUi.projectionNum = mosaicFormalProjectionCount_->value();
    mosaicSnapshot_.ctAcquisitionUi.stepFlatMoveUm = mosaicFormalRecord_.value("FLAT_MOVE_UM").toDouble();
    mosaicSnapshot_.ctAcquisitionUi.stepFlatNum = mosaicFormalRecord_.value("FLAT_COUNT").toInt();
    mosaicSnapshot_.ctAcquisitionUi.stepFlatGap = mosaicFormalRecord_.value("FLAT_GAP").toInt();
    mosaicSnapshot_.phase.pixelSizeUm = mosaicFormalRecord_.value("CONFIG").toObject().value("PIXEL_UM").toDouble();
    mosaicSnapshot_.io.correctionMode = mosaicSnapshot_.ctAcquisitionUi.stepFlatNum ? CorrectionMode::Flat : CorrectionMode::None;
    mosaicSnapshot_.io.reconMethod = ReconMethod::OfflineFBP;
    mosaicSnapshot_.io.saveDepth = SaveDepth::Bit32;
    mosaicSnapshot_.io.saveFormat = QStringLiteral("tiff");
    // Every Mosaic tile must share the validated edge-treatment baseline;
    // otherwise tile brightness and the registration core are not comparable.
    mosaicSnapshot_.preprocess.edgeExtendPx = 256;
    mosaicSnapshot_.preprocess.taperWidth = 0;
    mosaicSnapshot_.stripe.enable = false; // Keep automatic Mosaic tiles on the validated baseline.
    QJsonObject tile{{"INDEX", tileLinear + 1}, {"IX", colOrder}, {"IY", rowOrder}, {"IZ", mosaicFormalZIndex_}, {"R_DIRECTION", mosaicFormalTileReverse_ ? "reverse" : "forward"}, {"MOTOR_START_ANGLE_DEG", ctBeginningAngleSpin_->value() + (mosaicFormalTileReverse_ ? 180.0 : 0.0)}, {"LOGICAL_BEGINNING_ANGLE_DEG", ctBeginningAngleSpin_->value()}, {"X0_UM", motorAxes_["X0"].currentValue}, {"X90_UM", motorAxes_["X90"].currentValue}, {"Z_UM", motorAxes_["Z"].currentValue}, {"DIRECTORY", QFileInfo(tileDir).fileName()}, {"ACTUAL_CONTROLLER_UM", QJsonObject{{"X0", motorAxes_["X0"].currentValue}, {"X90", motorAxes_["X90"].currentValue}, {"Z", motorAxes_["Z"].currentValue}}}};
    tile["ACQUISITION_ORDER"]=mosaicFormalIndex_+1;
    tile["Y_SAMPLE_UM"]=motorAxes_["Y"].currentValue;
    tile["TAKE_ID"]=QUuid::createUuid().toString(QUuid::Id128);
    mosaicFormalTiles_.append(tile);
    if (!writeMosaicPreviewManifest(false)) return;
    if (qEnvironmentVariableIsSet("CT_UI_SMOKE") && qEnvironmentVariableIsSet("CT_MOSAIC_ACQUISITION_TEST")) {
        ctSettings_ = {};ctSettings_.savePath=tileDir;ctSettings_.reconConfig=mosaicSnapshot_;
        ctSettings_.reconConfig.io.watchDir=tileDir;ctSettings_.reconConfig.io.saveDir=QDir(tileDir).filePath("Recon");
        ctSettings_.reconConfig.geometry.volW=8;ctSettings_.reconConfig.geometry.volH=8;
        ctSettings_.reconConfig.geometry.totalAngles=mosaicFormalProjectionCount_->value();
        ctSettings_.reconConfig.geometry.corAuto=true;ctSettings_.reconConfig.geometry.corShift=0;
        ctSettings_.reconConfig.geometry.angleOffsetDeg=ctBeginningAngleSpin_->value();
        if(qEnvironmentVariable("CT_MOSAIC_TEST_FAILURE")=="queue_conflict"){
            QDir().mkpath(ctSettings_.reconConfig.io.saveDir);QFile sentinel(QDir(ctSettings_.reconConfig.io.saveDir).filePath("existing.txt"));
            if(sentinel.open(QIODevice::WriteOnly))sentinel.write("preserve");}
        if (mosaicFormalRecord_.contains("PLAN_SHA256")) {
            simulateMonitoredMosaicTile();
            return;
        }
        const int n = mosaicFormalProjectionCount_->value();
        cv::Mat frame(8, 8, CV_16U, cv::Scalar(10000));
        for (int i=1; i<=n; ++i) writeImageFile(QDir(tileDir).filePath(QString("Tomo_%1.tif").arg(i,7,10,QLatin1Char('0'))), frame);
        writeImageFile(QDir(tileDir).filePath("alignment180.tif"), frame);
        const int gap = mosaicFormalRecord_.value("FLAT_GAP").toInt();
        const int flatFrames = mosaicFormalRecord_.value("FLAT_COUNT").toInt() * (2 + (gap > 0 ? (n-1)/gap : 0));
        for (int i=1; i<=flatFrames; ++i)
            writeImageFile(QDir(tileDir).filePath(QString("Flat_%1.tif").arg(i,7,10,QLatin1Char('0'))), frame);
        atomicJson(QDir(tileDir).filePath("scan_manifest.json"), {{"COMPLETED", true},
            {"TIMING", QJsonObject{{"TOMO_COUNT_SAVED", n}}},
            {"ACQUISITION", QJsonObject{{"IMAGE_WIDTH", 8}, {"IMAGE_HEIGHT", 8}}}});
        if (qEnvironmentVariable("CT_MOSAIC_TEST_FAILURE") == "missing_flat")
            QFile::remove(QDir(tileDir).filePath("Flat_0000003.tif"));
        if (qEnvironmentVariable("CT_MOSAIC_TEST_FAILURE") == "missing_frame")
            QFile::remove(QDir(tileDir).filePath("Tomo_0000008.tif"));
        QTimer::singleShot(0, this, [this]() { finishMosaicFormalTile(true, "simulated camera/writer"); });
        return;
    }
    mosaicLaunchingTile_ = true; startCtAcquisition(); mosaicLaunchingTile_ = false;
    if (!ctRunning_) { abortMosaic("Formal Mosaic tile acquisition could not start."); return; } setMosaicLocked(true);
}

void MainWindow::finishMosaicFormalTile(bool ok, const QString& message)
{
    if (!mosaicFormalMode_) return;
    if (!mosaicFormalTiles_.isEmpty() && !mosaicBeamReport_.isEmpty()) {
        mosaicFormalTiles_.last()["BEAM_QUALITY"]=mosaicBeamReport_;
        if (mosaicBeamReport_["STATUS"]!="OK" && mosaicBeamReport_["STATUS"]!="EMPTY") {
            abortMosaic(mosaicFormalTiles_.last()["DIRECTORY"].toString()+" "+BeamQuality::describe(mosaicBeamReport_));
            return;
        }
        mosaicFormalRecord_["LAST_GOOD_FLAT_P99"]=mosaicBeamReport_.value("FLAT_P99");
    }
    if (!ok) { abortMosaic(message); return; }
    if (mosaicFormalTiles_.isEmpty()) { abortMosaic("Formal Mosaic tile record is missing."); return; }
    const QString dir = QDir(mosaicRoot_).filePath(mosaicFormalTiles_.last().value("DIRECTORY").toString());
    QFile scanFile(QDir(dir).filePath("scan_manifest.json"));
    if (!scanFile.open(QIODevice::ReadOnly)) { abortMosaic("Tile scan manifest is missing."); return; }
    const auto scan = QJsonDocument::fromJson(scanFile.readAll()).object();
    const auto acq = scan.value("ACQUISITION").toObject();
    const int count = mosaicFormalRecord_.value("PROJECTION_COUNT").toInt();
    if (!scan.value("COMPLETED").toBool() || count <= 0
        || scan.value("TIMING").toObject().value("TOMO_COUNT_SAVED").toInt() != count
        || acq.value("IMAGE_WIDTH").toInt() != mosaicFormalRecord_.value("IMAGE_WIDTH").toInt()
        || acq.value("IMAGE_HEIGHT").toInt() != mosaicFormalRecord_.value("IMAGE_HEIGHT").toInt()) {
        abortMosaic("Tile scan is incomplete or dimensions do not match the plan."); return;
    }
    QStringList required;
    for (int i=1; i<=count; ++i) required << QString("Tomo_%1.tif").arg(i,7,10,QLatin1Char('0'));
    required << "alignment180.tif";
    const int gap = mosaicFormalRecord_.value("FLAT_GAP").toInt();
    const int expectedFlats = mosaicFormalRecord_.value("FLAT_COUNT").toInt()
        * (2 + (gap > 0 ? (count - 1) / gap : 0));
    for (int i=1; i<=expectedFlats; ++i)
        required << QString("Flat_%1.tif").arg(i,7,10,QLatin1Char('0'));
    for (const auto& name : required) {
        QFileInfo file(QDir(dir).filePath(name));
        if (!file.isFile() || file.size() <= 0) { abortMosaic("Missing/empty tile frame: " + file.filePath()); return; }
    }
    if (mosaicFormalRecord_.contains("PLAN_SHA256")) {
        try {
            recovery::verifyTile(mosaicFormalRecord_,mosaicFormalTiles_.last(),scan,mosaicFormalIndex_);
            mosaicFormalTiles_.last()["INPUT_SHA256"]=recovery::inputIdentity(dir,scan,nullptr,false);
        } catch (const std::exception &e) {abortMosaic(QString::fromUtf8(e.what()));return;}
    }
    setMosaicLocked(true);
    const auto id=mosaicFormalTiles_.last().value("INDEX").toInt();
    for (int i=int(mosaicFormalTiles_.size())-2;i>=0;--i)
        if (mosaicFormalTiles_.at(i).value("INDEX")==id) mosaicFormalTiles_.removeAt(i);
    if (mosaicFormalRecord_.contains("PENDING_RETAKES")) {
        auto pending=mosaicFormalRecord_.value("PENDING_RETAKES").toArray();
        for (int i=int(pending.size())-1;i>=0;--i) if (pending.at(i)==id) pending.removeAt(i);
        mosaicFormalRecord_["PENDING_RETAKES"]=pending;
    }
    mosaicFormalTiles_.last()["COMPLETED"] = true;
    // Persist verified capture completion before creating the reconstruction job.
    if (!writeMosaicPreviewManifest(false)) return;
    if (!enqueueCtReconJob()) { abortMosaic("Tile acquired, but reconstruction enqueue failed; saved projections retained."); return; }
    if (qEnvironmentVariableIsSet("CT_UI_SMOKE") && qEnvironmentVariableIsSet("CT_MOSAIC_ACQUISITION_TEST")) {
        mosaicFormalRecord_["TEST_ENQUEUED_COUNT"] = mosaicFormalRecord_.value("TEST_ENQUEUED_COUNT").toInt()+1;
        if (!activeQueueJobPath_.isEmpty()) mosaicFormalRecord_["TEST_CAPTURE_PROGRESS_WITH_RECON"] = true;
    }
    nextMosaicOrdinal();
    if (mosaicPauseRequested_ && (mosaicFormalTiles_.size()<mosaicFormalTotalTiles_ ||
                                 !mosaicFormalRecord_.value("PENDING_RETAKES").toArray().isEmpty())) {
        pauseMosaicBetweenTiles();
        return;
    }
    mosaicPositionStage_ = 0; mosaicPendingAxis_.clear(); mosaicPendingLabel_.clear(); if (!writeMosaicPreviewManifest(false)) return;
    const int generation = mosaicGeneration_;
    QTimer::singleShot(300, this, [this, generation]() { if (generation == mosaicGeneration_) advanceMosaicFormalPositioning(); });
}

void MainWindow::advanceMosaicPreview()
{
    if (!mosaicRunning_ || !mosaicPreviewMode_ || ctRunning_ || mosaicPreviewCapturePending_ || !mosaicPendingAxis_.isEmpty()) return;
    const int xCount = mosaicPositionCount(mosaicPreviewPhase_ == 0 ? mosaicPreviewX0Count_->value() : mosaicPreviewX90Count_->value());
    const QString xAxis = mosaicPreviewPhase_ == 0 ? QStringLiteral("X0") : QStringLiteral("X90");
    if (mosaicPreviewZIndex_ >= mosaicPreviewZCount_->value()) {
        if (mosaicPreviewPhase_ == 0) { mosaicPreviewPhase_ = 1; mosaicPreviewInitStage_ = 0; mosaicPreviewFlatStage_ = 0; mosaicPreviewZIndex_ = 0; mosaicPreviewXIndex_ = 0; mosaicPositionStage_ = 0; advanceMosaicPreview(); return; }
        if (mosaicPreviewReturnStage_ < 0) {
            mosaicPreviewReturnStage_ = 0;
            mosaicPreviewRecord_["CAPTURE_COMPLETED"] = true;
            if (!writeMosaicPreviewManifest(false)) return;
            requestProjectionStitch(QDir(mosaicRoot_).filePath("mosaic_preview_manifest.json"), true);
        }
        returnMosaicPreviewToStart();
        return;
    }
    if (mosaicPreviewInitStage_ < 2) {
        const QString axis = mosaicPreviewInitStage_++ == 0 ? "X0" : "X90";
        moveMosaicPreviewAxis(axis, mosaicPreviewRecord_.value(axis + "_START_UM").toDouble(), "Mosaic preview initial " + axis);
        return;
    }
    if (mosaicPositionStage_ < 3) {
        QString axis; double target = 0;
        if (mosaicPositionStage_ == 0) { axis = "R"; target = ctBeginningAngleSpin_->value() + (mosaicPreviewPhase_ ? 90.0 : 0.0); }
        else if (mosaicPositionStage_ == 1) { axis = "Z"; target = mosaicPreviewZStart_->value() + mosaicPreviewZIndex_ * mosaicPreviewZStep_->value(); }
        else {
            int ix = (mosaicPreviewZIndex_ & 1) ? (xCount - 1 - mosaicPreviewXIndex_) : mosaicPreviewXIndex_;
            target = (mosaicPreviewPhase_ == 0 ? mosaicPreviewX0Start_->value() : mosaicPreviewX90Start_->value()) + ix * (mosaicPreviewPhase_ == 0 ? mosaicPreviewX0Step_->value() : mosaicPreviewX90Step_->value()); axis = xAxis;
        }
        ++mosaicPositionStage_;
        moveMosaicPreviewAxis(axis, target, QString("Mosaic preview %1 %2").arg(mosaicPreviewIndex_ + 1).arg(axis));
        return;
    }
    const QString phase=mosaicPreviewPhase_?"R90":"R0";
    if(mosaicPreviewFlatStage_==0){
        mosaicPreviewFlatStage_=1;
        ctStatusLabel_->setText(phase+": moving Y out for flat");
        moveMosaicPreviewAxis("Y",mosaicPreviewRecord_.value("Y_START_UM").toDouble()+mosaicPreviewRecord_.value("FLAT_MOVE_UM").toDouble(),"Mosaic preview flat Y out");return;
    }
    if(mosaicPreviewFlatStage_==1){
        const QString relative=phase+"/Flat_0000001.tif";
        QJsonObject flat{{"FILE",relative},{"COMPLETED",false},{"ANGLE_DEG",motorAxes_["R"].currentValue},
            {"X0_UM",motorAxes_["X0"].currentValue},{"X90_UM",motorAxes_["X90"].currentValue},{"Z_UM",motorAxes_["Z"].currentValue},{"Y_UM",motorAxes_["Y"].currentValue}};
        auto flats=mosaicPreviewRecord_.value("FLATS").toObject();flats[phase]=flat;mosaicPreviewRecord_["FLATS"]=flats;
        if(!writeMosaicPreviewManifest(false))return;
        mosaicPreviewFlatStage_=2;ctStatusLabel_->setText(phase+": flat exposure");
        captureMosaicPreviewFrame(QDir(mosaicRoot_).filePath(relative));return;
    }
    if(mosaicPreviewFlatStage_==2)return;
    if(mosaicPreviewFlatStage_==3){
        mosaicPreviewFlatStage_=4;ctStatusLabel_->setText(phase+": returning Y after flat");
        moveMosaicPreviewAxis("Y",mosaicPreviewRecord_.value("Y_START_UM").toDouble(),"Mosaic preview flat Y back");return;
    }
    QJsonObject tile{{"INDEX", mosaicPreviewIndex_ + 1}, {"PHASE", mosaicPreviewPhase_ == 0 ? "R0" : "R90"}, {"ANGLE_DEG", ctBeginningAngleSpin_->value() + (mosaicPreviewPhase_ ? 90.0 : 0.0)}, {"R_UM", motorAxes_["R"].currentValue}, {"X0_UM", motorAxes_["X0"].currentValue}, {"X90_UM", motorAxes_["X90"].currentValue}, {"Z_UM", motorAxes_["Z"].currentValue}};
    tile["FILE"] = QDir(mosaicRoot_).filePath(QString("%1/Preview_%2_%3.tiff").arg(mosaicPreviewPhase_ ? "R90" : "R0").arg(mosaicPreviewIndex_ + 1, 4, 10, QLatin1Char('0')).arg(mosaicPreviewPhase_ ? "X90" : "X0"));
    tile["X_INDEX"] = (mosaicPreviewZIndex_ & 1) ? xCount - 1 - mosaicPreviewXIndex_ : mosaicPreviewXIndex_;
    tile["Z_INDEX"] = mosaicPreviewZIndex_;
    mosaicPreviewTiles_.append(tile); if (!writeMosaicPreviewManifest(false)) return;
    ctStatusLabel_->setText(QString("Mosaic preview %1/%2: exposure").arg(mosaicPreviewIndex_ + 1).arg(mosaicPositionCount(mosaicPreviewX0Count_->value()) * mosaicPreviewZCount_->value() + mosaicPositionCount(mosaicPreviewX90Count_->value()) * mosaicPreviewZCount_->value()));
    captureMosaicPreviewFrame(tile["FILE"].toString());
}

void MainWindow::captureMosaicPreviewFrame(const QString& path)
{
    mosaicPreviewCapturePending_=true;mosaicPreviewCapturePath_=path;
    PvcamCaptureSettings settings; settings.frameCount = 1; settings.exposureValue = mosaicPreviewRecord_.value("EXPOSURE_VALUE").toDouble(); settings.exposureUnit = mosaicExposureUnitFromText(mosaicPreviewRecord_.value("EXPOSURE_UNIT").toString()); settings.roiX = mosaicPreviewRecord_.value("ROI_X").toInt(); settings.roiY = mosaicPreviewRecord_.value("ROI_Y").toInt(); settings.roiWidth = mosaicPreviewRecord_.value("IMAGE_WIDTH").toInt(); settings.roiHeight = mosaicPreviewRecord_.value("IMAGE_HEIGHT").toInt(); settings.saveRaw = true; settings.outputDir = QFileInfo(path).absolutePath(); settings.singleFramePath = path; settings.queueCapacity = 1; settings.previewIntervalMs = 0;
    if(qEnvironmentVariableIsSet("CT_UI_SMOKE")&&qEnvironmentVariableIsSet("CT_PREVIEW_FLAT_TEST")){
        auto trace=mosaicPreviewRecord_.value("TEST_TRACE").toArray();trace.append(QJsonObject{{"CAPTURE",QDir(mosaicRoot_).relativeFilePath(path)},{"Y",motorAxes_["Y"].currentValue},{"FLAT",mosaicPreviewFlatStage_==2}});mosaicPreviewRecord_["TEST_TRACE"]=trace;
        const auto mode=qEnvironmentVariable("CT_PREVIEW_FLAT_TEST");
        const bool flat=mosaicPreviewFlatStage_==2;
        cv::Mat frame(settings.roiHeight,settings.roiWidth,CV_16U,cv::Scalar(flat?20000:10000));
        if(flat && mode=="clipped"){
            frame.at<unsigned short>(0,0)=0;
            frame.at<unsigned short>(1,1)=65535;
        }
        if(flat && (mode=="dark" || (mode=="dark90" && mosaicPreviewPhase_==1))){
            frame.setTo(500);
            frame.at<unsigned short>(0,0)=65535;
        }
        const bool ok=!(mode=="capture_fail"&&flat)&&writeImageFile(path,frame);
        const int generation=mosaicGeneration_;
        QTimer::singleShot(0,this,[this,ok,generation]{if(generation==mosaicGeneration_)finishMosaicPreviewCapture(ok,"simulated capture");});return;
    }
    QMetaObject::invokeMethod(cameraWorker_, "startCapture", Qt::QueuedConnection, Q_ARG(ct::PvcamCaptureSettings, settings));
}

void MainWindow::moveMosaicPreviewAxis(const QString& axis, double target, const QString& label)
{
    auto& a = motorAxes_[axis];
    if (target < a.softMin || target > a.softMax) { abortMosaic("Preview target exceeds travel limits: " + axis); return; }
    mosaicPendingAxis_ = axis; mosaicPendingLabel_ = label;
    mosaicMoveAccepted_ = false; mosaicMoveActiveSeen_ = false; mosaicVerifyingPosition_ = false;
    mosaicPendingTargetPulse_ = qint64(std::llround(target * a.pulsePerUnit));
    const int base = int(std::clamp<qint64>(std::llround(a.baseSpeedSpin->value()*a.pulsePerUnit),1,2500000));
    const int top = int(std::max<qint64>(2*base,std::clamp<qint64>(std::llround(a.speedSpin->value()*a.pulsePerUnit),2,5000000)));
    const int acc = int(std::clamp<qint64>(std::llround(a.accelSpin->value()*100),1,10000));
    if(qEnvironmentVariableIsSet("CT_UI_SMOKE")&&qEnvironmentVariableIsSet("CT_PREVIEW_FLAT_TEST")){
        auto trace=mosaicPreviewRecord_.value("TEST_TRACE").toArray();trace.append(QJsonObject{{"AXIS",axis},{"TARGET",target},{"LABEL",label}});mosaicPreviewRecord_["TEST_TRACE"]=trace;
        const auto test=qEnvironmentVariable("CT_PREVIEW_FLAT_TEST");
        if(test=="stop_out"&&label=="Mosaic preview flat Y out"){abortMosaic("Simulated Stop during Y flat move");return;}
        const bool ok=!(test=="return_fail"&&label=="Mosaic preview flat Y back");
        if(ok)a.currentValue=target;mosaicVerifyingPosition_=true;
        QTimer::singleShot(0,this,[this,label,ok]{emit kohzuController_->commandFinished(label+" verify",ok,ok?"simulated idle/position":"simulated Y return failure");});return;
    }
    if (qEnvironmentVariableIsSet("CT_UI_SMOKE") && qEnvironmentVariableIsSet("CT_PREVIEW_RETURN_TEST")) {
        if (qEnvironmentVariable("CT_PREVIEW_RETURN_TEST") == "fail" && axis == "Z") { abortMosaic("Simulated return verification failure"); return; }
        a.currentValue = target; mosaicVerifyingPosition_ = true;
        QTimer::singleShot(0, this, [this,label] { emit kohzuController_->commandFinished(label + " verify", true, "simulated idle/position"); });
        return;
    }
    if (std::abs(target-a.currentValue)<0.5/a.pulsePerUnit) {
        mosaicVerifyingPosition_=true;
        QMetaObject::invokeMethod(kohzuController_,"verifyAxisPosition",Qt::QueuedConnection,Q_ARG(int,a.axis),Q_ARG(qint64,mosaicPendingTargetPulse_),Q_ARG(qint64,1),Q_ARG(QString,label+" verify"));
    } else QMetaObject::invokeMethod(kohzuController_,"configureSpeedTableAndMoveAbsolute",Qt::QueuedConnection,
        Q_ARG(int,a.axis),Q_ARG(qint64,mosaicPendingTargetPulse_),Q_ARG(int,0),Q_ARG(int,base),Q_ARG(int,top),Q_ARG(int,acc),Q_ARG(int,acc),Q_ARG(int,2),Q_ARG(QString,label+" speed"),Q_ARG(QString,label));
}
void MainWindow::returnMosaicPreviewToStart()
{
    if (!mosaicRunning_ || !mosaicPreviewMode_ || !mosaicPendingAxis_.isEmpty()) return;
    const QStringList axes{"X0", "X90", "Z", "R"};
    if (mosaicPreviewReturnStage_ < axes.size()) {
        const QString axis = axes[mosaicPreviewReturnStage_++];
        const double target = mosaicPreviewRecord_.value(axis == "R" ? "BEGINNING_ANGLE_DEG" : axis + "_START_UM").toDouble();
        ctStatusLabel_->setText("Preview complete; returning " + axis + " to start");
        moveMosaicPreviewAxis(axis,target,"Mosaic preview return " + axis); return;
    }
    mosaicPreviewRecord_["RETURN_TO_START"] = "completed";
    QJsonObject actual;for(const auto& axis:axes) actual[axis]=motorAxes_[axis].currentValue;
    mosaicPreviewRecord_["RETURN_ACTUAL_POSITIONS"] = actual;
    if (!writeMosaicPreviewManifest(true)) return;
    mosaicPreviewMode_=false;mosaicRunning_=false;++mosaicGeneration_;
    writeCtRecoveryState("COMPLETED","Mosaic preview finished and returned to UI start positions.");
    setMosaicLocked(false);ctSavePathEdit_->setText(mosaicRoot_);ctStatusLabel_->setText("Preview complete; returned to start");
    appendLog(QString("Mosaic projection preview complete: %1 positions saved; X0/X90/Z/R returned to start.").arg(mosaicPreviewTiles_.size()));
    if (mosaicRestoreLive_) toggleCameraLivePreview();
}

void MainWindow::finishMosaicPreviewCapture(bool ok, const QString& message)
{
    if (!mosaicPreviewMode_ || !mosaicPreviewCapturePending_) return;
    mosaicPreviewCapturePending_ = false;
    if (!ok) { abortMosaic(QString("Mosaic preview exposure failed: %1").arg(message)); return; }
    auto saved=readImageFile(mosaicPreviewCapturePath_);
    if(saved.type()!=CV_16UC1||saved.cols!=mosaicPreviewRecord_.value("IMAGE_WIDTH").toInt()||saved.rows!=mosaicPreviewRecord_.value("IMAGE_HEIGHT").toInt()){
        abortMosaic("Preview TIFF was not saved correctly or dimensions differ from requested ROI: "+mosaicPreviewCapturePath_);return;
    }
    if(mosaicPreviewFlatStage_==2){
        const QString phase=mosaicPreviewPhase_?"R90":"R0";
        if (previewFlatIsDark(saved)) {
            const auto message=QStringLiteral("%1 平场接近无光（至少 99% 像素灰度 ≤ 1024）。已中断预览，"
                                              "Y 未自动回位。请确认光束、曝光和 Y 样品位置 %2 µm。")
                .arg(phase).arg(mosaicPreviewRecord_.value("Y_START_UM").toDouble());
            abortMosaic(message);
            ctStatusLabel_->setText(QStringLiteral("平场接近无光，请检查 Y 位置"));
            return;
        }
        auto flats=mosaicPreviewRecord_.value("FLATS").toObject();auto flat=flats.value(phase).toObject();
        flat["COMPLETED"]=true;flat["IMAGE_WIDTH"]=saved.cols;flat["IMAGE_HEIGHT"]=saved.rows;flats[phase]=flat;mosaicPreviewRecord_["FLATS"]=flats;
        mosaicPreviewFlatStage_=3;if(!writeMosaicPreviewManifest(false))return;
        advanceMosaicPreview();return;
    }
    mosaicPreviewTiles_.last()["COMPLETED"] = true; ++mosaicPreviewIndex_; ++mosaicPreviewXIndex_;
    const int xCount = mosaicPositionCount(mosaicPreviewPhase_ == 0 ? mosaicPreviewX0Count_->value() : mosaicPreviewX90Count_->value());
    if (mosaicPreviewXIndex_ >= xCount) { mosaicPreviewXIndex_ = 0; ++mosaicPreviewZIndex_; }
    mosaicPositionStage_ = 0; mosaicPendingAxis_.clear(); mosaicPendingLabel_.clear(); if (!writeMosaicPreviewManifest(false)) return;
    requestProjectionStitch(QDir(mosaicRoot_).filePath("mosaic_preview_manifest.json"), false);
    const int generation = mosaicGeneration_;
    QTimer::singleShot(300, this, [this,generation] { if (generation == mosaicGeneration_) advanceMosaicPreview(); });
}

bool MainWindow::writeMosaicPreviewManifest(bool completed, const QString& error)
{
    QJsonObject& record = mosaicFormalMode_ ? mosaicFormalRecord_ : mosaicPreviewRecord_;
    const auto& tileList = mosaicFormalMode_ ? mosaicFormalTiles_ : mosaicPreviewTiles_;
    record["COMPLETED"] = completed; record["ERROR"] = error;
    QJsonArray tiles;
    const bool formal=mosaicFormalMode_ && record.contains("PLAN_SHA256");
    if (formal) record.remove("ATTEMPT");
    for (const auto &t:tileList) {
        if (formal && !t.value("COMPLETED").toBool()) record["ATTEMPT"]=t;
        else tiles.append(t);
    }
    if (formal && completed) {
        // Canonical snake order keeps the same acquisition hash after a restart.
        QHash<int,QJsonObject> byId;
        for (auto v:tiles) byId[v.toObject()["INDEX"].toInt()]=v.toObject();
        tiles={};
        for (auto v:record.value("ORDER").toArray()) tiles.append(byId.value(v.toObject()["INDEX"].toInt()));
    }
    record["TILES"]=tiles;
    if (atomicJson(QDir(mosaicRoot_).filePath(mosaicFormalMode_ ? "mosaic_manifest.json" : "mosaic_preview_manifest.json"), record)) return true;
    appendLog("Cannot commit Mosaic manifest; acquisition cannot continue.");
    static thread_local bool handlingFailure = false;
    if (!handlingFailure) { handlingFailure = true; abortMosaic("Mosaic manifest write failed."); handlingFailure = false; }
    return false;
}
void MainWindow::abortMosaic(const QString &message)
{
    if (!mosaicRunning_)
        return;
    if (mosaicFormalMode_ && ctRunning_ && mosaicWriterPending_) {
        // Leave the active tile and session lock intact until writer::finished.
        // On process exit ATTEMPT is already on disk and requires inspection.
        finishCtAcquisition(false,message);
        return;
    }
    if (mosaicPreviewMode_ && mosaicPreviewReturnStage_ >= 0) mosaicPreviewRecord_["RETURN_TO_START"] = "failed_or_stopped";
    writeMosaicPreviewManifest(false, message);
    writeCtRecoveryState("STOPPING", message);
    const auto beamStatus=mosaicFormalMode_ ? mosaicBeamReport_.value("STATUS").toString() : QString();
    mosaicExperimentLock_.reset();
    mosaicFormalMode_ = false;
    mosaicPreviewMode_ = false;
    mosaicPreviewCapturePending_ = false;
    if (cameraWorker_) QMetaObject::invokeMethod(cameraWorker_, "stopCapture", Qt::DirectConnection);
    mosaicRunning_ = false;
    ++mosaicGeneration_;
    mosaicPendingAxis_.clear();
    mosaicPendingLabel_.clear();
    ctHardwareStopPending_ = true;
    ctRecoveryPending_ = true;
    ctRecoveryConfirmed_ = false;
    if (ctRunning_)
        stopCtAcquisition();
    if (kohzuController_ && motorConnected_)
        QMetaObject::invokeMethod(kohzuController_, "recoverAfterInterruptedSession", Qt::QueuedConnection);
    else
        appendLog(QStringLiteral("Mosaic stopped while Kohzu was disconnected; recovery will run after reconnect."));
    setMosaicLocked(true);
    ctSavePathEdit_->setText(mosaicRoot_);
    if (!mosaicFormalTiles_.isEmpty() && (beamStatus=="PROBABLE_LOSS" || beamStatus=="REVIEW")) {
        const auto tile=mosaicFormalTiles_.last().value("DIRECTORY").toString();
        ctStatusLabel_->setText(tile+(beamStatus=="PROBABLE_LOSS" ? QStringLiteral(" 高度疑似掉光")
                                                                  : QStringLiteral(" 亮度异常，请检查")));
    } else ctStatusLabel_->setText(QStringLiteral("Mosaic 已中断，可检查续采"));
    ctStatusLabel_->setToolTip(message);
    appendLog("Mosaic stopped: " + message);
}
void MainWindow::runMosaicAcquisitionSmoke()
{
    if (!qEnvironmentVariableIsSet("CT_UI_SMOKE") || !qEnvironmentVariableIsSet("CT_MOSAIC_ACQUISITION_TEST")) return;
    if (qEnvironmentVariableIsSet("CT_MOSAIC_TEST_RECOVER")) {runResumeAcquisitionSmoke();return;}
    const QString root = qEnvironmentVariable("CT_MOSAIC_ACQUISITION_TEST");
    mosaicRoot_ = root;
    mosaicPreviewX0Count_->setValue(1); mosaicPreviewX90Count_->setValue(1); mosaicPreviewZCount_->setValue(qEnvironmentVariable("CT_MOSAIC_TEST_Z")=="1"?1:2);
    const bool flyTest = qEnvironmentVariable("CT_MOSAIC_TEST_MODE") == "fly";
    mosaicFormalScanMode_->setCurrentIndex(flyTest ? 1 : 0);
    if (mosaicFormalFlatGap_->isHidden() != flyTest || mosaicFormalFlyFlatCount_->isHidden() == flyTest) {
        QCoreApplication::exit(11); return;
    }
    mosaicFormalProjectionCount_->setValue(8); mosaicFormalFlatCount_->setValue(2);
    mosaicFormalFlatGap_->setValue(3); mosaicFormalFlyFlatCount_->setValue(3);
    if (auto* scroll = findChild<QScrollArea*>("mosaicPage")) {
        scroll->ensureWidgetVisible(mosaicFormalFlyFlatCount_->isHidden()
            ? static_cast<QWidget*>(mosaicFormalFlatCount_) : static_cast<QWidget*>(mosaicFormalFlyFlatCount_));
        scroll->grab().save(QDir(root).filePath("formal_controls.png"));
    }
    alphaSpin_->setValue(37);energySpin_->setValue(15.1);distanceSpin_->setValue(0.12);
    stripeEnableCheck_->setChecked(true); // A single-scan option must not affect automatic Mosaic tiles.
    mosaicSnapshot_=configFromUi();
    alphaSpin_->setValue(93);energySpin_->setValue(18.54);distanceSpin_->setValue(0.05); // Later UI edits must not change frozen jobs.
    cameraWarmOpenComplete_=true;cameraWarmOpenCompletedMs_=0;
    reconQueuePaths_.clear();
    mosaicFormalTotalTiles_ = 4*mosaicPreviewZCount_->value(); mosaicFormalIndex_ = 0; mosaicFormalXIndex_ = 0;
    mosaicFormalX90Index_ = 0; mosaicFormalZIndex_ = 0; mosaicPositionStage_ = 0;
    mosaicFormalMode_ = true; mosaicPreviewMode_ = false; mosaicRunning_ = true; ++mosaicGeneration_;
    mosaicFormalRecord_ = {{"TYPE", "CT_STREAM_MOSAIC"}, {"IMAGE_WIDTH", 8}, {"IMAGE_HEIGHT", 8},
        {"PROJECTION_COUNT", 8}, {"CONFIG", mosaicConfigFromUi().toJson()}, {"AUTO_RECONSTRUCTION", true},
        {"ORIGIN_CONTROLLER_UM", QJsonArray{mosaicPreviewX0Start_->value(), mosaicPreviewX90Start_->value(), mosaicPreviewZStart_->value()}}};
    mosaicFormalRecord_["SCAN_MODE"] = flyTest ? "FlyScan" : "StepAndShoot";
    mosaicFormalRecord_["FLAT_GAP"] = flyTest ? 0 : 3;
    mosaicFormalRecord_["FLAT_COUNT"] = flyTest ? 3 : 2;
    mosaicFormalRecord_["FLAT_MOVE_UM"] = 10000;
    if (qEnvironmentVariable("CT_MOSAIC_TEST_FAILURE") == "empty_completion") mosaicFormalZIndex_ = mosaicPreviewZCount_->value();
    advanceMosaicFormalPositioning();
    auto* poll = new QTimer(this);
    connect(poll, &QTimer::timeout, this, [this, poll, root]() {
        if (mosaicRunning_ || !activeQueueJobPath_.isEmpty() || !reconQueuePaths_.isEmpty()) return;
        poll->stop();
        const int expected[8][3] = {{0,0,0},{1,0,0},{1,1,0},{0,1,0},{0,1,1},{1,1,1},{1,0,1},{0,0,1}};
        const int total=mosaicFormalTotalTiles_;
        bool ok = mosaicFormalIndex_ == total && mosaicFormalTiles_.size() == total && mosaicFormalRecord_.value("COMPLETED").toBool()
            && mosaicFormalRecord_.value("TEST_RECON_STARTED").toArray().size()==total
            && mosaicFormalRecord_.value("TEST_RECON_FINISHED").toArray().size()==total
            && mosaicFormalRecord_.value("TEST_CAPTURE_PROGRESS_WITH_RECON").toBool()
            && mosaicFormalRecord_.value("TEST_RECON_STARTED").toArray().first().toObject().value("ACQUIRING").toBool()
            && mosaicFormalRecord_.value("TEST_RECON_STARTED").toArray().first().toObject().value("CAPTURED").toInt()<total
            && mosaicFormalRecord_.value("TEST_ENQUEUED_COUNT").toInt()==total;
        for (int i=0; ok && i<total; ++i) {
            const auto t = mosaicFormalTiles_[i];
            ok = t.value("IX").toInt() == expected[i][0] && t.value("IY").toInt() == expected[i][1]
                && t.value("IZ").toInt() == expected[i][2] && t.value("COMPLETED").toBool()
                && t.value("R_DIRECTION").toString() == (i%2 ? "reverse" : "forward");
            const QString tileDir=QDir(root).filePath(t.value("DIRECTORY").toString());
            const QString jobPath=QDir(tileDir).filePath("Recon/reconstruction.json");
            ok=ok&&mosaicFormalRecord_.value("TEST_RECON_STARTED").toArray()[i].toObject().value("PATH").toString()==jobPath
                &&mosaicFormalRecord_.value("TEST_RECON_FINISHED").toArray()[i].toString()==jobPath;
            QFile jobFile(jobPath);if(!jobFile.open(QIODevice::ReadOnly)){ok=false;break;}
            const auto job=QJsonDocument::fromJson(jobFile.readAll()).object();
            const auto settings=job.value("SETTINGS").toObject();const auto phase=settings.value("PHASE").toObject();
            ok=ok&&job.value("PROJECTION_DIR").toString()==tileDir&&job.value("OUTPUT_DIR").toString()==QDir(tileDir).filePath("Recon")
                &&settings.value("GEOMETRY").toObject().value("COR_AUTO").toBool()
                &&!settings.value("STRIPE").toObject().value("ENABLE").toBool(true)
                &&settings.value("IO").toObject().value("SAVE_DEPTH").toString()==toString(SaveDepth::Bit32)
                &&job.value("STATUS").toString()==((qEnvironmentVariableIsSet("CT_MOSAIC_TEST_RECON_FAIL")&&i==0)?"failed":"done")&&phase.value("ALPHA_RATIO").toDouble()==37
                &&std::abs(phase.value("ENERGY_KEV").toDouble()-15.1)<1e-5&&std::abs(phase.value("DISTANCE_M").toDouble()-0.12)<1e-5;
            try { mosaicVoxelOrigin(mosaicFormalRecord_, t, mosaicConfigFromUi()); } catch (...) { ok=false; }
        }
        for (int count : {1, 4, 8, 1080}) {
            double previous = 181.0;
            for (int acquired=0; acquired<count; ++acquired) {
                const double angle = ctStepProjectionAngle(0, count, acquired, true);
                const int filenameIndex = count-acquired;
                ok = ok && angle < previous && std::abs(angle - ctStepProjectionAngle(0, count, filenameIndex-1, false)) < 1e-9;
                previous = angle;
            }
            ok = ok && std::abs(previous) < 1e-9;
        }
        // Exercise the production metadata/endpoint handler for both sweep directions.
        for (bool reverse : {false, true}) {
            ctSettings_ = {}; ctSettings_.mode = CtAcquisitionMode::FlyScan;
            ctSettings_.projectionCount = 8; ctSettings_.autoCor = true;
            ctSettings_.reverseAngle = reverse; ctSettings_.rawFrameStride = 7;
            ctSettings_.logicalBeginningAngleDeg = 12.5;
            ctSettings_.beginningAngleDeg = 12.5 + (reverse ? 180 : 0);
            ctFlyFrames_.clear(); ctCor180Frame_ = {}; ctPendingFinishErrorMessage_.clear();
            ctRunning_ = true; actualCtImageSizeKnown_ = false;
            QVector<ContinuousFrameMetadata> frames;
            for (int k=0;k<=8;++k) {
                ContinuousFrameMetadata m; const auto a = ctFlyFrameAddress(k,8,reverse,true);
                m.logicalIndex=k; m.fileIndex=a.fileIndex; m.cor180=a.reference;
                m.deviceFrameNumber=100+7*k; m.bofTimestampNs=1000000LL+84000000LL*k;
                m.width=8;m.height=8;frames.append(m);
            }
            handleContinuousFrameBatch(frames,true,"simulated sweep");
            ok = ok && ctPendingFinishErrorMessage_.isEmpty() && ctProjectionIndex_==8
                && ctCor180Frame_.value("ENDPOINT_VERIFIED").toBool()
                && std::abs(ctCor180Frame_.value("ESTIMATED_ANGLE_DEG").toDouble()-192.5)<1e-9;
            for (const auto& frame : ctFlyFrames_)
                ok = ok && std::abs(frame.value("ESTIMATED_ANGLE_DEG").toDouble()
                    - (12.5+(frame.value("FILE_INDEX").toInt()-1)*22.5))<1e-9;
            ctRunning_=false;
        }
        if (qEnvironmentVariableIsSet("CT_MOSAIC_TEST_FAILURE"))
            ok = !mosaicFormalRecord_.value("COMPLETED").toBool() && mosaicFormalIndex_ == 0
                && !mosaicFormalRecord_.value("ERROR").toString().isEmpty() && reconQueuePaths_.isEmpty();
        atomicJson(QDir(root).filePath("parallel_queue_test.json"),mosaicFormalRecord_);
        QFile report(QDir(root).filePath("state_machine_test.txt"));
        if (report.open(QIODevice::WriteOnly)) report.write(ok ? "PASS: Mosaic state-machine regression\n" : "FAIL\n");
        QCoreApplication::exit(ok ? 0 : 9);
    });
    poll->start(50);
    QTimer::singleShot(30000, this, []() { QCoreApplication::exit(10); });
}
} // namespace ct
