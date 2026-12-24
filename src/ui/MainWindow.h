#pragma once

#include "app/ReconstructionController.h"
#include "core/acq/CtAcquisitionTypes.h"
#include "core/acq/ContinuousFrameRouter.h"
#include "core/acq/TimingProfileCache.h"
#include "core/acq/CtReplayAcquisitionWorker.h"
#include "core/acq/CtTiffWriter.h"
#include "core/common/PreviewSliceRenderer.h"
#include "core/config/AppConfig.h"
#include "hardware/camera/PvcamCameraWorker.h"
#include "hardware/kohzu/KohzuController.h"

#include <QMainWindow>
#include <QMap>
#include <QSet>
#include <QStringList>
#include <QThread>
#include <QThreadPool>
#include <memory>
#include <QProcess>
#include <array>
#include <thread>
#include <atomic>
#include "core/stitch/ProjectionPreview.h"
#include "core/stitch/Mosaic.h"
#include "core/stitch/MosaicRecovery.h"
#include <QLockFile>

#include <opencv2/core.hpp>

class QLabel;
class QLineEdit;
class QTextEdit;
class QProgressBar;
class QPushButton;
class QSpinBox;
class QDoubleSpinBox;
class QComboBox;
class QCheckBox;
class QCloseEvent;
class QListWidget;
class QTimer;
class QTabWidget;
class QGroupBox;

namespace ct
{

class ContrastHistogramWidget;
class GratingLink;
class ZoomPanImageView;

class MainWindow : public QMainWindow
{
    Q_OBJECT

public:
    explicit MainWindow(QWidget* parent = nullptr);
    ~MainWindow() override;
#ifdef CT_HAS_DCAM
    void runDcamUiSmoke(const QString& path, bool longTest);
#endif
    void runProjectionPreviewSmoke();
    void runMosaicAcquisitionSmoke();
    void runResumeAcquisitionSmoke();
    void runMosaicStitchSmoke();
    void runMosaicRecoverySmoke();
    void runLegacyInputValidation();
    void runManualOutputSmoke();

private:
    enum class CtFrameKind
    {
        Tomo,
        Flat,
        Cor180
    };

    AppConfig configFromUi() const;
    void applyConfig(const AppConfig& config);
    void applyDefaults();
    bool saveSessionConfig();
    QString sessionConfigPath() const;
    QString timingProfileCachePath() const;
    QString ctRecoveryStatePath() const;
    void inspectInterruptedCtSession();
    void writeCtRecoveryState(const QString& state, const QString& detail = QString());
    void setBusy(bool busy);
    void appendLog(const QString& text);
    void closeEvent(QCloseEvent* event) override;
    void shutdownWorkers();

    void browseWatchDir();
    void browseSaveDir();
    void importScanManifestForUi(const QString& path);
    void browseCameraSaveDir();
    void browseCtSavePath();
    void startCameraWorker();
    bool gratingActive_ = false;
#ifdef CT_HAS_DCAM
    GratingLink* gratingLink_ = nullptr;
    QPushButton* gratingButton_ = nullptr;
    QLabel* gratingStatus_ = nullptr;
    void setupGratingLink(QGroupBox* cameraGroup);
    void toggleGratingLink();
    void lockForGrating(bool locked);
    PvcamCaptureSettings gratingSettings_;
#endif
    void snapCameraFrame();
    void toggleCameraLivePreview();
    void stopCameraLivePreview(bool restartAfterStop = false);
    void normalizeCameraRoi();
    void applyCameraRoi();
    void resetCameraRoiFullFrame();
    void updateCameraFrame(const CameraFrame& frame);
    void updateCameraFrameForCtPreview(const CameraFrame& frame);
    void renderCameraPreviewWithCurrentWindow();
    void updateCameraPixelHover(int previewX, int previewY);
    void updateReconPixelHover(int x, int y);
    void startReconstruction();
    void startCtAcquisition();
    QWidget* createMosaicPage();
    void previewMosaicPlan();
    MosaicConfig mosaicConfigFromUi() const;
    void applyMosaicConfig(const MosaicConfig&);
    void updateMosaicPlan();
    void startMosaicAcquisition();
    void startMosaicFormalAcquisition();
    void beginFormal(const recovery::Inspection *resume,const QSet<int> &requested);
    void inspectMosaic(recovery::Check mode);
    void handleInspection(const recovery::Inspection &plan,recovery::Check mode);
    void applyRecoveryControls(const QJsonObject &m);
    void freezeMosaicPlan(double sampleY,double period,int stride);
    void resumeMosaicJobs(const recovery::Inspection &plan,const QSet<int> &exclude,bool fuse);
    void finishRecoveryQueue();
    bool recoveringMosaicJob(const QString &path) const;
    void simulateMonitoredMosaicTile();
    void nextMosaicOrdinal();
    void pauseMosaicBetweenTiles();
    void launchMosaicFusion(bool resume,bool newVersion=false);
    void startMosaicPreview();
    void advanceMosaicFormalPositioning();
    void finishMosaicFormalTile(bool ok, const QString& message);
    void advanceMosaicPreview();
    void captureMosaicPreviewFrame(const QString& path);
    void finishMosaicPreviewCapture(bool ok, const QString& message);
    bool writeMosaicPreviewManifest(bool completed, const QString& error = {});
    void abortMosaic(const QString& message);
    void setMosaicLocked(bool locked);

    void stopCtAcquisition();
    void maybeStartCtSmokeAutostart();
    void maybeStartCtReplayAutostart();
    void startInternalCtReplay();
    void handleReplayCtFrame(const CameraFrame& frame, const QString& filePath, bool isFlat, bool isCor180);
    void finishInternalCtReplay(bool ok, const QString& message);
    void startCtInitialMotorMove();
    void startCtFlyInitialMove();
    void advanceCtFlyAcquisition();
    void startCtFlyScanMove();
    bool validateCtFlyEndpoints();
    void startCtFlyScanMotorSweep();
    void startCtTimeSeriesCapture();
    void startCtMotorSpeedTableSetup();
    void sendNextCtMotorSpeedTableSetup();
    void finishCtMotorSpeedTableSetup();
    void startCtMotorTiming(const QString& action);
    void finishCtMotorTiming(const QString& action);
    bool moveCtAxisAbsolute(const QString& axisName, double targetValue, const QString& action, const QString& label);
    bool moveCtAxisRelative(const QString& axisName, double deltaValue, const QString& action, const QString& label);
    void advanceCtAcquisition();
    void requestCtFrame(CtFrameKind kind);
    void enqueueCtFrame(const CameraFrame& frame);
    void handleContinuousFrameBatch(const QVector<ContinuousFrameMetadata>& frames, bool ok, const QString& message);
    void finishCtAcquisition(bool ok, const QString& message);
    void writeCtManifest(bool completed, const QString& errorMessage);
    bool enqueueCtReconJob();
    void enqueueCurrentReconJob();
    void scheduleReconQueueRefresh();
    void refreshReconQueue();
    void moveSelectedReconQueueJob(int direction);
    void removeSelectedReconQueueJob();
    void startNextQueuedReconstruction();
    bool startQueuedReconstruction(const QString& jobPath);
    void finishQueuedReconstruction(bool ok, const QString& message, const QString& failedStage = QString(), const QString& errorCode = QString());
    void updateActiveQueueCor(double shift);
    QString writeReconResultJson(const QString& jobPath, const QJsonObject& job, const QString& status,
        const QString& failedStage, const QString& errorCode, const QString& message,
        const QString& projectionDir, const QString& outputDir, const QString& startedAt,
        const QString& finishedAt, double initialCor, double autoCor, bool hasAutoCor, double finalCor);
    void stopReconstruction();
    void saveSlices();
    void updatePreviewSlice(const cv::Mat& slice, bool updateHistogram);
    void showRightImage(const cv::Mat& image, bool updateHistogram, int projectionPhase);
    void renderPreviewWithCurrentWindow();
    void updateReconMethodUiState();
    void autoSelectZChunk();
    void startMotorWorker();
    void configureMotorAxes();
    void requestMotorConnect();
    void updateMotorAxisPosition(int axis, qint64 positionPulse, const QString& statusRaw);
    void updateMotorAxisActive(int axis, bool active);
    void moveMotorAxis(const QString& name);
    void moveMotorAxisRelative(const QString& name, int direction);
    void stopMotorAxis(const QString& name);
    void stopAllMotorAxes();
    void toggleMotorSpeedMode();
    void updateMotorUiEnabled();
    void updateCtModeUiState();
    void startTimingCalibration();
    void handleTimingCalibrationResult(const PvcamTimingCalibrationResult& result);
    void invalidateTimingCalibration(const QString& reason);
    bool restoreTimingProfileForCurrentUi(bool logHit);
    void storeTimingProfile(const PvcamTimingCalibrationResult& result);
    bool timingCalibrationMatchesCurrentUi() const;
    PvcamTimingCalibrationSettings timingCalibrationSettingsFromUi() const;
    TimingProfileKey timingProfileKeyFromUi() const;
    void updateCtFlyDerivedParams();
    void updateCtTimeSeriesDerivedParams();
    void updateContinuousTimingUi();
    void updateCtProgressUi();
    int estimateCtTotalFrames() const;
    double estimateAxisMoveSeconds(const QString& axisName, double distanceUnits) const;
    double estimateCtAcquisitionSeconds(int totalFrames) const;

    QTabWidget* reconstructionTabs_ = nullptr;
    QWidget* mosaicReconstructionPage_ = nullptr;
    QWidget* createMosaicReconstructionPage();
    void startMosaicReconstruction();
    void submitMosaicNeighbours(const QString &projection,const QString &output);
    void stopMosaicReconstruction();
    void finishMosaicReconstruction(bool ok, const QString& message, const QString& output);
    void requestProjectionStitch(const QString& path, bool save);
    void startPendingProjectionStitch();
    void returnMosaicPreviewToStart();
    void moveMosaicPreviewAxis(const QString& axis, double target, const QString& label);
    std::array<ProjectionMap, 2> projectionMaps_;
    std::thread projectionStitchThread_;
    std::atomic_bool projectionStitchCancel_{false};
    bool projectionStitchBusy_ = false;
    bool projectionStitchPending_ = false;
    bool projectionStitchSave_ = false;
    QString projectionStitchPath_;
    int projectionStitchGeneration_ = 0;
    QLineEdit* mosaicReconManifestEdit_ = nullptr;
    QDoubleSpinBox* mosaicReconRadius_ = nullptr;
    QLabel* mosaicReconStatus_ = nullptr;
    QPushButton* mosaicReconStartButton_ = nullptr;
    QPushButton* mosaicReconResumeButton_ = nullptr;
    QPushButton* mosaicResumeButton_ = nullptr;
    QPushButton* mosaicAuditButton_ = nullptr;
    QPushButton* mosaicPauseButton_ = nullptr;
    std::thread mosaicCheckThread_;
    std::atomic_bool mosaicCheckCancel_{false};
    bool mosaicChecking_=false;
    bool mosaicPauseRequested_=false;
    bool mosaicWriterPending_=false;
    bool mosaicRecoveringJobs_=false;
    QString mosaicAutoFusionManifest_;
    QString mosaicRecoveryQueueRoot_;
    bool mosaicNewFusion_=false;
    std::unique_ptr<QLockFile> mosaicExperimentLock_;
    std::unique_ptr<QLockFile> activeMosaicJobLock_;
    QPushButton* mosaicReconStopButton_ = nullptr;
    std::thread mosaicReconThread_;
    QThreadPool mosaicPairWorker_;
    std::shared_ptr<mosaic::PairCache> mosaicPairs_;
    std::shared_ptr<std::atomic_bool> mosaicPairStop_;
    std::atomic_bool mosaicReconCancel_{false};
    bool mosaicReconBusy_ = false;
    int mosaicPreviewReturnStage_ = -1;
    int mosaicPreviewInitStage_ = 0;
    QDoubleSpinBox* mosaicPreviewX0Start_ = nullptr;
    QDoubleSpinBox* mosaicPixelSpin_ = nullptr;
    QDoubleSpinBox* mosaicPreviewX0Step_ = nullptr;
    QSpinBox* mosaicPreviewX0Count_ = nullptr;
    QDoubleSpinBox* mosaicPreviewX90Start_ = nullptr;
    QDoubleSpinBox* mosaicPreviewX90Step_ = nullptr;
    QSpinBox* mosaicPreviewX90Count_ = nullptr;
    QDoubleSpinBox* mosaicPreviewZStart_ = nullptr;
    QDoubleSpinBox* mosaicPreviewZStep_ = nullptr;
    QSpinBox* mosaicPreviewZCount_ = nullptr;
    QLabel* mosaicPreviewPlanLabel_ = nullptr;
    QPushButton* mosaicPreviewStartButton_ = nullptr;
    QPushButton* mosaicFormalStartButton_ = nullptr;
    QSpinBox* mosaicFormalProjectionCount_ = nullptr;
    QDoubleSpinBox* mosaicFormalFlatMove_ = nullptr;
    QSpinBox* mosaicFormalFlatCount_ = nullptr;
    QComboBox* mosaicFormalScanMode_ = nullptr;
    QSpinBox* mosaicFormalFlatGap_ = nullptr;
    QSpinBox* mosaicFormalFlyFlatCount_ = nullptr;
    QString mosaicRoot_;
    QString interruptedMosaicManifest_;
    QString mosaicPendingAxis_;
    QString mosaicPendingLabel_;
    int mosaicPositionStage_ = 0;
    QVector<QPair<QString,qint64>> mosaicResumeChecks_;
    int mosaicGeneration_ = 0;
    bool mosaicRunning_ = false;
    bool mosaicPreviewMode_ = false;
    bool mosaicFormalMode_ = false;
    bool mosaicFormalTileReverse_ = false;
    int mosaicFormalIndex_ = 0;
    int mosaicFormalXIndex_ = 0;
    int mosaicFormalX90Index_ = 0;
    int mosaicFormalZIndex_ = 0;
    int mosaicFormalTotalTiles_ = 0;
    QJsonObject mosaicFormalRecord_;
    QJsonObject mosaicBeamReport_;
    QVector<QJsonObject> mosaicFormalTiles_;
    bool mosaicPreviewCapturePending_ = false;
    int mosaicPreviewFlatStage_ = 0; // Y out, capture, waiting, Y back, ready
    QString mosaicPreviewCapturePath_;
    int mosaicPreviewIndex_ = 0;
    int mosaicPreviewPhase_ = 0;
    int mosaicPreviewXIndex_ = 0;
    int mosaicPreviewZIndex_ = 0;
    int mosaicPreviewImageWidth_ = 0;
    int mosaicPreviewImageHeight_ = 0;
    double mosaicPreviewOriginX0_ = 0;
    double mosaicPreviewOriginX90_ = 0;
    double mosaicPreviewOriginZ_ = 0;
    QJsonObject mosaicPreviewRecord_;
    QVector<QJsonObject> mosaicPreviewTiles_;
    bool mosaicLaunchingTile_ = false;
    bool mosaicMoveAccepted_ = false;
    bool mosaicMoveActiveSeen_ = false;
    qint64 mosaicPendingTargetPulse_ = 0;
    bool mosaicVerifyingPosition_ = false;
    bool mosaicRestoreLive_ = false;
    AppConfig mosaicSnapshot_;
    ReconstructionController controller_;
    QThread cameraThread_;
    PvcamCameraWorker* cameraWorker_ = nullptr;
    QThread ctWriterThread_;
    CtTiffWriter* ctWriter_ = nullptr;
    ContinuousFrameRouter* ctContinuousRouter_ = nullptr;
    QThread ctReplayThread_;
    CtReplayAcquisitionWorker* ctReplayWorker_ = nullptr;
    QThread kohzuThread_;
    KohzuController* kohzuController_ = nullptr;
    bool motorConnected_ = false;
    bool motorArmed_ = false;
    QPushButton* motorConnectButton_ = nullptr;
    QPushButton* motorArmButton_ = nullptr;
    bool shuttingDown_ = false;
    bool ctRecoveryPending_ = false;
    bool ctRecoveryConfirmed_ = false;
    bool ctHardwareStopPending_ = false;
    bool applyingConfig_ = false;
    AppConfig sessionConfig_ = AppConfig::defaults();
    cv::Mat lastRawCameraFrame_;
    cv::Mat lastCameraSaveFrame_;
    cv::Mat lastCameraHoverFrame_;
    cv::Mat lastRawReconPreviewSlice_;
    PreviewWindow currentCameraPreviewWindow_;
    PreviewWindow currentReconPreviewWindow_;
    // Camera preview starts in per-frame auto-window mode.  A user drag on the
    // camera histogram locks the window until Live is closed and reopened.
    bool cameraPreviewAutoWindow_ = true;
    qint64 cameraPreviewFrameCount_ = 0;
    qint64 lastCameraPreviewRenderMs_ = 0;
    double cameraPreviewScaleX_ = 1.0;
    double cameraPreviewScaleY_ = 1.0;
    int pendingSingleSnapIndex_ = -1;
    bool cameraLiveRunning_ = false;
    bool cameraRestartLiveAfterStop_ = false;
    bool ctRestoreLiveAfterFinish_ = false;
    int liveRestoreGeneration_ = 0;
    bool cameraWarmOpenComplete_ = false;
    qint64 cameraWarmOpenCompletedMs_ = 0;
    bool reconStartDeferredForCameraWarmOpen_ = false;
    bool cameraSnapSaveInProgress_ = false;
    std::thread cameraSnapThread_;
    bool ctRunning_ = false;
    bool ctStopRequested_ = false;
    bool ctWaitingForFrame_ = false;
    bool ctWaitingForCaptureFinish_ = false;
    bool ctWaitingForMotor_ = false;
    bool ctPendingFrameIsFlat_ = false;
    CtFrameKind ctPendingFrameKind_ = CtFrameKind::Tomo;
    int ctPendingFrameBatchRemaining_ = 0;
    bool ctProjectionNeedsMove_ = false;
    bool ctReverseFirstProjectionPending_ = false;
    bool ctCorReferencePending_ = false;
    bool ctCorReferenceCaptured_ = false;
    bool ctYIsOutForFlat_ = false;
    bool ctFinalFlatDone_ = false;
    bool ctReplayRunning_ = false;
    QString ctPendingMotorAction_;
    int ctProjectionIndex_ = 0;
    int ctFlatIndex_ = 0;
    int actualCtImageWidth_ = 0;
    int actualCtImageHeight_ = 0;
    bool actualCtImageSizeKnown_ = false;
    int ctFlatFramesRemaining_ = 0;
    int ctFlatAfterProjectionCount_ = 0;
    int ctLastFlatAfterProjectionCount_ = -1;
    double ctCurrentAngleDeg_ = 0.0;
    QString ctManifestPath_;
    QVector<QString> ctReplayJobQueue_;
    QVector<QString> ctReplayTargetQueue_;
    QVector<QString> ctReplayOutputQueue_;
    // Reconstruction order is intentionally process-local. Each entry points
    // directly to a reconstruction.json inside its output directory; no
    // pending/running/done/failed queue mirror is used.
    QVector<QString> reconQueuePaths_;
    QString activeQueueJobPath_;
    QString activeQueueProjectionDir_;
    QString activeQueueOutputDir_;
    QString activeQueueStartedAt_;
    QString activeQueueFinishedStatusOverride_;
    QString activeQueueFinishedStageOverride_;
    QString activeQueueFinishedCodeOverride_;
    double activeQueueInitialCorShift_ = 0.0;
    double activeQueueAutoCorShift_ = 0.0;
    bool activeQueueHasAutoCorShift_ = false;
    QStringList recentLogLines_;
    CtAcquisitionSettings ctSettings_;
    QVector<CtFlatGroup> ctFlatGroups_;
    QVector<QJsonObject> ctFlyFrames_;
    QJsonObject ctCor180Frame_;
    QVector<QJsonObject> ctTimeSeriesFrames_;
    bool ctFlyScanRequested_ = false;
    bool ctFlyScanCapturing_ = false;
    bool ctFlyScanMoveDone_ = false;
    bool ctFlyRestartingPreparedAfterScan_ = false;
    bool ctTimeSeriesCapturing_ = false;
    bool ctContinuousStartPending_ = false;
    bool ctContinuousCaptureActive_ = false;
    QString ctContinuousIntervalStrategy_;
    QString ctContinuousIntervalFallbackReason_;
    QString ctPendingFinishErrorMessage_;
    int ctFlyFlatStage_ = 0;
    int ctFlyContinuousFramesReceived_ = 0;
    int ctFlyRawFramePlan_ = 0;
    double ctFlyDerivedScanTimeS_ = 0.0;
    double ctFlyDerivedFrameIntervalMs_ = 0.0;
    qint64 ctFlyScanStartedMs_ = 0;
    qint64 ctFlyScanFinishedMs_ = 0;
    qint64 ctAcquisitionStartedMs_ = 0;
    qint64 ctFirstFrameRequestedMs_ = 0;
    qint64 ctLastFrameEnqueuedMs_ = 0;
    qint64 ctWriterFinishRequestedMs_ = 0;
    qint64 ctPreparedStartedMs_ = 0;
    qint64 ctPreparedReadyMs_ = 0;
    qint64 ctCurrentFrameBatchStartedMs_ = 0;
    qint64 ctCurrentMotorMoveStartedMs_ = 0;
    qint64 ctPreparedSetupMs_ = 0;
    qint64 ctMotorMoveMs_ = 0;
    qint64 ctRMoveMs_ = 0;
    qint64 ctYMoveMs_ = 0;
    qint64 ctFrameCaptureMs_ = 0;
    qint64 ctFrameEnqueueMs_ = 0;
    qint64 ctWriterDrainMs_ = 0;
    qint64 ctCompletedMs_ = 0;
    int ctMotorMoveCount_ = 0;
    int ctRMoveCount_ = 0;
    int ctYMoveCount_ = 0;
    int ctFrameBatchCount_ = 0;
    int ctFrameSavedCount_ = 0;
    int ctContinuousFrameBaseCount_ = 0;
    qint64 ctWriterStartedMs_ = 0;
    qint64 ctWriterFrameBytes_ = 0;
    int ctWriterThreads_ = 0;
    int ctWriterQueueCapacity_ = 0;
    qint64 ctContinuousRawFrames_ = 0;
    qint64 ctContinuousDiscardedFrames_ = 0;
    qint64 ctContinuousDeviceDroppedFrames_ = 0;
    int ctFramePoolInUse_ = 0;
    int ctFramePoolPeak_ = 0;
    int ctPvcamRingEstimatedUnread_ = 0;
    int ctPvcamRingCapacity_ = 0;
    int ctPvcamRingPeakEstimatedUnread_ = 0;
    qint64 ctPvcamRingLastUiUpdateMs_ = 0;
    ContinuousTimingStats ctContinuousTimingStats_;
    int ctContinuousTimingDriftLevel_ = 0;
    int ctEstimatedTotalFrames_ = 0;
    double ctEstimatedTotalSeconds_ = 0.0;
    double ctFlyDerivedSpeedDegPerSec_ = 1.0;
    double ctFlyDerivedLeadAngleDeg_ = 3.0;
    double ctFlyFirstKeepDelayMs_ = 0.0;
    bool ctMotorSpeedTablesReady_ = false;
    int ctMotorSpeedSetupStage_ = 0;
    bool ctIdlePollingPausedForCt_ = false;
    bool timingCalibrationRunning_ = false;
    bool timingCalibrationValid_ = false;
    bool timingCalibrationFromCache_ = false;
    bool timingCalibrationPendingAfterLiveStop_ = false;
    bool timingRestoreLiveAfterFinish_ = false;
    QString timingInvalidReason_;
    PvcamTimingCalibrationSettings timingCalibrationSettings_;
    PvcamTimingCalibrationResult timingCalibrationResult_;
    TimingProfileCache timingProfileCache_;
    int ctFlyRawFrameStride_ = 1;
    int ctTimeSeriesRawFrameStride_ = 1;
    double ctTimeSeriesActualIntervalMs_ = 0.0;

    QLineEdit* watchDirEdit_ = nullptr;
    QLineEdit* saveDirEdit_ = nullptr;
    QComboBox* correctionModeCombo_ = nullptr;
    QComboBox* reconMethodCombo_ = nullptr;
    QLineEdit* tomoPrefixEdit_ = nullptr;
    QLineEdit* flatPrefixEdit_ = nullptr;
    QLineEdit* darkPrefixEdit_ = nullptr;
    QSpinBox* paddingSpin_ = nullptr;
    QComboBox* extCombo_ = nullptr;
    QLineEdit* file0Edit_ = nullptr;
    QLineEdit* file180Edit_ = nullptr;
    QSpinBox* volWSpin_ = nullptr;
    QSpinBox* volHSpin_ = nullptr;
    QSpinBox* totalAnglesSpin_ = nullptr;
    QCheckBox* corAutoCheck_ = nullptr;
    QDoubleSpinBox* corShiftSpin_ = nullptr;
    QDoubleSpinBox* angleOffsetSpin_ = nullptr;
    QCheckBox* phaseEnableCheck_ = nullptr;
    QDoubleSpinBox* energySpin_ = nullptr;
    QDoubleSpinBox* distanceSpin_ = nullptr;
    QDoubleSpinBox* pixelSpin_ = nullptr;
    QDoubleSpinBox* alphaSpin_ = nullptr;
    QCheckBox* stripeEnableCheck_ = nullptr;
    QSpinBox* stripeStrengthSpin_ = nullptr;
    QDoubleSpinBox* stripeSigmaSpin_ = nullptr;
    QSpinBox* taperSpin_ = nullptr;
    QSpinBox* flatGapSpin_ = nullptr;
    QSpinBox* flatNumSpin_ = nullptr;
    QComboBox* filterCombo_ = nullptr;
    QSpinBox* batchSpin_ = nullptr;
    QSpinBox* zChunkSpin_ = nullptr;
    QPushButton* autoZChunkButton_ = nullptr;
    QSpinBox* gpuSpin_ = nullptr;
    QSpinBox* zBlockSpin_ = nullptr;
    QComboBox* saveDepthCombo_ = nullptr;
    QComboBox* saveFormatCombo_ = nullptr;
    QSpinBox* tiffThreadsSpin_ = nullptr;
    QLineEdit* savePrefixEdit_ = nullptr;
    QListWidget* reconQueueList_ = nullptr;
    QPushButton* reconQueueUpButton_ = nullptr;
    QPushButton* reconQueueDownButton_ = nullptr;
    QPushButton* reconQueueRemoveButton_ = nullptr;
    QPushButton* reconQueueCurrentButton_ = nullptr;
    QPushButton* reconQueueImportButton_ = nullptr;
    QTimer* reconQueueRefreshTimer_ = nullptr;
    QTimer* reconQueuePollTimer_ = nullptr;

    QDoubleSpinBox* cameraExposureSpin_ = nullptr;
    QComboBox* cameraExposureUnitCombo_ = nullptr;
    QSpinBox* cameraRoiXSpin_ = nullptr;
    QSpinBox* cameraRoiYSpin_ = nullptr;
    QSpinBox* cameraRoiWidthSpin_ = nullptr;
    QSpinBox* cameraRoiHeightSpin_ = nullptr;
    QPushButton* cameraApplyRoiButton_ = nullptr;
    QPushButton* cameraResetRoiButton_ = nullptr;
    QLineEdit* cameraSnapPrefixEdit_ = nullptr;
    QSpinBox* cameraSnapPaddingSpin_ = nullptr;
    QSpinBox* cameraSnapIndexSpin_ = nullptr;
    QLineEdit* cameraSaveDirEdit_ = nullptr;
    QLabel* cameraStateLabel_ = nullptr;
    QLabel* cameraPixelLabel_ = nullptr;
    QPushButton* cameraSnapButton_ = nullptr;
    QPushButton* cameraLiveButton_ = nullptr;
    QDoubleSpinBox* ctBeginningAngleSpin_ = nullptr;
    QTabWidget* ctModeTabs_ = nullptr;
    QLineEdit* ctSavePathEdit_ = nullptr;
    QSpinBox* ctProjectionNumSpin_ = nullptr;
    QSpinBox* ctStepFlatGapSpin_ = nullptr;
    QDoubleSpinBox* ctStepFlatMoveSpin_ = nullptr;
    QSpinBox* ctStepFlatNumSpin_ = nullptr;
    QDoubleSpinBox* ctFlyFlatMoveSpin_ = nullptr;
    QSpinBox* ctFlyFlatNumSpin_ = nullptr;
    QDoubleSpinBox* ctFlyAllowedBlurSpin_ = nullptr;
    QDoubleSpinBox* ctFlyTotalAngleSpin_ = nullptr;
    QLabel* ctTimingStatusValueLabel_ = nullptr;
    QLabel* ctTimingSourceValueLabel_ = nullptr;
    QLabel* ctTimingExposureValueLabel_ = nullptr;
    QLabel* ctTimingRoiValueLabel_ = nullptr;
    QLabel* ctTimingReadoutValueLabel_ = nullptr;
    QLabel* ctTimingSamplesValueLabel_ = nullptr;
    QLabel* ctTimingPeriodValueLabel_ = nullptr;
    QLabel* ctTimingRateValueLabel_ = nullptr;
    QLabel* ctTimingMaxDeviationValueLabel_ = nullptr;
    QLabel* ctTimingRangeValueLabel_ = nullptr;
    QLabel* ctTimingDriftValueLabel_ = nullptr;
    QLabel* ctTimingFitResidualValueLabel_ = nullptr;
    QLabel* ctTimingExposureRangeValueLabel_ = nullptr;
    QLabel* ctTimingFramesValueLabel_ = nullptr;
    QLabel* ctTimingDroppedValueLabel_ = nullptr;
    QPushButton* ctTimingCalibrateButton_ = nullptr;
    QLabel* ctFlyRadiusLabel_ = nullptr;
    QLabel* ctFlySpeedLabel_ = nullptr;
    QLabel* ctFlyLeadAngleLabel_ = nullptr;
    QLabel* ctFlyScanTimeLabel_ = nullptr;
    QLabel* ctFlyFrameIntervalLabel_ = nullptr;
    QLabel* ctFlyRawStrideLabel_ = nullptr;
    QLabel* ctFlyValidationLabel_ = nullptr;
    QSpinBox* ctTimeSeriesRawFrameStrideSpin_ = nullptr;
    QLabel* ctTimeSeriesActualIntervalLabel_ = nullptr;
    QLabel* ctTimeSeriesActualRateLabel_ = nullptr;
    QLabel* ctTimeSeriesDurationLabel_ = nullptr;
    QLabel* ctTimeSeriesDataSizeLabel_ = nullptr;
    QLabel* ctTimeSeriesValidationLabel_ = nullptr;
    QSpinBox* ctTiffThreadsSpin_ = nullptr;
    QLabel* ctStatusLabel_ = nullptr;
    QLabel* ctTimingLabel_ = nullptr;
    QProgressBar* ctProgressBar_ = nullptr;
    QLabel* ctWriterLabel_ = nullptr;
    QLabel* ctPvcamRingLabel_ = nullptr;
    QLabel* ctBufferLabel_ = nullptr;
    QLabel* ctFrameTimingLabel_ = nullptr;
    QPushButton* ctStartButton_ = nullptr;
    QPushButton* ctStopButton_ = nullptr;

    ZoomPanImageView* cameraPreviewView_ = nullptr;
    ZoomPanImageView* reconPreviewView_ = nullptr;
    int displayedProjectionPhase_ = -1; // -1 for CT, 0/1 for the two coverage maps
    QLabel* reconPixelLabel_ = nullptr;
    ContrastHistogramWidget* cameraHistogramWidget_ = nullptr;
    ContrastHistogramWidget* reconHistogramWidget_ = nullptr;
    bool cameraPreviewFitInitialized_ = false;
    bool reconPreviewFitInitialized_ = false;
    QTextEdit* logEdit_ = nullptr;
    QProgressBar* progressBar_ = nullptr;
    QPushButton* startButton_ = nullptr;
    QPushButton* stopButton_ = nullptr;
    QPushButton* saveButton_ = nullptr;

    struct MotorAxisUi
    {
        QString name;
        int axis = 0;
        double pulsePerUnit = 1.0;
        QString unit;
        double currentValue = 0.0;
        bool hasPosition = false;
        bool profileOk = false;
        double softMin = 0.0;
        double softMax = 0.0;
        QLabel* nameLabel = nullptr;
        QLabel* positionLabel = nullptr;
        QLabel* statusLabel = nullptr;
        QLabel* unitLabel = nullptr;
        QWidget* relativeWidget = nullptr;
        QPushButton* relativeMinusButton = nullptr;
        QDoubleSpinBox* relativeSpin = nullptr;
        QPushButton* relativePlusButton = nullptr;
        QDoubleSpinBox* absoluteSpin = nullptr;
        QPushButton* goButton = nullptr;
        QLabel* speedUnitLabel = nullptr;
        QWidget* speedWidget = nullptr;
        QDoubleSpinBox* baseSpeedSpin = nullptr;
        QDoubleSpinBox* speedSpin = nullptr;
        QDoubleSpinBox* accelSpin = nullptr;
        bool active = false;
    };

    QLineEdit* motorHostEdit_ = nullptr;
    QSpinBox* motorPortSpin_ = nullptr;
    QLabel* motorConnectionLabel_ = nullptr;
    QWidget* motorMotionHeader_ = nullptr;
    QWidget* motorSpeedHeader_ = nullptr;
    QPushButton* motorModeButton_ = nullptr;
    QPushButton* motorStopAllButton_ = nullptr;
    QPushButton* s5MotorModeButton_ = nullptr;
    QPushButton* s5MotorStopAllButton_ = nullptr;
    QWidget* s7MotorMotionHeader_ = nullptr;
    QWidget* s7MotorSpeedHeader_ = nullptr;
    QPushButton* s7MotorModeButton_ = nullptr;
    QPushButton* s7MotorStopAllButton_ = nullptr;
    QWidget* s5MotorMotionHeader_ = nullptr;
    QWidget* s5MotorSpeedHeader_ = nullptr;
    QGroupBox* s7AxisGroup_ = nullptr;
    QGroupBox* s5AxisGroup_ = nullptr;
    QPushButton* motorS7BankButton_ = nullptr;
    QPushButton* motorS5BankButton_ = nullptr;
    QString activeMotorBank_ = QStringLiteral("S7");
    QSet<QString> activeMotorAxisKeys_;
    bool motorSpeedMode_ = false;
    int ctSmokeAutostartAttempts_ = 0;
    bool ctSmokeParametersApplied_ = false;
    bool ctSmokeWaitingForTiming_ = false;
    bool ctSmokeAcquisitionStarted_ = false;
    int ctSmokeTargetTab_ = -1;
    QTimer* ctProgressTimer_ = nullptr;
    QMap<QString, MotorAxisUi> motorAxes_;
    QMap<int, QString> motorAxisNamesByNumber_;
};

} // namespace ct
