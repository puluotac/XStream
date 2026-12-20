#pragma once
#include "core/acq/CtAcquisitionTypes.h"
#include <array>
#include <atomic>
#include <condition_variable>
#include <deque>
#include <functional>
#include <mutex>
#include <thread>

namespace ct
{
// Pure raw-image test. Never use an autocontrasted preview as a beam monitor.
struct BeamScan {
    QString directory;
    int count=0;
    bool reverse=false;
    double startAngle=0;
    double previousFlat=0;
};

class BeamQuality
{
public:
    explicit BeamQuality(BeamScan scan): scan_(std::move(scan)) {}
    enum class Alert { None, Suspect, Stop };
    Alert observe(const cv::Mat &raw,const QString &fileName,qint64 timestampMs=0,
                  qint64 rawIndex=-1,qint64 deviceNumber=-1);
    QJsonObject report() const;
    static QString describe(const QJsonObject &report);
private:
    struct Stats {
        std::array<int,16> regions{};
        int low=0,high=0,bright=0;
    };
    static Stats sample(const cv::Mat &image);
    BeamScan scan_;
    std::deque<Stats> flats_,projections_;
    int checked_=0,tomos_=0,flatCount_=0,refs_=0,consecutive_=0,suspects_=0;
    bool confirmed_=false;
    QJsonObject darkStart_,trigger_;
    QJsonArray ranges_;
};

// One ordered reader observes the same immutable leased frames as the TIFF
// workers. No image copy, disk read or histogram runs on the PVCAM thread.
class BeamMonitor
{
public:
    using Notify=std::function<void(const QString &,const QString &,bool)>;
    BeamMonitor(BeamScan scan,Notify notify);
    ~BeamMonitor();
    void submit(const CtFrameSaveItem &item);
    QJsonObject finish();
private:
    void run();
    void save(const QJsonObject &result);
    QString dir_;
    BeamQuality detector_;
    Notify notify_;
    std::mutex mutex_;
    std::condition_variable changed_;
    std::deque<CtFrameSaveItem> queue_;
    bool closing_=false;
    std::atomic_bool overflow_{false};
    QString error_;
    std::thread worker_;
};

// Replay a historical single-tile acquisition in exposure order, regardless
// of the ascending on-disk numbering of a reverse sweep. Read-only.
QJsonObject inspectSavedBeam(const QString &dir,const QJsonObject &scan,
                             const std::atomic_bool &cancel);
} // namespace ct
