#include "core/acq/BeamQuality.h"
#include "core/io/ImageFileIo.h"
#include <QDateTime>
#include <QDir>
#include <QFileInfo>
#include <QSaveFile>
#include <QJsonDocument>
#include <algorithm>
#include <stdexcept>
#include <vector>

namespace ct
{
namespace {
int quantile(std::vector<int> &data,double fraction)
{
    const auto at=data.begin()+size_t((data.size()-1)*fraction);
    std::nth_element(data.begin(),at,data.end());
    return *at;
}
QString numbered(const char *prefix,int n)
{
    return QString("%1_%2.tif").arg(prefix).arg(n,7,10,QLatin1Char('0'));
}
}

BeamQuality::Stats BeamQuality::sample(const cv::Mat &raw)
{
    if (raw.empty() || raw.type()!=CV_16UC1 || raw.cols<4 || raw.rows<4)
        throw std::runtime_error("Beam check requires a raw 16-bit image.");
    Stats s;
    std::vector<int> values,cell;
    values.reserve(16384);
    cell.reserve(1024);
    // Stratified sampling, at most 128 x 128 actual detector pixels.
    for (int j=0;j<4;++j) for (int i=0;i<4;++i) {
        const int x0=i*raw.cols/4,y0=j*raw.rows/4;
        const int w=(i+1)*raw.cols/4-x0,h=(j+1)*raw.rows/4-y0;
        const int nx=std::min(w,32),ny=std::min(h,32);
        cell.clear();
        for (int y=0;y<ny;++y) {
            const auto *line=raw.ptr<quint16>(y0+(2*y+1)*h/(2*ny));
            for (int x=0;x<nx;++x) cell.push_back(line[x0+(2*x+1)*w/(2*nx)]);
        }
        values.insert(values.end(),cell.begin(),cell.end());
        s.regions[4*j+i]=quantile(cell,.95);
    }
    s.low=quantile(values,.05);
    s.high=quantile(values,.95);
    s.bright=quantile(values,.99);
    return s;
}

BeamQuality::Alert BeamQuality::observe(const cv::Mat &raw,const QString &file,
                                        qint64 time,qint64 rawIndex,qint64 deviceNumber)
{
    const auto s=sample(raw);
    const bool flat=file.startsWith("Flat_");
    const bool ref=file=="alignment180.tif";
    const int number=ref ? 0 : QFileInfo(file).completeBaseName().section('_',-1).toInt();
    if ((!flat && !ref && !file.startsWith("Tomo_")) || (!ref && number<1) ||
        (!flat && !ref && number>scan_.count)) throw std::runtime_error("Unknown beam frame address.");
    ++checked_;
    if (flat) ++flatCount_;
    else if (ref) ++refs_;
    else ++tomos_;
    // Never compare the ordinary drop from a flat to a dense sample as if
    // both were projections. Only compare like with like for abrupt changes.
    auto &history=flat ? flats_ : projections_;
    const Stats *last=history.empty() ? nullptr : &history.back();
    const double baseline=last ? last->bright : flat ? scan_.previousFlat : 0.;
    const double flatLevel=flats_.empty() ? scan_.previousFlat : flats_.back().bright;
    int collapsed=0;
    for (int k=0;k<16;++k) {
        const double before=last ? last->regions[k] : baseline;
        if (before>0 && s.regions[k]<=.35*before) ++collapsed;
    }
    const double ratio=baseline>0 ? s.bright/baseline : 1.;
    const bool narrow=s.bright-s.low<=std::max(160.,.30*s.bright);
    const bool low=s.bright<=1024 && narrow;
    const bool sudden=ratio<.35 && collapsed>=14;
    const bool noReference=!last && (!flat || scan_.previousFlat<=0);
    const bool dark=s.bright<=16 || (sudden && (low || (ratio<.15 && narrow))) ||
                    (low && noReference && (flat || flatLevel==0 || s.bright<.10*flatLevel));
    const bool suspect=dark || sudden || (low && consecutive_>0);
    const int previous=consecutive_;
    consecutive_=dark ? consecutive_+1 : 0;
    if (!suspect) {
        history.push_back(s);
        if (history.size()>8) history.pop_front();
        return Alert::None;
    }
    // Keep the last good reference through a blackout. A single suspicious
    // projection is never silently accepted, even when light returns at once.
    ++suspects_;
    const bool stopNow=!confirmed_ && consecutive_>=3;
    if (stopNow) confirmed_=true;
    QJsonObject point{{"FILE",file},{"SEQUENCE",checked_},{"P05",s.low},{"P95",s.high},
                      {"P99",s.bright},{"REFERENCE_P99",baseline},{"COLLAPSED_REGIONS",collapsed}};
    if (time>0) point["UTC_MS"]=time;
    if (rawIndex>=0) point["RAW_FRAME"]=rawIndex;
    if (deviceNumber>=0) point["DEVICE_FRAME"]=deviceNumber;
    if (!flat) {
        point["ANGLE_DEG"]=scan_.startAngle+(ref ? 180. : 180.*(number-1)/std::max(1,scan_.count));
        if (!ref) point["PROJECTION_IN_TIME_ORDER"]=tomos_;
    }
    const QString kind=flat ? "flat" : ref ? "reference" : "projection";
    if (consecutive_==1 && !confirmed_) darkStart_=point;
    if (stopNow) trigger_=point;
    auto span=ranges_.isEmpty() ? QJsonObject{} : ranges_.last().toObject();
    const bool extend=span["KIND"]==kind && span["LAST"].toObject()["SEQUENCE"].toInt()==checked_-1;
    if (!extend) span={{"KIND",kind},{"FIRST",point}};
    span["LAST"]=point;
    if (consecutive_>=3) span["PROBABLE_LOSS"]=true;
    if (extend) ranges_.replace(ranges_.size()-1,span);
    else ranges_.append(span);
    if (stopNow) return Alert::Stop;
    return !extend || (previous==0 && dark) ? Alert::Suspect : Alert::None;
}

QJsonObject BeamQuality::report() const
{
    QJsonObject result{{"TYPE","MOSAIC_BEAM_QUALITY"},{"VERSION",1},{"SOURCE","raw16"},
            {"STATUS",confirmed_ ? "PROBABLE_LOSS" : suspects_ ? "REVIEW" : checked_ ? "OK" : "EMPTY"},
            {"CHECKED",checked_},{"PROJECTIONS",tomos_},{"FLATS",flatCount_},{"REFERENCES",refs_},
            {"PREVIOUS_FLAT_P99",scan_.previousFlat},
            {"FLAT_P99",flats_.empty() ? 0 : flats_.back().bright},{"REVERSE",scan_.reverse},
            {"SUSPECT_COUNT",suspects_},{"RANGES",ranges_}};
    if (confirmed_) {
        result["LOSS_START"]=darkStart_;
        result["STOP_TRIGGER"]=trigger_;
    }
    return result;
}

QString BeamQuality::describe(const QJsonObject &report)
{
    const auto ranges=report["RANGES"].toArray();
    const auto first=report.contains("LOSS_START") ? report["LOSS_START"].toObject() :
        ranges.isEmpty() ? QJsonObject{} : ranges.first().toObject()["FIRST"].toObject();
    return QString("Beam check %1: %2 suspect frame(s), %3 %4%5%6")
        .arg(report["STATUS"].toString()).arg(report["SUSPECT_COUNT"].toInt())
        .arg(report.contains("LOSS_START") ? "loss begins" : "first")
        .arg(first["FILE"].toString("-"))
        .arg(first.contains("ANGLE_DEG") ? QString(" at %1 deg").arg(first["ANGLE_DEG"].toDouble(),0,'f',4) : "")
        .arg(report.contains("ERROR") ? " "+report["ERROR"].toString() : "");
}

BeamMonitor::BeamMonitor(BeamScan scan,Notify notify):
    dir_(scan.directory),detector_(std::move(scan)),notify_(std::move(notify)),worker_([this]{run();}) {}
BeamMonitor::~BeamMonitor() { if (worker_.joinable()) finish(); }

void BeamMonitor::submit(const CtFrameSaveItem &item)
{
    std::lock_guard lock(mutex_);
    if (closing_ || overflow_) return;
    if (queue_.size()>=8) overflow_=true;
    else queue_.push_back(item);
    changed_.notify_one();
}

void BeamMonitor::save(const QJsonObject &result)
{
    QSaveFile f(QDir(dir_).filePath("beam_quality.json"));
    const auto bytes=QJsonDocument(result).toJson();
    if (!f.open(QIODevice::WriteOnly) || f.write(bytes)!=bytes.size() || !f.commit())
        throw std::runtime_error("Cannot commit beam_quality.json");
}

void BeamMonitor::run()
{
    try {
        for (;;) {
            CtFrameSaveItem item;
            {
                std::unique_lock lock(mutex_);
                changed_.wait(lock,[&]{return closing_ || overflow_ || !queue_.empty();});
                if (overflow_) throw std::runtime_error("Beam inspection backlog exceeded eight frames.");
                if (queue_.empty()) return;
                item=std::move(queue_.front());
                queue_.pop_front();
            }
            cv::Mat image;
            if (item.bufferLease && item.bufferLease->data() && item.width>0 && item.height>0 && item.strideBytes>0)
                image=cv::Mat(item.height,item.width,item.cvType,item.bufferLease->data(),size_t(item.strideBytes));
            else if (item.ownedImage) image=*item.ownedImage;
            auto alert=detector_.observe(image,QFileInfo(item.filePath).fileName(),item.captureTimeMs,
                                         item.rawIndex,item.deviceNumber);
            if (alert!=BeamQuality::Alert::None) {
                const auto result=detector_.report();
                notify_(dir_,BeamQuality::describe(result),alert==BeamQuality::Alert::Stop);
                save(result);
            }
        }
    } catch (const std::exception &e) {
        error_=QString::fromUtf8(e.what());
        notify_(dir_,"Beam inspection failed: "+error_,true);
    }
}

QJsonObject BeamMonitor::finish()
{
    {
        std::lock_guard lock(mutex_);
        closing_=true;
        changed_.notify_one();
    }
    if (worker_.joinable()) worker_.join();
    auto result=detector_.report();
    if (!error_.isEmpty()) {result["STATUS"]="CHECK_FAILED"; result["ERROR"]=error_;}
    try { save(result); }
    catch (const std::exception &e) {
        result["STATUS"]="CHECK_FAILED";
        result["ERROR"]=QString::fromUtf8(e.what());
    }
    return result;
}

QJsonObject inspectSavedBeam(const QString &dir,const QJsonObject &scan,const std::atomic_bool &cancel)
{
    const auto acq=scan["ACQUISITION"].toObject();
    const int n=acq["PROJECTION_COUNT"].toInt();
    const bool reverse=acq["SCAN_DIRECTION"]=="reverse";
    const int flats=acq["FLAT_NUM"].toInt(),gap=acq["FLAT_GAP"].toInt();
    if (n<=0 || n>1000000 || flats<0 || flats>10000 || gap<0)
        throw std::runtime_error("Invalid projection or flat plan.");
    BeamQuality detector({dir,n,reverse,acq["BEGINNING_ANGLE_DEG"].toDouble(),
                          scan["BEAM_QUALITY"].toObject()["PREVIOUS_FLAT_P99"].toDouble()});
    const cv::Size size(acq["IMAGE_WIDTH"].toInt(),acq["IMAGE_HEIGHT"].toInt());
    cv::Mat buffer;
    const auto read=[&](const QString &file) {
        if (cancel.load()) throw std::runtime_error("Beam audit cancelled.");
        const auto path=QDir(dir).filePath(file);
        buffer=readRaw16Tiff(path,std::move(buffer));
        if (buffer.size()!=size) throw std::runtime_error(("Invalid raw projection: "+path).toStdString());
        detector.observe(buffer,file);
    };
    int index=0;
    const auto group=[&] { for (int i=0;i<flats;++i) read(numbered("Flat",++index)); };
    // The stepper takes the reverse endpoint before its first Y excursion.
    // In a fly scan the same endpoint is the first kept in-stream frame.
    const bool referenceBeforeFlat=reverse && acq["MODE"]=="StepAndShoot";
    if (referenceBeforeFlat) read("alignment180.tif");
    group();
    if (reverse && !referenceBeforeFlat) read("alignment180.tif");
    for (int i=0;i<n;++i) {
        if (i && gap>0 && i%gap==0) group();
        read(numbered("Tomo",reverse ? n-i : i+1));
    }
    if (!reverse) read("alignment180.tif");
    group();
    return detector.report();
}
} // namespace ct
