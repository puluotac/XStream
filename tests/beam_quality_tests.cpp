#include "core/acq/BeamQuality.h"
#include "core/acq/ContinuousFrameRouter.h"
#include "core/io/ImageFileIo.h"
#include <QCoreApplication>
#include <QTemporaryDir>
#include <QFile>
#include <QDir>
#include <QElapsedTimer>
#include <QJsonDocument>
#include <chrono>
#include <cmath>
#include <thread>
#include <iostream>

using namespace ct;
static void check(bool ok,const char *reason) { if (!ok) throw std::runtime_error(reason); }

static void classify()
{
    cv::Mat normal(256,256,CV_16U,cv::Scalar(9100));
    cv::Mat shadow(256,256,CV_16U,cv::Scalar(500));
    cv::randn(shadow,500,18);
    shadow.at<quint16>(3,3)=65535;
    BeamQuality detector({"",1080,false,12.5});
    detector.observe(normal*3,"Flat_0000001.tif");
    for (int i=0;i<500;++i)
        detector.observe(normal*(1.-.946*i/500.),QString("Tomo_%1.tif").arg(i+1));
    check(detector.report()["STATUS"]=="OK","Gradual dense sample rejected");
    detector.observe(normal,"Tomo_501.tif");
    auto partial=normal.clone();
    partial.colRange(0,160).setTo(500);
    detector.observe(partial,"Tomo_502.tif");
    check(detector.report()["STATUS"]=="OK","Local shadow triggered beam interlock");
    detector.observe(normal,"Tomo_503.tif");
    check(detector.observe(shadow,"Tomo_504.tif")==BeamQuality::Alert::Suspect,"No single frame warning");
    detector.observe(normal,"Tomo_505.tif");
    check(detector.report()["STATUS"]=="REVIEW","Single black frame silently accepted");
    detector.observe(shadow,"Tomo_506.tif");
    detector.observe(shadow,"Tomo_507.tif");
    check(detector.observe(shadow,"Tomo_508.tif")==BeamQuality::Alert::Stop,"Failed to stop");
    auto q=detector.report();
    check(q["RANGES"].toArray().size()==2 && q["SUSPECT_COUNT"].toInt()==4,"Lost anomaly ranges");
    check(q["LOSS_START"].toObject()["FILE"]=="Tomo_506.tif" &&
          q["STOP_TRIGGER"].toObject()["FILE"]=="Tomo_508.tif","Earlier isolated suspect displaced loss onset");
    BeamQuality flat({"",8});
    flat.observe(shadow,"Flat_0000001.tif");
    check(flat.report()["STATUS"]=="REVIEW","Dark starting flat accepted");
    BeamQuality ref({"",8});
    ref.observe(normal,"Tomo_0000001.tif");
    ref.observe(shadow,"alignment180.tif");
    check(ref.report()["STATUS"]=="REVIEW","Dark COR reference accepted");
    BeamQuality throughput({"",500});
    cv::Mat large(3200,3200,CV_16U);
    cv::randu(large,6000,18000);
    QElapsedTimer timer;
    timer.start();
    for (int k=1;k<=500;++k)
        throughput.observe(large,QString("Tomo_%1.tif").arg(k));
    std::cout << "3200 x 3200 raw16: " << timer.elapsed()/500. << " ms/frame (sampling only)\n";
}

static void routing(bool reverse)
{
    QTemporaryDir tmp;
    check(tmp.isValid(),"Temporary directory");
    CtTiffWriter writer;
    QJsonObject quality;
    int stops=0;
    QObject::connect(&writer,&CtTiffWriter::beamAlert,[&](auto,auto,bool stop){stops+=stop;});
    QObject::connect(&writer,&CtTiffWriter::beamFinished,[&](auto,QJsonObject q){quality=q;});
    writer.configure(2,32);
    writer.startMonitored({tmp.path(),8,reverse,12.});
    ContinuousFrameRouter router;
    ContinuousFrameRouteSettings s;
    s.savePath=tmp.path(); s.projectionCount=8; s.reverseAngle=reverse;
    s.padding=7; s.extension="tif"; s.flyScan=true; s.previewEnabled=false;
    s.autoCor=true; s.alignment180Path=tmp.filePath("alignment180.tif");
    router.configure(s,&writer); router.start();
    for (int k=0;k<=8;++k) {
        CameraFrame frame;
        frame.logicalIndex=k;
        frame.frameIndex=1000+k*3;
        frame.deviceFrameNumber=2000+k*3;
        const int time=k-int(reverse);
        frame.image=cv::Mat(64,64,CV_16U,cv::Scalar(time>=2 && time<=4 ? 500 : 8000));
        check(router.submitContinuousFrame(frame,nullptr),"Submit fly frame");
        QThread::msleep(2);
    }
    router.continuousCaptureFinished(true,"test");
    writer.finish();
    check(quality["STATUS"]=="PROBABLE_LOSS" && stops==1,"Missing or duplicate controlled stop");
    const auto first=quality["RANGES"].toArray().first().toObject()["FIRST"].toObject();
    check(first["FILE"]==(reverse?"Tomo_0000006.tif":"Tomo_0000003.tif") &&
          first["PROJECTION_IN_TIME_ORDER"].toInt()==3 && first["RAW_FRAME"].toInt()==(reverse ? 1009 : 1006),
          "Incorrect chronological frame vs file numbering");
    const QJsonObject scan{{"ACQUISITION",QJsonObject{{"PROJECTION_COUNT",8},
        {"IMAGE_WIDTH",64},{"IMAGE_HEIGHT",64},{"SCAN_DIRECTION",reverse ? "reverse" : "forward"}}}};
    std::atomic_bool cancel{false};
    const auto audit=inspectSavedBeam(tmp.path(),scan,cancel);
    check(audit["STATUS"]=="PROBABLE_LOSS" && audit["SUSPECT_COUNT"]==3 &&
        audit["RANGES"].toArray().first().toObject()["FIRST"].toObject()["FILE"]==first["FILE"],
        "Offline inspection disagrees with live inspection");
    check(validNativeTiff(s.alignment180Path,{64,64},CV_16U) &&
          !validNativeTiff(s.alignment180Path,{64,64},CV_32F),"TIFF type validation");
    cancel=true;
    bool stopped=false;
    try {inspectSavedBeam(tmp.path(),scan,cancel);} catch(...) {stopped=true;}
    check(stopped,"Audit ignored cancellation");
}
// A read-only replay of one real tile through the leased-buffer monitor.
// Injected dark noise exists only in RAM. No writer has access to the source.
static void inject(const QString &source)
{
    QFile file(QDir(source).filePath("scan_manifest.json"));
    check(file.open(QIODevice::ReadOnly),"Missing scan_manifest.json");
    const auto scan=QJsonDocument::fromJson(file.readAll()).object();
    const auto acq=scan["ACQUISITION"].toObject();
    const int n=acq["PROJECTION_COUNT"].toInt(),w=acq["IMAGE_WIDTH"].toInt(),h=acq["IMAGE_HEIGHT"].toInt();
    check(n>=32 && w>0 && h>0 && scan["COMPLETED"].toBool(),"Use a complete CT of at least 32 frames");
    const double start=acq["BEGINNING_ANGLE_DEG"].toDouble();
    const bool reverse=acq["SCAN_DIRECTION"]=="reverse";
    QTemporaryDir tmp;
    check(tmp.isValid(),"Temporary directory");
    int stops=0;
    FrameBufferPool pool;
    check(pool.configure(qsizetype(w)*h*2,12,true),"Frame pool allocation failed");
    BeamMonitor monitor({tmp.path(),n,reverse,start},[&](auto,auto,bool stop){stops+=stop;});
    cv::Mat noise(h,w,CV_16U);
    cv::randn(noise,500,18);
    const auto name=[&](int i) {
        return QString("Tomo_%1.tif").arg(reverse ? n-i : i+1,7,10,QLatin1Char('0'));
    };
    const auto begin=std::chrono::steady_clock::now();
    for (int i=0;i<n;++i) {
        const auto due=std::chrono::steady_clock::now()+std::chrono::milliseconds(12);
        CtFrameSaveItem item;
        item.bufferLease=pool.tryAcquire();
        check(bool(item.bufferLease),"Monitor did not release a frame buffer");
        item.width=w; item.height=h; item.strideBytes=2*w; item.cvType=CV_16U;
        item.filePath=QDir(source).filePath(name(i));
        item.rawIndex=i;
        cv::Mat image(h,w,CV_16U,item.bufferLease->data());
        image=readRaw16Tiff(item.filePath,std::move(image));
        check(!image.empty() && image.data==item.bufferLease->data(),"Unexpected real image format");
        if (i==n/2 || (i>=n-7 && i<n-4)) noise.copyTo(image);
        item.captureTimeMs=QDateTime::currentMSecsSinceEpoch();
        monitor.submit(item);
        std::this_thread::sleep_until(due);
    }
    const auto q=monitor.finish();
    const auto onset=q["LOSS_START"].toObject();
    const double expectedAngle=start+180.*(reverse ? 6 : n-7)/n;
    check(q["STATUS"]=="PROBABLE_LOSS" && q["SUSPECT_COUNT"]==4 && q["PROJECTIONS"]==n &&
          stops==1 && q["RANGES"].toArray().size()==2 &&
          q["RANGES"].toArray().first().toObject()["FIRST"].toObject()["FILE"]==name(n/2) &&
          onset["FILE"]==name(n-7) && onset["RAW_FRAME"]==n-7 &&
          std::abs(onset["ANGLE_DEG"].toDouble()-expectedAngle)<1.e-6 &&
          q["STOP_TRIGGER"].toObject()["FILE"]==name(n-5) && pool.stats().inUse==0,
          "Unexpected real-data detection, stop count, angle or outstanding lease");
    std::cout << QDir(source).dirName().toStdString() << "  " << w << "x" << h
              << ", elapsed=" << std::chrono::duration<double>(std::chrono::steady_clock::now()-begin).count()
              << " s, peak leases=" << pool.stats().peakInUse << " "
              << QJsonDocument(q).toJson(QJsonDocument::Compact).toStdString()<<std::endl;
}

int main(int argc,char **argv)
{
    QCoreApplication app(argc,argv);
    try {
        if (argc>2 && app.arguments().at(1)=="--inject") {
            for (const auto &path:app.arguments().mid(2)) inject(path);
        } else if (argc>1) {
            for (const auto &path:app.arguments().mid(1)) {
                QFile f(QDir(path).filePath("scan_manifest.json"));
                check(f.open(QIODevice::ReadOnly),"Missing scan_manifest.json");
                auto result=inspectSavedBeam(path,QJsonDocument::fromJson(f.readAll()).object(),std::atomic_bool(false));
                std::cout<<QDir(path).dirName().toStdString()<<" "<<QJsonDocument(result).toJson(QJsonDocument::Compact).toStdString()<<std::endl;
            }
        } else {classify();routing(false);routing(true);}
        return 0;
    } catch (const std::exception &e) {std::cerr<<e.what()<<'\n'; return 1;}
}
