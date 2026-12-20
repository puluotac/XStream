#include "core/stitch/MosaicRecovery.h"
#include "core/common/SliceGeometry.h"
#include "core/io/ImageFileIo.h"
#include <QCoreApplication>
#include <QTemporaryDir>
#include <QDir>
#include <QFile>
#include <QJsonDocument>
#include <QLockFile>
#include <cuda_runtime.h>
#include <cmath>
#include <iostream>

using namespace ct;
using namespace ct::recovery;
namespace {
void require(bool ok,const char *reason)
{
    if (!ok) throw std::runtime_error(reason);
}
template<class Fn>
void requireRefusal(Fn fn,const char *reason)
{
    try { fn(); }
    catch (const std::runtime_error &) { return; }
    throw std::runtime_error(reason);
}

QJsonObject plan(int nx,int ny,int nz,bool fly)
{
    auto cfg=AppConfig::defaults();
    cfg.cameraUi.roiWidth=256;
    cfg.cameraUi.roiHeight=64;
    cfg.cameraUi.roiX=128;
    cfg.cameraUi.roiY=256;
    cfg.cameraUi.exposureValue=200;
    cfg.geometry.totalAngles=64;
    cfg.geometry.volW=256;
    cfg.geometry.volH=64;
    cfg.geometry.angleOffsetDeg=12;
    cfg.geometry.corAuto=true;
    cfg.geometry.corShift=0;
    cfg.phase.pixelSizeUm=.65f;
    cfg.phase.alphaRatio=37;
    cfg.phase.energyKev=18.54f;
    cfg.phase.distanceM=.05f;
    cfg.phase.enable=false;
    cfg.io.filePrefix="Slice";
    cfg.io.reconMethod=ReconMethod::OfflineFBP;
    cfg.io.saveDepth=SaveDepth::Bit32;
    cfg.io.saveFormat="tiff";
    cfg.io.correctionMode=CorrectionMode::Flat;
    cfg.io.tiffThreads=2;
    cfg.stripe.enable=false;
    cfg.preprocess.edgeExtendPx=256;
    cfg.preprocess.taperWidth=0;
    cfg.preprocess.flatNum=1;
    cfg.preprocess.flatGap=0;
    cfg.compute.batchSize=8;
    cfg.compute.zChunkSize=16;
    auto job=reconstructionJobSettings(cfg);
    cfg.mosaic.pixelUm=.65;
    QJsonObject m{{"TYPE","CT_STREAM_MOSAIC"},{"SOFTWARE_VERSION","test"},
        {"CONFIG",cfg.mosaic.toJson()},{"IMAGE_WIDTH",256},{"IMAGE_HEIGHT",64},{"PROJECTION_COUNT",64},
        {"BEGINNING_ANGLE_DEG",12},{"FLAT_MOVE_UM",1500},{"FLAT_COUNT",1},{"FLAT_GAP",0},
        {"SCAN_MODE",fly?"FlyScan":"StepAndShoot"},{"X0_COUNT",nx},{"X90_COUNT",ny},{"Z_COUNT",nz},
        {"ORIGIN_CONTROLLER_UM",QJsonArray{0,0,0}},{"X0_START_UM",0},{"X90_START_UM",0},{"Z_START_UM",0},
        {"X0_STEP_UM",-88.4},{"X90_STEP_UM",-88.4},{"Z_STEP_UM",26},{"COMPLETED",true},
        {"AUTO_RECONSTRUCTION",true}};
    freeze(m,cfg,job,219.25,fly ? 202. : 0.,1);
    return m;
}

QJsonObject tile(const QString &root,const QJsonObject &m,const Tile &t)
{
    const int dx=-136*t.cell.ix,dy=-136*t.cell.iy;
    QDir dir(newTake(root,t.cell.number));
    QJsonObject r{{"DIRECTORY",dir.dirName()},{"INDEX",t.cell.number},{"IX",t.cell.ix},{"IY",t.cell.iy},
        {"IZ",t.cell.iz},{"ACQUISITION_ORDER",t.ordinal+1},{"R_DIRECTION",t.reverse()?"reverse":"forward"},
        {"TAKE_ID",dir.dirName()},{"Y_SAMPLE_UM",219.25},
        {"LOGICAL_BEGINNING_ANGLE_DEG",12},{"MOTOR_START_ANGLE_DEG",t.reverse()?192:12},
        {"ACTUAL_CONTROLLER_UM",QJsonObject{{"X0",dx*.65},{"X90",dy*.65},{"Z",t.cell.iz*26}}}};
    auto camera=m["SNAPSHOT"].toObject()["CAMERA"].toObject();
    camera["BASELINE_RAW_FRAME_PERIOD_MS"]=m["RAW_PERIOD_MS"];
    camera["RAW_FRAME_STRIDE"]=1;
    QJsonObject acq{{"IMAGE_WIDTH",256},{"IMAGE_HEIGHT",64},{"PROJECTION_COUNT",64},
        {"BEGINNING_ANGLE_DEG",12},{"SCAN_DIRECTION",r["R_DIRECTION"]},{"MODE",m["SCAN_MODE"]},
        {"FLAT_GAP",0},{"FLAT_NUM",1},{"FLAT_MOVE_DISTANCE_UM",1500}};
    QJsonObject quality{{"STATUS","OK"},{"PROJECTIONS",64},{"REFERENCES",1},{"FLATS",2},
                        {"CHECKED",67},{"REVERSE",t.reverse()}};
    QJsonObject scan{{"TYPE","CT_STREAM_SCAN_MANIFEST"},{"COMPLETED",true},{"ACQUISITION",acq},
        {"CAMERA",camera},{"TIMING",QJsonObject{{"TOMO_COUNT_SAVED",64}}},{"BEAM_QUALITY",quality},
        {"MOSAIC_FORMAL_TILE",r},{"MOSAIC_EXPERIMENT_ID",m["EXPERIMENT_ID"]}};
    writeJson(dir.filePath("scan_manifest.json"),scan);
    cv::Mat flat(64,256,CV_16U,cv::Scalar(55000));
    for (int i=1;i<=2;++i)
        require(writeImageFile(dir.filePath(QString("Flat_%1.tif").arg(i,7,10,QLatin1Char('0'))),flat),"Write flat");
    cv::RNG rng(413);
    std::vector<cv::Vec4d> objects;
    for (int i=0;i<140;++i)
        objects.emplace_back(rng.uniform(-64.,200.),rng.uniform(-64.,200.),rng.uniform(0.,64.),rng.uniform(.1,.45));
    for (int i=0;i<=64;++i) {
        const double a=(12.+180.*i/64.)*CV_PI/180.;
        cv::Mat image(64,256,CV_32F,cv::Scalar(0));
        for (auto v:objects) {
            double c=127.5+(v[0]+dx)*std::cos(a)+(v[1]+dy)*std::sin(a);
            for (int y=std::max(0,int(v[2])-7);y<=std::min(63,int(v[2])+7);++y)
                for (int x=std::max(0,int(c)-7);x<=std::min(255,int(c)+7);++x)
                    image.at<float>(y,x)+=float(v[3]*std::exp(-((x-c)*(x-c)+(y-v[2])*(y-v[2]))/9.));
        }
        cv::exp(-image,image);
        image.convertTo(image,CV_16U,55000.);
        require(writeImageFile(dir.filePath(i==64 ? "alignment180.tif" :
            QString("Tomo_%1.tif").arg(i+1,7,10,QLatin1Char('0'))),image),"Write projection");
    }
    r["COMPLETED"]=true;
    r["INPUT_SHA256"]=inputIdentity(dir.path(),scan);
    r["BEAM_QUALITY"]=quality;
    return r;
}

void generate(const QString &root,bool fly)
{
    require(!QFileInfo::exists(root) && QDir().mkpath(root),"Use an unused fixture path");
    auto m=plan(2,2,1,fly);
    QJsonArray rows;
    for (auto &t:snake(2,2,1)) rows.append(tile(root,m,t));
    m["TILES"]=rows;
    writeJson(QDir(root).filePath("mosaic_manifest.json"),m);
}

void test(bool fly)
{
    QTemporaryDir tmp;
    const auto root=tmp.filePath("模拟断点");
    generate(root,fly);
    auto path=QDir(root).filePath("mosaic_manifest.json");
    std::atomic_bool cancel{false};
    auto p=inspect(path,Check::Compute,cancel);
    require(p.good==4 && p.done==0 && p.canMove && reconcile(p)==p.manifest,"Validated inputs changed");
    const auto original=p.manifest;
    const auto &t=p.tiles[2];
    require(t.cell.number==4 && !t.reverse() && p.tiles[3].cell.number==3 && p.tiles[3].reverse(),"Lost snake order");
    const QDir owner(QDir(root).filePath(t.name()));
    auto scan=readJson(owner.filePath("scan_manifest.json"));
    auto other=scan;
    other["MOSAIC_EXPERIMENT_ID"]="unrelated";
    requireRefusal([&]{verifyTile(original,t.record,other,t.ordinal);},"Accepted a different experiment");
    auto displaced=t.record;
    auto actual=displaced["ACTUAL_CONTROLLER_UM"].toObject();
    actual["X90"]=actual.value("X90").toDouble()+3.;
    displaced["ACTUAL_CONTROLLER_UM"]=actual;
    other=scan;
    other["MOSAIC_FORMAL_TILE"]=displaced;
    requireRefusal([&]{verifyTile(original,displaced,other,t.ordinal);},"Accepted incorrect X90 position");
    other=scan;
    auto report=other["BEAM_QUALITY"].toObject();
    report["FLATS"]=1;
    other["BEAM_QUALITY"]=report;
    requireRefusal([&]{verifyTile(original,t.record,other,t.ordinal);},"Accepted an unchecked flat");
    cancel=true;
    requireRefusal([&]{inspect(path,Check::Compute,cancel);},"Ignored inspection cancellation");
    cancel=false;
    auto legacy=original;
    legacy["VERSION"]=1;
    for (auto k:{"SAMPLE_Y_UM","PLAN_SHA256","EXPERIMENT_ID","SNAPSHOT","RECON_SETTINGS"}) legacy.remove(k);
    writeJson(path,legacy);
    requireRefusal([&]{inspect(path,Check::Acquisition,cancel);},"Legacy motion without Y snapshot");
    require(inspect(path,Check::AuditBeam,cancel).good==4 && readJson(path)==legacy,"Legacy read-only audit failed");
    requireRefusal([&]{commitReconciled(p,original);},"Changed manifest was overwritten");
    auto interrupted=original;
    auto a=interrupted["TILES"].toArray();
    auto last=a.takeAt(3).toObject();
    last.remove("COMPLETED"); last.remove("INPUT_SHA256"); last.remove("BEAM_QUALITY");
    interrupted["ATTEMPT"]=last;
    interrupted["TILES"]=a;
    interrupted["COMPLETED"]=false;
    writeJson(path,interrupted);
    auto q=inspect(path,Check::Acquisition,cancel);
    require(q.good==4 && reconcile(q)["TILES"]==original["TILES"],"Lost completed scan in crash window");
    auto repair=reconcile(q,{4,2});
    require(repair["PENDING_RETAKES"].toArray()==QJsonArray{2,4},"Bad selective repair order");
    commitReconciled(q,repair);
    auto retry=inspect(path,Check::Acquisition,cancel);
    require(retry.good==2 && !retry.tiles[2].acquired && retry.tiles[3].acquired,"Forgot pending repairs");
    auto alt=newTake(root,2);
    require(alt.endsWith("Tile_0002_Take_02") && QFileInfo::exists(root+"/Tile_0002/Tomo_0000001.tif"),"Replaced old data");
    auto bad=repair;
    bad["X0_STEP_UM"]=1;
    bool refused=false;
    try {verifyPlan(bad);} catch (...) {refused=true;}
    require(refused,"Changed movement plan accepted");
    writeJson(path,original);
    {
        QLockFile busy(owner.filePath(".mosaic-recon.lock"));
        require(busy.tryLock(0),"Failed to simulate locked tile");
        requireRefusal([&]{queueMissing(p,t,"test");},"Replaced an active reconstruction");
    }
    require(owner.mkdir("Recon"),"Cannot set up unrelated output");
    const auto unrelated=owner.filePath("Recon/keep.json");
    writeJson(unrelated,{{"OTHER",true}});
    requireRefusal([&]{queueMissing(p,t,"test");},"Moved an unrecognized Recon directory");
    require(readJson(unrelated)["OTHER"]==true && QFile::remove(unrelated),"Unrelated file not preserved");
    auto jobPath=queueMissing(p,t,"test");
    auto job=readJson(jobPath);
    require(queueMissing(p,t,"test")==jobPath && readJson(jobPath)==job &&
            owner.entryList({"Recon_previous_*"},QDir::Dirs).isEmpty(),"Duplicated a queued job");
    job["STATUS"]="running";
    writeJson(jobPath,job);
    require(queueMissing(p,t,"test")==jobPath && readJson(jobPath)["STATUS"]=="queued","Lost interrupted job");
    const auto prior=owner.entryList({"Recon_previous_*"},QDir::Dirs);
    require(prior.size()==1 && readJson(owner.filePath(prior.first()+"/reconstruction.json"))==job,
            "Interrupted job was not retained");
    job["STATUS"]="done"; job["ACTUAL_PARAMETERS"]=original["SNAPSHOT"];
    job["SLICE_COORDINATE_SYSTEM"]=sliceGeometry::coordinateSystem;
    writeJson(jobPath,job);
    const QDir output(QFileInfo(jobPath).dir());
    cv::Mat plane(256,256,CV_32F,cv::Scalar(.33));
    for (int i=0;i<64;i++)
        require(writeImageFile(output.filePath(QString("Slice_%1.tiff").arg(i,4,10,QLatin1Char('0'))),plane),"Write slice");
    require(inspect(path,Check::Compute,cancel).done==1,"Cannot resume good tile");
    require(QFile::resize(output.filePath("Slice_0014.tiff"),178),"Cannot truncate test slice");
    require(inspect(path,Check::Compute,cancel).done==0,"Accepted damaged float32 tile");
    auto raw=root+"/Tile_0003/Tomo_0000024.tif";
    require(writeImageFile(raw,cv::Mat(64,256,CV_16U,cv::Scalar(400))),"Write dark spike");
    require(inspect(path,Check::AuditBeam,cancel).tiles[3].quality["STATUS"]=="REVIEW","Missed dark spike");
    require(QFile::remove(raw),"Missing projection setup");
    require(inspect(path,Check::Acquisition,cancel).good==3,"Missing projection accepted");
    require(readJson(path)==original,"Inspection mutated acquisition data");
}
}
int main(int argc,char **argv)
{
    QCoreApplication app(argc,argv);
    try {
        const auto args=app.arguments();
        if (argc==2 && args[1]=="--has-cuda") {
            int devices=0;
            return cudaGetDeviceCount(&devices)==cudaSuccess && devices>0 ? 0 : 77;
        }
        if (argc==3 && args[1]=="--fixture") {generate(args[2],false);return 0;}
        if (argc==3 && (args[1]=="--inspect" || args[1]=="--audit")) {
            const bool audit=args[1]=="--audit";
            auto p=inspect(args[2],audit ? Check::AuditBeam : Check::Compute,std::atomic_bool(false));
            for (auto t:p.tiles) std::cout<<t.name().toStdString()<<"  "<<t.scanError.toStdString()
                                       <<"  "<<t.reconError.toStdString()<<"  "
                                       <<QJsonDocument(t.quality).toJson(QJsonDocument::Compact).toStdString()<<'\n';
            std::cout<<p.description().toStdString()<<'\n';
            return (audit?p.good:p.done)==p.tiles.size()?0:2;
        }
        test(false);test(true);
        auto s=snake(2,2,2);
        const int expected[]={1,2,4,3,7,8,6,5};
        for (int i=0;i<8;i++) require(s[i].cell.number==expected[i] && s[i].reverse()==bool(i&1),"Layer reversal");
        auto large=plan(8,1,10,true);
        require(large["ORDER"].toArray().size()==80,"Large grid plan");
        std::cout<<"Acquisition, repair, job validation and snake recovery passed\n";
    } catch (const std::exception &e) {
        std::cerr<<e.what()<<'\n'; return 1;
    }
}
