#include "core/common/SliceGeometry.h"
#include "core/io/ImageFileIo.h"
#include "core/stitch/MosaicRegistration.h"

#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QTemporaryDir>
#include <cmath>
#include <iostream>
#include <opencv2/imgproc.hpp>
#include <stdexcept>

namespace
{
void expect(bool ok, const char *why)
{
    if (!ok) throw std::runtime_error(why);
}

void writeRecord(const QString &path, const QJsonObject &obj)
{
    QFile f(path);
    auto bytes = QJsonDocument(obj).toJson();
    expect(f.open(QFile::WriteOnly) && f.write(bytes)==bytes.size(), "Cannot write test manifest");
}

QJsonObject readRecord(const QString &path)
{
    QFile f(path);
    expect(f.open(QFile::ReadOnly), "Missing result");
    return QJsonDocument::fromJson(f.readAll()).object();
}

constexpr int w=512, step=320, h=10;
const cv::Vec3d truth[4] = {{0,0,0}, {-1.65,1.4,.34}, {1.25,1.6,-.28}, {1.2,-1.85,.22}};

void run(const QString &root)
{
    const QJsonObject params{
        {"IO",QJsonObject{{"RECON_METHOD","OfflineFBP"},{"SAVE_DEPTH","32bit"},{"FILE_PREFIX","Slice"}}},
        {"PREPROCESS",QJsonObject{{"EDGE_EXTEND_PX",256},{"TAPER_WIDTH",0}}},
        {"GEOMETRY",QJsonObject{{"VOL_W",w},{"VOL_H",h}}}};
    const QJsonObject record{{"STATUS","done"},{"ACTUAL_PARAMETERS",params},
                             {"SLICE_COORDINATE_SYSTEM",ct::sliceGeometry::coordinateSystem}};
    QJsonArray grid;
    QVector<ct::mosaic::DiskTile> tiles;
    for (int i=0; i<4; ++i) {
        const int x=i%2, y=i/2;
        const QString name=QString("Tile_%1").arg(i+1);
        const auto directory=root+"/"+name+"/Recon";
        expect(QDir().mkpath(directory),"Cannot create tile");
        writeRecord(directory+"/reconstruction.json",record);
        grid.append(QJsonObject{{"IX",x},{"IY",y},{"IZ",0},{"DIRECTORY",name},{"COMPLETED",true},
            {"ACTUAL_CONTROLLER_UM",QJsonObject{{"X0",-step*x},{"X90",-step*y},{"Z",0}}}});
        tiles.append(ct::mosaic::DiskTile{directory,{},cv::Vec3d(step*x,step*y,0),x,y,0});
    }
    cv::RNG rng(9057);
    cv::Mat heldOut;
    for (int z=0; z<h; ++z) {
        cv::Mat world(w+step+32,w+step+32,CV_32F);
        rng.fill(world,cv::RNG::NORMAL,0.,1.);
        cv::GaussianBlur(world,world,{},1.35);
        if (z==5) heldOut=world.clone();
        for (int i=0; i<4; ++i) {
            const auto v=truth[i];
            const double a=v[2]*CV_PI/180, c=std::cos(a), s=std::sin(a), half=(w-1)*.5;
            const cv::Matx23d localToWorld(c,-s,16+step*(i%2)+v[0]+half*(1-c+s),
                                           s, c,16+step*(i/2)+v[1]+half*(1-c-s));
            cv::Mat local;
            cv::warpAffine(world,local,localToWorld,{w,w},cv::INTER_LINEAR|cv::WARP_INVERSE_MAP);
            const auto file=tiles[i].directory+QString("/Slice_%1.tiff").arg(z,4,10,QChar('0'));
            expect(ct::writeImageFile(file,local),"Cannot save float32 input");
            tiles[i].files.append(file);
        }
    }
    const QJsonObject manifest{
        {"TYPE","CT_STREAM_MOSAIC"},{"COMPLETED",true},{"CONFIG",QJsonObject{{"PIXEL_UM",1}}},
        {"IMAGE_WIDTH",w},{"IMAGE_HEIGHT",h},{"X0_COUNT",2},{"X90_COUNT",2},{"Z_COUNT",1},
        {"ORIGIN_CONTROLLER_UM",QJsonArray{0,0,0}},{"TILES",QJsonArray{grid[0],grid[1],grid[3],grid[2]}}};
    const auto input=root+"/mosaic_manifest.json", output=root+"/Fused";
    writeRecord(input,manifest);
    std::atomic_bool stop{false};
    const auto log=[](const QString &line){std::cout << line.toStdString() << '\n';};
    ct::stitchMosaic(input,output,"Recon",stop,log,{{"RECONSTRUCTION_RADIUS_PX",256}});
    const auto report=readRecord(output+"/reconstruction.json");
    expect(report["COMPLETED"].toBool() && report["REGISTRATION_MODE"]=="global-rigid-xy" &&
           report["REGISTRATION"].toObject()["ACCEPTED_PAIRS"].toInt()==4, "Missing rigid fit");
    const auto reversed=ct::mosaic::registerTiles({tiles[3],tiles[2],tiles[1],tiles[0]},w,255.5,stop,log);
    for (const auto &value : report["TILES"].toArray()) {
        const auto t=value.toObject();
        const int i=t["IX"].toInt()+2*t["IY"].toInt();
        const auto offset=t["CORRECTION_XY_PX"].toArray();
        const double dx=offset[0].toDouble(), dy=offset[1].toDouble(), deg=t["ROTATION_DEG"].toDouble();
        std::cout << i << ": " << dx << ", " << dy << ", " << deg << '\n';
        expect(std::hypot(dx-truth[i][0],dy-truth[i][1])<.25 && std::abs(deg-truth[i][2])<.06,
               "Failed to recover the known translation or rotation");
        const auto &r=reversed.corrections[3-i];
        expect(cv::norm(r.translation-cv::Point2d(dx,dy))<1e-5 && std::abs(r.radians*180/CV_PI-deg)<1e-5,
               "Registration depends on snake or manifest order");
    }
    const auto origin=report["OUTPUT_ORIGIN"].toArray();
    const auto fused=ct::readImageFile(output+"/Slice_0000006.tif");
    const cv::Rect box(400-origin[0].toInt(),120-origin[1].toInt(),32,600);
    const auto gold=heldOut(cv::Rect(416,136,32,600));
    expect(fused.type()==CV_32F && cv::checkRange(fused) &&
           cv::norm(fused(box),gold)/cv::norm(gold)<.16,"Bad overlap intensity on held-out layer");
    expect(readRecord(input)==manifest,"Registration modified the source");
    bool cancelled=false;
    try {
        ct::stitchMosaic(input,root+"/Stopped","Recon",stop,[&](const QString &s){
            if (s.startsWith("Mosaic matching")) stop=true;
        });
    } catch (const std::runtime_error &e) {
        cancelled=QString::fromUtf8(e.what()).contains("stopped by user");
    }
    expect(cancelled && !QDir(root+"/Stopped").exists(),"Cancel did not stop registration");
    stop=false;
    // A blank volume must not turn a constant-template NCC score into a motion estimate.
    const auto blank=root+"/blank.tiff";
    expect(ct::writeImageFile(blank,cv::Mat::zeros(w,w,CV_32F)),"Cannot save blank input");
    for (int i : {3,2,1,0}) {
        for (auto &path : tiles[i].files) path=blank;
        if (i==3 || i==0) {
            const auto fit=ct::mosaic::registerTiles(tiles,w,255.5,stop,log);
            expect(!fit.warning.isEmpty() && fit.report["STATUS"]==(i==3 ? "partial" : "motor-only"),
                   "Missing registration warning for a disconnected group");
            expect(cv::norm(fit.corrections[i].translation)==0 && fit.corrections[i].radians==0,
                   "Blank tile moved");
        }
    }
}
} // namespace

int main(int argc, char **argv)
{
    QCoreApplication app(argc,argv);
    try {
        QTemporaryDir tmp;
        expect(tmp.isValid(),"Temporary directory missing");
        run(tmp.path());
        return 0;
    } catch (const std::exception &e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
