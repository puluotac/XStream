#include "core/common/SliceGeometry.h"
#include "core/stitch/MosaicFusion.h"
#include "core/io/ImageFileIo.h"

#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QTemporaryDir>
#include <opencv2/imgproc.hpp>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace
{
void expect(bool ok,const char *message)
{
    if (!ok) throw std::runtime_error(message);
}

void writeJson(const QString &path,const QJsonObject &object)
{
    QFile file(path);
    const auto data=QJsonDocument(object).toJson();
    expect(file.open(QFile::WriteOnly) && file.write(data)==data.size(),"Cannot write fixture manifest");
}

QJsonObject readJson(const QString &path)
{
    QFile file(path);
    expect(file.open(QFile::ReadOnly),"Cannot read report");
    return QJsonDocument::fromJson(file.readAll()).object();
}

cv::Matx33d rotation(double x,double y,double z)
{
    const cv::Matx33d a(1.,0.,0.,0.,cos(x),-sin(x),0.,sin(x),cos(x));
    const cv::Matx33d b(cos(y),0.,sin(y),0.,1.,0.,-sin(y),0.,cos(y));
    const cv::Matx33d c(cos(z),-sin(z),0.,sin(z),cos(z),0.,0.,0.,1.);
    return c*b*a;
}

void coverage()
{
    ct::MosaicConfig cfg;
    cfg.previewX0Count=cfg.previewX90Count=cfg.previewZCount=2;
    cfg.previewX0StepUm=-1456;
    cfg.previewX90StepUm=1456;
    cfg.previewZStepUm=1230.5;
    const auto result=ct::mosaicCoveragePlan(cfg,3200,2700);
    expect(result.hasXY && result.hasZ && !result.repeatedPosition,"Coverage grid flags");
    expect(std::abs(result.radiusThreshold-std::hypot(1120.,1120.))<1.e-9 &&
           result.maximumRadius==1599.5 && std::abs(result.zOverlap-(2700-1230.5/.65))<1.e-9,
           "Wrong planned coverage");
    const std::array<cv::Point2d,4> centers{{{0,0},{10,0},{10,10},{0,8}}};
    const double worst=ct::mosaicCellRadius(centers);
    const cv::Point2d mean(5.,4.5);
    double nearest=1.e6, sampled=0;
    for (auto p:centers) nearest=std::min(nearest,cv::norm(p-mean));
    for (int y=0;y<=1000;++y) for(int x=0;x<=1000;++x) {
        if (y>800+.2*x) continue;
        double distance=1.e6;
        for (auto p:centers) distance=std::min(distance,cv::norm(cv::Point2d(x*.01,y*.01)-p));
        sampled=std::max(sampled,distance);
    }
    expect(worst>nearest+.1 && std::abs(worst-sampled)<.011,"Coverage misses skew-cell hole");
}

void resampling(const QString &out, bool warped = false)
{
    const int width=192,height=40;
    QDir().mkpath(out);
    ct::mosaic::DiskTile tile;
    tile.directory=out;
    tile.origin=cv::Vec3d(-24.5,-10.2,2.1);
    ct::mosaic::Correction correction;
    correction.translation={1.55,-2.2};
    correction.zShift=2.8;
    correction.linear=rotation(.005,-.004,.009)*1.002;
    ct::mosaic::GeometryCorrection geometry;
    if (warped) {
        geometry.xyRadius = .5 * width;
        geometry.zRadius = .5 * height;
        geometry.coefficients = {.15, -.25, .04, .12, -.30, .025};
        expect(geometry.plausible(), "Synthetic correction is outside allowed bounds");
        const cv::Vec3d point(47.4, -52.0, 17.8);
        expect(cv::norm(geometry.inverse(geometry.apply(point)) - point) < 1.e-5,
               "Detector correction failed the forward/inverse round trip");
    }
    const auto pose = ct::mosaic::placement(tile, correction, width, height, true, geometry);
    cv::Vec3d half((width-1)*.5,(width-1)*.5,(height-1)*.5);
    const auto truth=[](cv::Vec3d p) {return float(17.+.13*p[0]-.16*p[1]+.73*p[2]);};
    for (int z=0;z<height;++z) {
        cv::Mat image(width,width,CV_32F);
        for(int y=0;y<width;++y) for(int x=0;x<width;++x)
            image.at<float>(y,x) = truth(pose.center +
                pose.linear * geometry.apply(cv::Vec3d(x,y,z)-half));
        const auto file=out+QString("/Source_%1.tif").arg(z);
        expect(ct::writeImageFile(file,image),"Cannot write float fixture");
        tile.files.append(file);
    }
    std::atomic_bool stop{false};
    ct::mosaic::Fuser fuser(width,height,95.5,18.,.25,stop,geometry);
    const cv::Vec3d origin(-48,-32,0);
    const cv::Size size(250,270);
    const int z=20;
    const auto block=[&](int y,int count) {
        cv::Mat sum=cv::Mat::zeros(count,size.width,CV_32F),weights=sum.clone();
        fuser.accumulate({tile}, {pose}, origin, y, z, sum, weights);
        fuser.normalize(sum,weights);
        return sum;
    };
    const auto whole=block(0,size.height);
    const auto target=out+"/Output.tif";
    expect(ct::writeFloatTiff(target,size.width,size.height,[&](int y) {
        return block(y,std::min(17,size.height-y));
    }),"Cannot stream TIFF rows");
    const auto stitched=ct::readImageFile(target);
    expect(stitched.size()==size && stitched.type()==CV_32F &&
           cv::norm(stitched,whole,cv::NORM_INF)<1.e-4,"Row blocks introduced seams");
    for (int y=70;y<160;++y) for (int x=72;x<160;++x)
        expect(std::abs(stitched.at<float>(y,x)-truth(origin+cv::Vec3d(x,y,z)))<(warped ? .003 : 1.e-4),
               "Wrong tilted trilinear sampling");
    const auto partial=out+"/Incomplete.tif";
    const bool wrote=ct::writeFloatTiff(partial,size.width,size.height,[&](int y) {
        return y==0 ? block(y,17) : cv::Mat();
    });
    expect(!wrote && !QFile::exists(partial),"Failed slice was published as a complete TIFF");
}

void grid(const QString &root)
{
    constexpr int width=256,height=58,nx=3,ny=3,nz=2,step=168,zstep=30;
    const cv::Size size(width+2*step+32,width+2*step+32);
    const int worldHeight=height+zstep+32;
    const cv::Vec3d half((width-1)*.5,(width-1)*.5,(height-1)*.5);
    const cv::Vec3d border(16,16,16);
    QVector<cv::Mat> noise(worldHeight);
    cv::RNG rng(0x25c47b);
    for (auto &plane:noise) {
        plane.create(size,CV_32F);
        rng.fill(plane,cv::RNG::NORMAL,0.,1.);
        cv::GaussianBlur(plane,plane,{},1.15);
    }
    QVector<cv::Mat> world;
    for(int z=0;z<worldHeight;++z) {
        const auto &a=noise[std::max(z-1,0)],&b=noise[std::min(z+1,worldHeight-1)];
        world.append(a*.2+noise[z]*.6+b*.2);
    }
    const auto sample=[&](cv::Vec3d p) {
        const int x=int(p[0]),y=int(p[1]),z=int(p[2]);
        const float a=float(p[0]-x),b=float(p[1]-y),c=float(p[2]-z);
        const auto interpolate=[&](const cv::Mat &v) {
            const auto *aa=v.ptr<float>(y)+x,*bb=v.ptr<float>(y+1)+x;
            return (1-b)*((1-a)*aa[0]+a*aa[1])+b*((1-a)*bb[0]+a*bb[1]);
        };
        return (1-c)*interpolate(world[z])+c*interpolate(world[z+1]);
    };
    const QJsonObject record{{"STATUS","done"},{"SLICE_COORDINATE_SYSTEM",ct::sliceGeometry::coordinateSystem},
        {"ACTUAL_PARAMETERS",QJsonObject{
            {"GEOMETRY",QJsonObject{{"VOL_W",width},{"VOL_H",height}}},
            {"IO",QJsonObject{{"RECON_METHOD","OfflineFBP"},{"SAVE_DEPTH","32bit"}}},
            {"PREPROCESS",QJsonObject{{"EDGE_EXTEND_PX",256},{"TAPER_WIDTH",0}}}}}};
    QJsonArray grid;
    for (int iz=0;iz<nz;++iz) for(int iy=0;iy<ny;++iy) for(int ix=0;ix<nx;++ix) {
        const auto name=QString("Tile_%1").arg(1+(iz*ny+iy)*nx+ix,4,10,QLatin1Char('0'));
        const auto dir=root+'/'+name+"/Recon";
        expect(QDir().mkpath(dir),"Cannot create tile fixture");
        const cv::Vec3d truth(.65*ix-.55*iy+.42*iz,-.45*ix+.5*iy+.38*iz,1.25*iz+.36*ix-.22*iy);
        const cv::Vec3d position=border+cv::Vec3d(ix*step,iy*step,iz*zstep)+half+truth;
        const auto rot=rotation(.0012*iy,-.0011*ix,.0029*(ix-iy)+.0014*iz);
        for(int z=0;z<height;++z) {
            cv::Mat plane(width,width,CV_32F);
            for(int y=0;y<width;++y) for(int x=0;x<width;++x)
                plane.at<float>(y,x)=sample(position+rot*(cv::Vec3d(x,y,z)-half));
            expect(ct::writeImageFile(dir+QString("/Slice_%1.tiff").arg(z,4,10,QLatin1Char('0')),plane),
                   "Cannot save synthetic volume");
        }
        writeJson(dir+"/reconstruction.json",record);
        grid.prepend(QJsonObject{{"DIRECTORY",name},{"COMPLETED",true},{"IX",ix},{"IY",iy},{"IZ",iz},
            {"ACTUAL_CONTROLLER_UM",QJsonObject{{"X0",-ix*step},{"X90",-iy*step},{"Z",iz*zstep}}}});
    }
    const auto path=root+"/mosaic_manifest.json",output=root+"/Mosaic";
    writeJson(path,{{"TYPE","CT_STREAM_MOSAIC"},{"COMPLETED",true},{"CONFIG",QJsonObject{{"PIXEL_UM",1}}},
                   {"IMAGE_WIDTH",width},{"IMAGE_HEIGHT",height},{"X0_COUNT",nx},{"X90_COUNT",ny},{"Z_COUNT",nz},
                   {"ORIGIN_CONTROLLER_UM",QJsonArray{0,0,0}},{"TILES",grid}});
    const auto log=[](const QString &s){std::cout<<s.toStdString()<<'\n';};
    std::atomic_bool stop{false};
    ct::stitchMosaic(path,output,"Recon",stop,log,{{"RECONSTRUCTION_RADIUS_PX",128},
                     {"OUTPUT_FIRST_SLICE",40},{"OUTPUT_SLICE_COUNT",3}});
    const auto result=readJson(output+"/reconstruction.json");
    const auto report=result["REGISTRATION"].toObject();
    expect(result["COMPLETED"].toBool() && result["WRITTEN_SLICES"].toInt()==3 &&
           report["STATUS"]=="registered" && report["ACCEPTED_PAIRS"].toInt()==33 &&
           report["ACCEPTED_Z_PAIRS"].toInt()==9,"3x3x2 volume graph failed");
    expect(result["FUSION_TIMING"].toObject()["TILE_SLICES_READ_IN_PARALLEL"].toInt() > 0,
           "Source TIFF prefetch was not exercised");
    for (const auto &value:result["TILES"].toArray()) {
        const auto t=value.toObject();
        const auto ix=t["IX"].toInt(),iy=t["IY"].toInt(),iz=t["IZ"].toInt();
        const double z=t["CORRECTION_Z_PX"].toDouble();
        const double expectedZ = 1.25*iz + .36*ix - .22*iy;
        if (std::abs(z - expectedZ) >= .5) {
            std::cerr << "Tile " << ix << ',' << iy << ',' << iz << " Z shift " << z
                      << ", expected " << expectedZ << '\n';
            std::cerr << QJsonDocument(report).toJson(QJsonDocument::Compact).constData() << '\n';
            throw std::runtime_error("Wrong Z shift");
        }
        expect(t["LOCAL_TO_OUTPUT_XYZ"].toArray().size()==3,"Missing volumetric transform");
    }
    const auto image=ct::readImageFile(output+"/Slice_0000002.tif");
    expect(image.type()==CV_32F && cv::checkRange(image) && cv::norm(image)>0,"Bad fused float32 output");
    const auto origin=result["OUTPUT_ORIGIN"].toArray();
    const int x0=220-origin[0].toInt(),y0=220-origin[1].toInt();
    const auto overlap=image(cv::Rect(x0,y0,27,27));
    const auto expected=world[origin[2].toInt()+17](cv::Rect(236,236,27,27));
    expect(cv::norm(overlap,expected)/cv::norm(expected)<.45,"Known overlap reconstruction is wrong");

    // Alpha belongs to each reconstruction. A repeat on the same scan can
    // reuse the verified geometry, even if the output gray values change.
    for (const auto &entry : grid) {
        const auto path = root + '/' + entry.toObject().value("DIRECTORY").toString() + "/Recon/reconstruction.json";
        auto localRecord = record;
        auto parameters = localRecord.value("ACTUAL_PARAMETERS").toObject();
        parameters["PHASE"] = QJsonObject{{"ENABLE", true}, {"ALPHA_RATIO", 10.}};
        localRecord["ACTUAL_PARAMETERS"] = parameters;
        writeJson(path, localRecord);
    }
    const QString reference = output + "/reconstruction.json";
    const QString repeated = root + "/Repeated";
    const QJsonObject options{{"RECONSTRUCTION_RADIUS_PX", 128}, {"OUTPUT_FIRST_SLICE", 40},
                              {"OUTPUT_SLICE_COUNT", 3}, {"REGISTRATION_FROM", reference}};
    ct::stitchMosaic(path, repeated, "Recon", stop, log, options);
    const auto repeatedRecord = readJson(repeated + "/reconstruction.json");
    expect(repeatedRecord["COMPLETED"].toBool() && repeatedRecord["TILES"] == result["TILES"] &&
               repeatedRecord["REGISTRATION"].toObject().contains("REFERENCE_SHA256"),
           "A repeat changed the verified slice positions");
    expect(cv::norm(image, ct::readImageFile(repeated + "/Slice_0000002.tif"), cv::NORM_INF) == 0.,
           "Reusing registration changed identical voxels");

    auto wrongReference = result;
    wrongReference["SOURCE_SHA256"] = "different-acquisition";
    const QString wrongPath = root + "/Different.json";
    writeJson(wrongPath, wrongReference);
    auto wrongOptions = options;
    wrongOptions["REGISTRATION_FROM"] = wrongPath;
    bool rejected = false;
    try {
        ct::stitchMosaic(path, root + "/Wrong", "Recon", stop, log, wrongOptions);
    } catch (const std::runtime_error &error) {
        rejected = QString::fromUtf8(error.what()).contains("from this Mosaic acquisition");
    }
    expect(rejected && !QDir(root + "/Wrong").exists(), "Registration from another scan was accepted");

    const QString cancelledOutput = root + "/Cancelled";
    bool cancelled = false;
    try {
        ct::stitchMosaic(path, cancelledOutput, "Recon", stop, [&](const QString &message) {
            if (message.startsWith("Mosaic saved 1/")) stop.store(true);
        }, options);
    } catch (const std::runtime_error &error) {
        cancelled = QString::fromUtf8(error.what()).contains("stopped by user");
    }
    stop.store(false);
    const auto stoppedRecord = readJson(cancelledOutput + "/reconstruction.json");
    expect(cancelled && !stoppedRecord.value("COMPLETED").toBool()
               && stoppedRecord.value("WRITTEN_SLICES").toInt() == 1
               && !stoppedRecord.value("ERROR").toString().isEmpty()
               && QDir(cancelledOutput).entryList({"Slice_*.tif"}, QDir::Files).size() == 1,
           "Cancellation did not retain the complete output slice and incomplete record");

    const QString blockedOutput = root + "/Blocked";
    bool writeRejected = false;
    try {
        ct::stitchMosaic(path, blockedOutput, "Recon", stop, [&](const QString &message) {
            if (message.startsWith("Mosaic fusion:"))
                expect(QDir(blockedOutput).mkdir("Slice_0000001.tif"), "Cannot arrange a blocked TIFF path");
        }, options);
    } catch (const std::runtime_error &error) {
        writeRejected = QString::fromUtf8(error.what()).contains("Slice_0000001.tif (")
            && !QString::fromUtf8(error.what()).endsWith("().");
    }
    const auto blockedRecord = readJson(blockedOutput + "/reconstruction.json");
    expect(writeRejected && !blockedRecord.value("COMPLETED").toBool()
               && blockedRecord.value("WRITTEN_SLICES").toInt(-1) == 0
               && blockedRecord.value("ERROR").toString().contains("Slice_0000001.tif"),
           "A TIFF write failure lost its path or underlying error");

    auto separated = readJson(path);
    QJsonArray separatedGrid;
    for (const auto &entry : grid) {
        auto tile = entry.toObject();
        if (tile.value("IZ").toInt() == 1) {
            auto motors = tile.value("ACTUAL_CONTROLLER_UM").toObject();
            motors["Z"] = height + 8;
            tile["ACTUAL_CONTROLLER_UM"] = motors;
        }
        separatedGrid.append(tile);
    }
    separated["TILES"] = separatedGrid;
    const QString separatedPath = root + "/Separated.json";
    const QString separatedOutput = root + "/Separated";
    writeJson(separatedPath, separated);
    ct::stitchMosaic(separatedPath, separatedOutput, "Recon", stop, log,
                     {{"RECONSTRUCTION_RADIUS_PX", 128}, {"REGISTRATION_ONLY", true}});
    const auto gaps = readJson(separatedOutput + "/reconstruction.json");
    const auto fit = gaps.value("REGISTRATION").toObject();
    expect(gaps.value("COMPLETED").toBool() && fit.value("ACCEPTED_Z_PAIRS").toInt(-1) == 0 &&
               fit.value("ANCHORS").toArray().size() == 2 && fit.value("Z_MODE") == "within-height-only" &&
               gaps.value("COVERAGE").toObject().value("Z_NEIGHBOURS_AT_RISK").toInt() == nx * ny &&
               !gaps.value("REGISTRATION_WARNING").toString().isEmpty(),
           "An unobserved Z join was reported as registered");
}
} // namespace

int main(int argc,char **argv)
{
    QCoreApplication app(argc,argv);
    try {
        QTemporaryDir temporary;
        expect(temporary.isValid(),"Test directory unavailable");
        coverage();
        resampling(temporary.filePath("resample"));
        resampling(temporary.filePath("resample_distortion"), true);
        grid(temporary.filePath("grid"));
        return 0;
    } catch (const std::exception &e) {
        std::cerr<<e.what()<<'\n';
        return 1;
    }
}
