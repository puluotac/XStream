#include "core/stitch/ProjectionPreview.h"
#include "core/io/ImageFileIo.h"
#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QTemporaryDir>
#include <opencv2/imgproc.hpp>
#include <iostream>
#include <stdexcept>
#include <cmath>
using namespace ct;
void require(bool v,const char* message){if(!v)throw std::runtime_error(message);}
int main(int argc,char** argv){QCoreApplication app(argc,argv);try{
    if(argc>2 && QString::fromLocal8Bit(argv[1])=="--input") {
        const auto path=QCoreApplication::arguments().at(2);QFile file(path);require(file.open(QIODevice::ReadOnly),"open input");
        auto m=QJsonDocument::fromJson(file.readAll()).object();std::atomic_bool cancel{false};
        auto r=stitchProjectionPreview(path,m,0.65,true,cancel);
        for(const auto& map:r.maps)std::cout<<QJsonDocument(map.report).toJson(QJsonDocument::Compact).toStdString()<<'\n';
        return 0;
    }
    QTemporaryDir temporary;QString root=argc>1?QString::fromLocal8Bit(argv[1]):temporary.path();QDir().mkpath(root);
    cv::Mat scene(700,800,CV_32F);cv::RNG rng(42);rng.fill(scene,cv::RNG::NORMAL,20000,5000);
    cv::GaussianBlur(scene,scene,{0,0},1.1);cv::Mat raw;scene.convertTo(raw,CV_16U);
    constexpr int w=256,h=200,dx=179,dz=140;
    QJsonObject manifest{{"TYPE","CT_STREAM_MOSAIC_PREVIEW"},{"PIXEL_UM",0.65},{"IMAGE_WIDTH",w},{"IMAGE_HEIGHT",h},
        {"X0_START_UM",0},{"X90_START_UM",0},{"Z_START_UM",0},{"X0_STEP_UM",dx*.65},{"X90_STEP_UM",dx*.65},
        {"Z_STEP_UM",dz*.65},{"X0_COUNT",2},{"X90_COUNT",2},{"Z_COUNT",2},{"COMPLETED",true}};
    QJsonArray tiles;const int order[4][2]={{0,0},{1,0},{1,1},{0,1}};
    // Both direction's input tiles emulate an ORCA export rotated 180 degrees. The preview
    // transform restores the canonical coordinates before matching and fusion.
    auto sceneOrigin=[](int phase,int x,int z){
        return cv::Point(250-x*(dx+2)+z,220+z*(dz-1)-x);
    };
    for(int phase=0;phase<2;++phase)for(int k=0;k<4;++k){int x=order[k][0],z=order[k][1];QString name=phase?"R90":"R0";
        QString path=QDir(root).filePath(name+QString("/tile_%1.tif").arg(k));
        // Actual step is slightly different from nominal, including cross-axis drift.
        cv::Mat tile=raw(cv::Rect(sceneOrigin(phase,x,z),cv::Size(w,h))).clone();
        cv::flip(tile,tile,-1);
        require(writeImageFile(path,tile),"write synthetic tile");
        tiles.append(QJsonObject{{"PHASE",name},{"INDEX",phase*4+k+1},{"FILE",path},{"COMPLETED",true},
            {"X_INDEX",x},{"Z_INDEX",z},{"X0_UM",x*dx*.65},{"X90_UM",x*dx*.65},{"Z_UM",z*dz*.65}});
    }
    QJsonObject flats;
    for(const auto& phase:{QString("R0"),QString("R90")}){QString flatPath=QDir(root).filePath(phase+"/Flat_0000001.tif");
        require(writeImageFile(flatPath,cv::Mat(h,w,CV_16U,cv::Scalar(30000))),"write flat");
        flats[phase]=QJsonObject{{"FILE",flatPath},{"COMPLETED",true}};}
    manifest["FLATS"]=flats;
    manifest["TILES"]=tiles;QString path=QDir(root).filePath("mosaic_preview_manifest.json");QFile f(path);require(f.open(QIODevice::WriteOnly),"manifest");f.write(QJsonDocument(manifest).toJson());f.close();
    std::atomic_bool cancel{false};int updates=0;auto result=stitchProjectionPreview(path,manifest,0,true,cancel,[&](int,const auto&){++updates;});
    require(updates==4,"Mechanical and refined updates for each phase");
    for(int phase=0;phase<2;++phase){const auto& report=result.maps[phase].report;
        std::cout<<QJsonDocument(report).toJson(QJsonDocument::Compact).toStdString()<<'\n';
        require(report.value("REGISTERED_EDGES").toInt()==4,"All four grid neighbors registered");
        require(report.value("DIRECTION_SOURCE")=="BL13HB-measured-image-directions"
                &&report.value("IMAGE_ORIENTATION")=="rotated-180"
                &&report.value("X0_TILE_PLACEMENT_PER_MOTOR").toDouble()==-1.
                &&report.value("X90_TILE_PLACEMENT_PER_MOTOR").toDouble()==-1.
                &&report.value("Z_TILE_PLACEMENT_PER_MOTOR").toDouble()==1.,
                "Preview persisted BL13HB camera-coordinate mapping");
        require(report.value("FLAT_CORRECTION").toObject().value("APPLIED").toBool(),"Measured flat applied");
        auto positions=report.value("TILES").toArray();auto first=positions[0].toObject();
        for(int k=0;k<4;++k){auto t=positions[k].toObject();int x=order[k][0],z=order[k][1];
            auto delta=sceneOrigin(phase,x,z)-sceneOrigin(phase,0,0);
            require(std::abs(t.value("X_PX").toDouble()-first.value("X_PX").toDouble()-delta.x)<0.5,"Global X accuracy");
            require(std::abs(t.value("Y_PX").toDouble()-first.value("Y_PX").toDouble()-delta.y)<0.5,"Global Z accuracy");}
        auto saved=readImageFile(QDir(result.outputDirectory).filePath(phase?"R90_overview.tif":"R0_overview.tif"));
        require(saved.type()==CV_16UC1&&saved.cols==report.value("WIDTH").toInt()&&saved.rows==report.value("HEIGHT").toInt(),"Streamed TIFF readable/dimensions");
    }
    // Incremental snapshots preserve partial coverage and never invent missing tiles.
    QJsonObject partial=manifest;QJsonArray one;one.append(tiles[0]);partial["TILES"]=one;
    auto first=stitchProjectionPreview(path,partial,0,false,cancel);
    require(first.maps[0].report.value("CAPTURED").toInt()==1 && first.maps[1].image.empty(),"Partial acquisition");
    auto missing=tiles[0].toObject();missing["FILE"]=QDir(root).filePath("missing.tif");one=QJsonArray{missing};partial["TILES"]=one;
    bool missingRejected=false;try{stitchProjectionPreview(path,partial,0,false,cancel);}catch(...){missingRejected=true;}
    require(missingRejected,"Missing source rejected");
        if(argc>1) {
        QJsonObject gui=manifest;QJsonArray copies;
        for(auto v:tiles){auto t=v.toObject();QString copy=QDir(root).filePath(QString("gui_%1.tif").arg(t.value("INDEX").toInt()));
            require(QFile::copy(t.value("FILE").toString(),copy),"GUI source copy");t["FILE"]=copy;copies.append(t);}
        gui["TILES"]=copies;QFile g(QDir(root).filePath("gui_manifest.json"));require(g.open(QIODevice::WriteOnly),"GUI manifest");g.write(QJsonDocument(gui).toJson());
    }
    // Different measured illumination fields for R0/R90. Correction must use the
    // matching phase, preserve specimen detail, and agree in display/full TIFF.
    for(int phase=0;phase<2;++phase){
        cv::Mat flat(h,w,CV_16U);
        for(int y=0;y<h;++y)for(int x=0;x<w;++x){double nx=2.*x/(w-1)-1,ny=2.*y/(h-1)-1;
            flat.at<unsigned short>(y,x)=cv::saturate_cast<unsigned short>(30000*std::exp(-(phase?0.3:0.5)*nx*nx-0.6*ny*ny+0.1*phase*nx));}
        QString name=phase?"R90":"R0";cv::Mat storedFlat;cv::flip(flat,storedFlat,-1);
        require(writeImageFile(flats[name].toObject()["FILE"].toString(),storedFlat),"shaded flat");
        for(auto v:tiles){auto t=v.toObject();if(t["PHASE"].toString()!=name)continue;
            int ix=t["X_INDEX"].toInt(),iz=t["Z_INDEX"].toInt();cv::Mat src=raw(cv::Rect(sceneOrigin(phase,ix,iz),cv::Size(w,h))),shaded(h,w,CV_16U);
            for(int y=0;y<h;++y)for(int x=0;x<w;++x)shaded.at<unsigned short>(y,x)=cv::saturate_cast<unsigned short>(src.at<unsigned short>(y,x)*flat.at<unsigned short>(y,x)/30000.);
            cv::flip(shaded,shaded,-1);
            require(writeImageFile(t["FILE"].toString(),shaded),"shaded specimen");}
    }
    auto corrected=stitchProjectionPreview(path,manifest,0,true,cancel);
    for(int phase=0;phase<2;++phase){const auto& m=corrected.maps[phase];auto c=m.report.value("FLAT_CORRECTION").toObject();
        require(c.value("APPLIED").toBool(),"Flat correction applied");
        auto firstTile=m.report.value("TILES").toArray()[0].toObject();
        auto out=readImageFile(QDir(corrected.outputDirectory).filePath(phase?"R90_overview.tif":"R0_overview.tif"));
        double error=0;int samples=0;const double referenceScale=c["MEAN"].toDouble()/30000.;
        for(int y=12;y<out.rows-12;y+=3)for(int x=12;x<out.cols-12;x+=3){
            int gx=cvRound(250+x-firstTile.value("X_PX").toDouble()),gy=cvRound(220+y-firstTile.value("Y_PX").toDouble());
            error+=std::abs(double(out.at<unsigned short>(y,x))/(raw.at<unsigned short>(gy,gx)*referenceScale)-1.);++samples;}
        std::cout<<"Flat corrected relative MAE: "<<error/samples<<'\n';
        require(error/samples<0.005,"Measured flat removes shading across overlap/interior");
        cv::Mat outFloat;out.convertTo(outFloat,CV_32F);require(cv::norm(outFloat,m.image,cv::NORM_INF)<2.,"Display and full-resolution use same flat correction");
    }
    auto missingFlat=manifest;missingFlat.remove("FLATS");bool rejected=false;
    try{stitchProjectionPreview(path,missingFlat,0,false,cancel);}catch(...){rejected=true;}require(rejected,"Missing flat must fail explicitly");
    cv::Mat boundary(100,100,CV_16U,cv::Scalar(1024));
    boundary.row(0).setTo(65535);
    require(previewFlatIsDark(boundary),"Exactly 99 percent dark must stop");
    boundary.at<unsigned short>(1,0)=1025;
    require(!previewFlatIsDark(boundary),"More than one percent lit must continue");
    for(int kind=0;kind<4;++kind){cv::Mat invalid(kind==0?h-1:h,w,kind==3?CV_8U:CV_16U,cv::Scalar(kind==1?0:kind==2?500:20000));
        if(kind==2)invalid.at<unsigned short>(0,0)=65535;
        require(writeImageFile(flats["R0"].toObject()["FILE"].toString(),invalid),"invalid flat");rejected=false;
        try{stitchProjectionPreview(path,manifest,0,false,cancel);}catch(...){rejected=true;}require(rejected,"Reject wrong dimensions/type or near-dark flat");}
    auto single=manifest;single["TILES"]=QJsonArray{tiles[4]};
    single["X90_COUNT"]=1;single["Z_COUNT"]=1;
    const auto flatPath=flats["R90"].toObject()["FILE"].toString();
    cv::Mat clipped(h,w,CV_16U,cv::Scalar(20000));
    clipped.at<unsigned short>(30,40)=0;
    clipped.at<unsigned short>(31,41)=65535;
    require(writeImageFile(flatPath,clipped),"write clipped flat");
    auto preview=stitchProjectionPreview(path,single,0,true,cancel);
    cv::Mat source=readImageFile(tiles[4].toObject()["FILE"].toString()),orientedSource;
    cv::flip(source,orientedSource,-1);
    auto disk=readImageFile(QDir(preview.outputDirectory).filePath("R90_overview.tif"));
    require(cv::checkRange(preview.maps[1].image),"Correction is finite");
    const cv::Point zeroFlat(w-1-40,h-1-30),clippedFlat(w-1-41,h-1-31);
    require(std::abs(preview.maps[1].image.at<float>(zeroFlat.y,zeroFlat.x)-orientedSource.at<unsigned short>(zeroFlat.y,zeroFlat.x))<0.1
            &&disk.at<unsigned short>(zeroFlat.y,zeroFlat.x)==orientedSource.at<unsigned short>(zeroFlat.y,zeroFlat.x),"Zero flat leaves pixel unchanged");
    require(std::abs(preview.maps[1].image.at<float>(clippedFlat.y,clippedFlat.x)-orientedSource.at<unsigned short>(clippedFlat.y,clippedFlat.x)*cv::mean(clipped)[0]/65535.)<0.1,
            "Clipped flat permits finite correction");
    require(cv::norm(clipped,readImageFile(flatPath),cv::NORM_INF)==0,"Preserve original flat");
    clipped.setTo(65535);
    require(writeImageFile(flatPath,clipped),"write fully clipped flat");
    require(!stitchProjectionPreview(path,single,0,false,cancel).maps[1].image.empty(),"Clipping alone must not stop preview");
    for(const auto& phase:{QString("R0"),QString("R90")})require(writeImageFile(flats[phase].toObject()["FILE"].toString(),cv::Mat(h,w,CV_16U,cv::Scalar(30000))),"restore flat");
    // Weak texture must not be forced into a confident match.
    for(auto v:tiles)require(writeImageFile(v.toObject().value("FILE").toString(),cv::Mat(h,w,CV_16U,cv::Scalar(500))),"blank tiles");
    auto blank=stitchProjectionPreview(path,manifest,0,false,cancel);
    for(int phase=0;phase<2;++phase){
        const auto& report=blank.maps[phase].report;
        auto positions=report["TILES"].toArray();
        require(report["REGISTERED_EDGES"].toInt()==0,"Blank texture produced a spurious match");
        require(std::abs(positions[1].toObject()["X_PX"].toDouble()-positions[0].toObject()["X_PX"].toDouble()+dx)<1e-6,
                "Blank texture changed horizontal direction");
        require(std::abs(positions[3].toObject()["Y_PX"].toDouble()-positions[0].toObject()["Y_PX"].toDouble()-dz)<1e-6,
                "Blank texture changed vertical direction");
    }
    // X0 and X90 are each measured at their own reference angle. With a
    // common starting offset their projected step has the same cosine.
    for (double start : {60., 90., 120.}) {
        auto tilted = manifest;
        tilted["BEGINNING_ANGLE_DEG"] = start;
        const double projected = start == 60 ? .5 : start == 90 ? 0 : -.5;
        const auto maps = stitchProjectionPreview(path,tilted,0,false,cancel).maps;
        for (int phase = 0; phase < 2; ++phase) {
            const auto p = maps[phase].report["TILES"].toArray();
            const double shift = p[1].toObject()["X_PX"].toDouble() - p[0].toObject()["X_PX"].toDouble();
            require(std::abs(shift + dx * projected) < 1e-6, "Wrong off-axis preview displacement");
            require(std::abs(p[3].toObject()["Y_PX"].toDouble()-p[0].toObject()["Y_PX"].toDouble()-dz)<1e-6,
                    "Start angle affected preview Z");
            if (projected == 0) require(maps[phase].report["WIDTH"].toInt() == w, "Phantom preview column");
        }
    }
    cancel=true;bool stopped=false;try{stitchProjectionPreview(path,manifest,0,false,cancel);}catch(...){stopped=true;}require(stopped,"Cancellation");
    std::cout<<"PASS: projection preview directions, loop optimization, TIFF export, blank fallback, cancellation\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
