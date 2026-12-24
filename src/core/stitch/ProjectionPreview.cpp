#include "core/stitch/ProjectionPreview.h"
#include "core/common/SliceGeometry.h"
#include "core/io/ImageFileIo.h"
#include <QDir>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QSaveFile>
#include <QDataStream>
#include <QDateTime>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>
#include <map>
#include <iostream>

namespace ct { namespace {
void check(const std::atomic_bool& stop) { if (stop.load()) throw std::runtime_error("Preview stitching cancelled."); }
struct Tile { QString file; int id=0, ix=0, iz=0, height=0; cv::Point2d motor, nominal, pos; cv::Mat small; };
struct Edge { int a=0,b=0; cv::Point2d delta; double score=0,residual=0; bool accepted=false; };
struct Match { cv::Point2d delta; double score=0; bool valid=false; };
// Estimate B's origin in A's coordinates. Search only the predicted overlap.
Match match(const cv::Mat& a,const cv::Mat& b,cv::Point2d predicted,int radius) {
    Match result;result.delta=predicted;
    const int dx=cvRound(predicted.x),dy=cvRound(predicted.y);
    cv::Rect overlap=cv::Rect(0,0,a.cols,a.rows)&cv::Rect(dx,dy,b.cols,b.rows);
    if(overlap.width<2*radius+24 || overlap.height<2*radius+24)return result;
    cv::Rect templ(overlap.x-dx+radius,overlap.y-dy+radius,overlap.width-2*radius,overlap.height-2*radius);
    // Limit large overlaps; preserve a meaningful patch without excessive NCC cost.
    if(templ.width>768){templ.x+=(templ.width-768)/2;templ.width=768;}
    if(templ.height>768){templ.y+=(templ.height-768)/2;templ.height=768;}
    cv::Rect search(templ.x+dx-radius,templ.y+dy-radius,templ.width+2*radius,templ.height+2*radius);
    cv::Mat patch=b(templ),scores;
    cv::Scalar mean,sd;cv::meanStdDev(patch,mean,sd);
    if(sd[0]<std::max(1e-3,std::abs(mean[0])*0.002))return result;
    // Phase correlation supplies an independent coarse consistency check.
    cv::Mat window;cv::createHanningWindow(window,patch.size(),CV_32F);
    double response=0;auto phase=cv::phaseCorrelate(a(cv::Rect(templ.x+dx,templ.y+dy,templ.width,templ.height)).clone(),patch.clone(),window,&response);
    // Registration uses local structure, not illumination gradients (flat correction precedes registration and fusion).
    cv::Mat structureA,structureB,smooth,denoised;
    if(radius<=6)cv::GaussianBlur(a(search),denoised,cv::Size(),1.0);else denoised=a(search);
    cv::GaussianBlur(denoised,smooth,cv::Size(),radius<=6?5:3);structureA=denoised-smooth;
    if(radius<=6)cv::GaussianBlur(patch,denoised,cv::Size(),1.0);else denoised=patch;
    cv::GaussianBlur(denoised,smooth,cv::Size(),radius<=6?5:3);structureB=denoised-smooth;
    cv::matchTemplate(structureA,structureB,scores,cv::TM_CCOEFF_NORMED);
    double peak=0;cv::Point loc;cv::minMaxLoc(scores,nullptr,&peak,nullptr,&loc);
    cv::Mat other=scores.clone();cv::rectangle(other,cv::Rect(std::max(0,loc.x-2),std::max(0,loc.y-2),
        std::min(scores.cols-std::max(0,loc.x-2),5),std::min(scores.rows-std::max(0,loc.y-2),5)),cv::Scalar(-1),cv::FILLED);
    double second=-1;cv::minMaxLoc(other,nullptr,&second);
    result.score=peak;
    if(qEnvironmentVariableIsSet("CT_PROJECTION_MATCH_DIAG")) std::cerr << "match " << dx << "," << dy << " r=" << radius << " peak=" << peak << " second=" << second << " loc=" << loc << " phase=" << phase << " response=" << response << "\n";
    if(peak<0.65 || peak-second<0.015 || loc.x==0 || loc.y==0 || loc.x==scores.cols-1 || loc.y==scores.rows-1)return result;
    auto sub=[](float l,float c,float r){double d=l-2*c+r;return std::abs(d)<1e-9?0.:std::clamp(0.5*(l-r)/d,-0.5,0.5);};
    cv::Point2d shift(loc.x-radius+sub(scores.at<float>(loc.y,loc.x-1),scores.at<float>(loc.y,loc.x),scores.at<float>(loc.y,loc.x+1)),
        loc.y-radius+sub(scores.at<float>(loc.y-1,loc.x),scores.at<float>(loc.y,loc.x),scores.at<float>(loc.y+1,loc.x)));
    if(response>0.15 && cv::norm(shift+phase)>4.0)return result;
    result.delta=cv::Point2d(dx,dy)+shift;result.score=peak;result.valid=true;return result;
}
void optimize(std::vector<Tile>& tiles,std::vector<Edge>& edges) {
    if(tiles.empty())return;
    for(auto& t:tiles)t.pos=t.nominal;
    // Sparse robust least squares via coordinate relaxation; mechanical positions are weak priors.
    std::vector<std::vector<int>> incident(tiles.size());
    for(int i=0;i<int(edges.size());++i)if(edges[i].accepted){incident[edges[i].a].push_back(i);incident[edges[i].b].push_back(i);}
    for(int pass=0;pass<160;++pass){double movement=0;
        for(int i=1;i<int(tiles.size());++i){cv::Point2d sum=tiles[i].nominal*0.002;double wsum=0.002;
            for(int ei:incident[i]){auto& e=edges[ei];double residual=cv::norm(tiles[e.b].pos-tiles[e.a].pos-e.delta);
                double w=e.score*std::min(1.,2./std::max(0.01,residual));
                sum+=(i==e.b?tiles[e.a].pos+e.delta:tiles[e.b].pos-e.delta)*w;wsum+=w;}
            auto next=sum/wsum;movement=std::max(movement,cv::norm(next-tiles[i].pos));tiles[i].pos=next;
        }if(movement<1e-4)break;
    }
    for(auto& e:edges)if(e.accepted)e.residual=cv::norm(tiles[e.b].pos-tiles[e.a].pos-e.delta);
}
cv::Mat flatCorrect(const cv::Mat& raw,const cv::Mat& gain) {
    cv::Mat corrected;raw.convertTo(corrected,CV_32F);cv::multiply(corrected,gain,corrected);return corrected;
}
void blend(cv::Mat& sum,cv::Mat& weights,const cv::Mat& image,cv::Point2d position){
    // Only process the source rows/columns intersecting this output band.
    int x0=std::max(0,int(std::floor(-position.x))-1),y0=std::max(0,int(std::floor(-position.y))-1);
    int x1=std::min(image.cols,int(std::ceil(sum.cols-position.x))+1),y1=std::min(image.rows,int(std::ceil(sum.rows-position.y))+1);
    if(x1<=x0||y1<=y0)return;
    cv::Rect source(x0,y0,x1-x0,y1-y0);cv::Mat part;image(source).convertTo(part,CV_32F);
    cv::Mat mask(source.size(),CV_32F);double band=std::max(1.,std::min(image.cols,image.rows)*0.15);
    for(int y=0;y<mask.rows;++y)for(int x=0;x<mask.cols;++x)
        mask.at<float>(y,x)=float(std::min({1.,(x+x0+1)/band,(image.cols-x-x0)/band,(y+y0+1)/band,(image.rows-y-y0)/band}));
    cv::Mat weighted=part.mul(mask);position+=cv::Point2d(x0,y0);
    cv::Rect roi(int(std::floor(position.x)),int(std::floor(position.y)),part.cols+2,part.rows+2);
    roi&=cv::Rect(0,0,sum.cols,sum.rows);if(roi.empty())return;
    cv::Mat transform=(cv::Mat_<double>(2,3)<<1,0,position.x-roi.x,0,1,position.y-roi.y),warped,wm;
    cv::warpAffine(weighted,warped,transform,roi.size(),cv::INTER_LINEAR,cv::BORDER_CONSTANT);
    cv::warpAffine(mask,wm,transform,roi.size(),cv::INTER_LINEAR,cv::BORDER_CONSTANT);
    sum(roi)+=warped;weights(roi)+=wm;
}
cv::Mat normalized(const cv::Mat& sum,const cv::Mat& weights){cv::Mat out;cv::divide(sum,cv::max(weights,1e-8),out);return out;}
// Stream 16-bit TIFF rows with a bounded 256 MiB source cache and a 512-row output band.
void saveMap(const QString& path,const std::vector<Tile>& tiles,cv::Point2d origin,cv::Size size,const cv::Mat& gain,bool rotate180,const std::atomic_bool& cancel){
    quint64 bytes=quint64(size.width)*size.height*2;
    if(bytes>std::numeric_limits<quint32>::max()-4096)throw std::runtime_error("Preview map exceeds classic TIFF 4 GiB limit; reduce grid size.");
    QSaveFile file(path);if(!file.open(QIODevice::WriteOnly))throw std::runtime_error("Cannot open overview TIFF.");
    QDataStream stream(&file);stream.setByteOrder(QDataStream::LittleEndian);
    constexpr quint16 count=11;constexpr quint32 offset=8+2+12*count+4;
    stream<<quint16(0x4949)<<quint16(42)<<quint32(8)<<count;
    auto tag=[&](quint16 id,quint16 type,quint32 value){stream<<id<<type<<quint32(1)<<value;};
    tag(256,4,size.width);tag(257,4,size.height);tag(258,3,16);tag(259,3,1);tag(262,3,1);
    tag(273,4,offset);tag(277,3,1);tag(278,4,size.height);tag(279,4,quint32(bytes));tag(284,3,1);tag(339,3,1);stream<<quint32(0);
    if(stream.status()!=QDataStream::Ok)throw std::runtime_error("Cannot write TIFF header.");
    std::map<QString,cv::Mat> cache;size_t cacheBytes=0;
    const int bandRows=std::max(1,std::min(512,int((64ULL*1024*1024)/(size_t(size.width)*12))));
    for(int y=0;y<size.height;y+=bandRows){check(cancel);int h=std::min(bandRows,size.height-y);
        cv::Mat sum(h,size.width,CV_32F,cv::Scalar(0)),weights=sum.clone();
        for(const auto& t:tiles){auto pos=t.pos-origin-cv::Point2d(0,y);
            if(pos.y>=h || pos.y+t.height+2<0)continue;
            check(cancel);cv::Mat raw;auto cached=cache.find(t.file);
            if(cached!=cache.end())raw=cached->second;
            else {raw=readImageFile(t.file);if(raw.empty())throw std::runtime_error("Cannot read source tile during export.");
                if(rotate180){cv::Mat oriented;cv::flip(raw,oriented,-1);raw=std::move(oriented);}
                raw=flatCorrect(raw,gain);
                size_t bytes=raw.total()*raw.elemSize();
                if(cacheBytes+bytes<=256ULL*1024*1024){cache[t.file]=raw;cacheBytes+=bytes;}}
            if(pos.y+raw.rows<0)continue;
            blend(sum,weights,raw,pos);
        }
        cv::Mat out;normalized(sum,weights).convertTo(out,CV_16U);
        if(file.write(reinterpret_cast<const char*>(out.data),qint64(out.total()*2))!=qint64(out.total()*2))throw std::runtime_error("Overview TIFF write failed (disk full?).");
    }
    check(cancel);if(!file.commit())throw std::runtime_error("Cannot commit overview TIFF.");
}
}
bool previewFlatIsDark(const cv::Mat& flat)
{
    // Use the same 16-bit dark level as the Kinetix beam check. Isolated
    // hot pixels cannot turn a dark exposure into a valid flat.
    constexpr int darkLevel = 1024;
    return flat.empty() || flat.type()!=CV_16UC1 ||
           size_t(cv::countNonZero(flat > darkLevel)) <= flat.total()/100;
}

ProjectionPreviewResult stitchProjectionPreview(const QString& manifestPath,const QJsonObject& manifest,double fallbackPixelUm,
    bool saveFullResolution,const std::atomic_bool& cancel,const std::function<void(int,const ProjectionMap&)>& progress){
    if(manifest.value("TYPE").toString()!="CT_STREAM_MOSAIC_PREVIEW")throw std::runtime_error("Select a projection preview manifest, not a formal CT manifest.");
    const double pixel=manifest.value("PIXEL_UM").toDouble(fallbackPixelUm);
    if(!std::isfinite(pixel)||pixel<=0)throw std::runtime_error("Effective pixel size is missing; set pixel size on the left Mosaic acquisition page before importing this older preview.");
    const int width=manifest.value("ACTUAL_IMAGE_WIDTH").toInt(manifest.value("IMAGE_WIDTH").toInt());
    const int height=manifest.value("ACTUAL_IMAGE_HEIGHT").toInt(manifest.value("IMAGE_HEIGHT").toInt());
    if(width<=0||height<=0)throw std::runtime_error("Preview dimensions are invalid.");
    const int totalTiles=std::max(1,int(manifest.value("TILES").toArray().size()));
    const double scale=std::min({1.,768./std::max(width,height),std::sqrt((256.*1024*1024)/(double(totalTiles)*width*height*4))});
    ProjectionPreviewResult result;QDir root(QFileInfo(manifestPath).absolutePath());
    for(int phase=0;phase<2;++phase){check(cancel);const QString name=phase?"R90":"R0",axis=phase?"X90":"X0";
        double xstart=manifest.value(axis+"_START_UM").toDouble(),xstep=manifest.value(axis+"_STEP_UM").toDouble();
        double zstart=manifest.value("Z_START_UM").toDouble(),zstep=manifest.value("Z_STEP_UM").toDouble();
        int nx=manifest.value(axis+"_COUNT").toInt(1),nz=manifest.value("Z_COUNT").toInt(1);
        if(nx<1||nz<1||qint64(nx)*nz>10000 || (nx>1&&std::abs(xstep)<1e-9)||(nz>1&&std::abs(zstep)<1e-9))throw std::runtime_error("Invalid preview grid/steps.");
        bool hasTiles=false;for(auto v:manifest.value("TILES").toArray()){auto t=v.toObject();if(t.value("PHASE").toString()==name&&t.value("COMPLETED").toBool())hasTiles=true;}
        if(!hasTiles)continue;
        auto flatRecord=manifest.value("FLATS").toObject().value(name).toObject();
        if(!flatRecord.value("COMPLETED").toBool())throw std::runtime_error((name+" preview flat is missing/incomplete; acquire a new preview with flats.").toStdString());
        QString flatPath=flatRecord.value("FILE").toString();if(QDir::isRelativePath(flatPath))flatPath=root.filePath(flatPath);
        auto flat=readImageFile(flatPath);
        const bool rotate180 = true; // BL13HB ORCA TIFFs for both projection directions are rotated 180 degrees.
        if(rotate180){cv::Mat oriented;cv::flip(flat,oriented,-1);flat=std::move(oriented);}
        if(flat.type()!=CV_16UC1||flat.cols!=width||flat.rows!=height)throw std::runtime_error((name+" flat is missing or has incompatible dimensions/type.").toStdString());
        if(previewFlatIsDark(flat))throw std::runtime_error((name+" preview flat is nearly dark (at least 99% at or below 1024). Check beam and exposure.").toStdString());
        const double flatMean=cv::mean(flat)[0];
        cv::Mat gain;
        flat.convertTo(gain,CV_32F);
        // A zero denominator has no measured gain. Leave that projection
        // pixel unchanged. A clipped, nonzero flat is still a finite divisor.
        gain.setTo(flatMean,flat==0);
        cv::divide(flatMean,gain,gain);
        QJsonObject flatReport{{"APPLIED",true},{"FILE",QDir(root).relativeFilePath(flatPath)},{"MEAN",flatMean},{"METHOD","projection / flat * mean(flat); no dark"}};
        std::vector<Tile> tiles;
        for(const auto& v:manifest.value("TILES").toArray()){auto o=v.toObject();if(o.value("PHASE").toString()!=name||!o.value("COMPLETED").toBool())continue;
            Tile t;t.height=height;t.id=o.value("INDEX").toInt();t.file=o.value("FILE").toString();if(QDir::isRelativePath(t.file))t.file=root.filePath(t.file);
            if(!QFileInfo::exists(t.file)){auto local=root.filePath(name+"/"+QFileInfo(t.file).fileName());if(QFileInfo::exists(local))t.file=local;}
            t.motor={(o.value(axis+"_UM").toDouble()-xstart)/pixel,(o.value("Z_UM").toDouble()-zstart)/pixel};
            t.ix=o.value("X_INDEX").toInt(nx==1?0:int(std::llround(t.motor.x*pixel/xstep)));
            t.iz=o.value("Z_INDEX").toInt(nz==1?0:int(std::llround(t.motor.y*pixel/zstep)));
            if(t.ix<0||t.ix>=nx||t.iz<0||t.iz>=nz)throw std::runtime_error("Tile index is outside preview grid.");
            check(cancel);auto raw=readImageFile(t.file);if(raw.cols!=width||raw.rows!=height||raw.type()!=CV_16UC1)throw std::runtime_error("Preview tile missing, inconsistent size, or not grayscale uint16.");
            if(rotate180){cv::Mat oriented;cv::flip(raw,oriented,-1);raw=std::move(oriented);}
            cv::Mat resized;cv::resize(flatCorrect(raw,gain),resized,cv::Size(cvRound(width*scale),cvRound(height*scale)),0,0,cv::INTER_AREA);resized.convertTo(t.small,CV_32F);tiles.push_back(std::move(t));
        }
        if(tiles.empty())continue;
        std::vector<std::pair<int,int>> neighbors;
        for(int i=0;i<int(tiles.size());++i)for(int j=i+1;j<int(tiles.size());++j)
            if(std::abs(tiles[i].ix-tiles[j].ix)+std::abs(tiles[i].iz-tiles[j].iz)==1)neighbors.emplace_back(i,j);
        // BL13HB preview placement follows the measured camera-coordinate
        // directions. At R0, +X0 moves a feature right. At R90, +X90 moves
        // it left. +Z moves a feature down. Tile origins move opposite to
        // those feature shifts. Keep this preview calibration local because
        // the formal CT mosaic still uses its separate BL16U2 calibration.
        const double startDeg = manifest.value("BEGINNING_ANGLE_DEG").toDouble();
        const double cosine = sliceGeometry::detectorDirectionAtDegrees(startDeg).x;
        const double projected = std::abs(cosine) < 1e-12 ? 0. : cosine;
        constexpr double x0TilePlacementPerMotor = -1.;
        constexpr double x90TilePlacementPerMotor = -1.;
        constexpr double zTilePlacementPerMotor = +1.;
        const double sx = (phase ? x90TilePlacementPerMotor : x0TilePlacementPerMotor) * projected;
        const double sz = zTilePlacementPerMotor;
        for(auto& t:tiles){t.nominal={t.motor.x*sx,t.motor.y*sz};t.pos=t.nominal;}
        auto render=[&](const std::vector<Edge>& edges,bool refined){double minx=std::min(0.,(nx-1)*xstep/pixel*sx),miny=std::min(0.,(nz-1)*zstep/pixel*sz);
            double maxx=std::max(0.,(nx-1)*xstep/pixel*sx)+width,maxy=std::max(0.,(nz-1)*zstep/pixel*sz)+height;
            for(const auto& t:tiles){minx=std::min(minx,t.pos.x);miny=std::min(miny,t.pos.y);maxx=std::max(maxx,t.pos.x+width);maxy=std::max(maxy,t.pos.y+height);}
            cv::Point2d origin(std::floor(minx),std::floor(miny));double w=std::ceil(maxx)-origin.x,h=std::ceil(maxy)-origin.y;
            if(!std::isfinite(w)||!std::isfinite(h)||w<=0||h<=0||w>1000000||h>1000000)throw std::runtime_error("Preview canvas size is invalid.");
            double ds=std::min(scale,2048./std::max(w,h));cv::Size canvas(std::max(1,int(std::ceil(w*ds))),std::max(1,int(std::ceil(h*ds))));
            cv::Mat sum(canvas,CV_32F,cv::Scalar(0)),weights=sum.clone();QJsonArray records,edgeRecords;int accepted=0,uncertain=0;
            for(const auto& t:tiles){cv::Mat image;cv::resize(t.small,image,cv::Size(std::max(1,cvRound(width*ds)),std::max(1,cvRound(height*ds))),0,0,cv::INTER_AREA);blend(sum,weights,image,(t.pos-origin)*ds);
                records.append(QJsonObject{{"INDEX",t.id},{"X_INDEX",t.ix},{"Z_INDEX",t.iz},{"X_PX",t.pos.x-origin.x},{"Y_PX",t.pos.y-origin.y},{"FILE",QDir(root).relativeFilePath(t.file)}});}
            for(const auto& e:edges){if(e.accepted)++accepted;if(!e.accepted||e.residual>1)++uncertain;
                edgeRecords.append(QJsonObject{{"A",tiles[e.a].id},{"B",tiles[e.b].id},{"ACCEPTED",e.accepted},{"NCC",e.score},{"RESIDUAL_PX",e.residual}});}
            ProjectionMap map;map.image=normalized(sum,weights);map.report={{"PHASE",name},{"PIXEL_UM",pixel},{"WIDTH",int(w)},{"HEIGHT",int(h)},
                {"DISPLAY_SCALE",ds},{"TILE_WIDTH",width},{"TILE_HEIGHT",height},{"CAPTURED",int(tiles.size())},{"PLANNED",nx*nz},
                {"DIRECTION_SOURCE","BL13HB-measured-image-directions"},
                {"IMAGE_ORIENTATION",rotate180?"rotated-180":"unchanged"},
                {"X0_TILE_PLACEMENT_PER_MOTOR",x0TilePlacementPerMotor},
                {"X90_TILE_PLACEMENT_PER_MOTOR",x90TilePlacementPerMotor},
                {"Z_TILE_PLACEMENT_PER_MOTOR",zTilePlacementPerMotor},
                {"FLAT_CORRECTION",flatReport},{"REGISTERED_EDGES",accepted},{"UNCERTAIN_EDGES",uncertain},{"REFINED",refined},{"TILES",records},{"EDGES",edgeRecords}};
            return std::make_pair(map,origin);
        };
        auto initial=render({},false);if(progress)progress(phase,initial.first);
        std::vector<Edge> edges;
        for(auto [a,b]:neighbors){check(cancel);Edge e;e.a=a;e.b=b;e.delta=tiles[b].nominal-tiles[a].nominal;
            auto coarse=match(tiles[a].small,tiles[b].small,e.delta*scale,12);
            if(coarse.valid){auto ra=readImageFile(tiles[a].file),rb=readImageFile(tiles[b].file);
                if(rotate180){cv::Mat oa,ob;cv::flip(ra,oa,-1);cv::flip(rb,ob,-1);ra=std::move(oa);rb=std::move(ob);}
                cv::Mat fa,fb;fa=flatCorrect(ra,gain);fb=flatCorrect(rb,gain);
                auto fine=match(fa,fb,coarse.delta/scale,6);if(fine.valid){e.delta=fine.delta;e.score=fine.score;e.accepted=true;}}
            edges.push_back(e);
        }
        optimize(tiles,edges);
        bool rejected=false;for(auto& e:edges)if(e.accepted&&e.residual>3){e.accepted=false;rejected=true;}
        if(rejected)optimize(tiles,edges);
        auto final=render(edges,true);result.maps[phase]=final.first;if(progress)progress(phase,final.first);
        if(saveFullResolution){if(result.outputDirectory.isEmpty()){
                result.outputDirectory=root.filePath("PreviewStitch_"+QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss_zzz"));
                if(QFileInfo::exists(result.outputDirectory)||!QDir().mkpath(result.outputDirectory))throw std::runtime_error("Cannot create new stitch output directory.");}
            QString file=QDir(result.outputDirectory).filePath(name+"_overview.tif");
            saveMap(file,tiles,final.second,{final.first.report.value("WIDTH").toInt(),final.first.report.value("HEIGHT").toInt()},gain,rotate180,cancel);
        }
    }
    if(saveFullResolution&&!result.outputDirectory.isEmpty()){
        QJsonObject report{{"TYPE","CT_STREAM_PROJECTION_STITCH"},{"VERSION",1},{"SOURCE_MANIFEST",manifestPath},{"R0",result.maps[0].report},{"R90",result.maps[1].report}};
        QSaveFile f(QDir(result.outputDirectory).filePath("preview_stitch.json"));auto bytes=QJsonDocument(report).toJson();
        if(!f.open(QIODevice::WriteOnly)||f.write(bytes)!=bytes.size()||!f.commit())throw std::runtime_error("Cannot save stitch report.");
    }
    return result;
}
}
