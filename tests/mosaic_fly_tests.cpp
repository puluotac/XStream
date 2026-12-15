#include "core/acq/ContinuousFrameRouter.h"
#include "core/io/ImageFileIo.h"
#include <QCoreApplication>
#include <QTemporaryDir>
#include <QDir>
#include <iostream>
#include <stdexcept>
#include <cmath>
using namespace ct;
static void require(bool value, const char* message) { if (!value) throw std::runtime_error(message); }
int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    try {
        AppConfig config = AppConfig::defaults();
        config.ctAcquisitionUi.mosaicFormalScanMode = 1;
        config.ctAcquisitionUi.mosaicStepFlatGap = 200;
        config.ctAcquisitionUi.mosaicFlyFlatCount = 3;
        const auto restored = AppConfig::fromJsonObject(config.toJsonObject());
        require(restored.ctAcquisitionUi.mosaicFormalScanMode == 1
            && restored.ctAcquisitionUi.mosaicStepFlatGap == 200
            && restored.ctAcquisitionUi.mosaicFlyFlatCount == 3, "Session roundtrip");
        for (int n : {1, 8, 32, 1080}) for (bool reverse : {false, true}) {
            QTemporaryDir dir;
            require(dir.isValid(), "Temporary directory");
            CtAcquisitionSettings motion;
            motion.logicalBeginningAngleDeg = 23.5;
            motion.beginningAngleDeg = 23.5 + (reverse ? 180 : 0);
            motion.reverseAngle = reverse; motion.flyLeadAngleDeg = 4.25;
            const double start = ctFlyLeadStart(motion), end = ctFlySweepEnd(motion);
            require(std::abs(start - (reverse ? 207.75 : 19.25)) < 1e-9, "Lead direction");
            require(std::abs(end - (reverse ? 19.25 : 207.75)) < 1e-9, "Sweep direction");
            CtTiffWriter writer; writer.configure(2, n+4); writer.start();
            ContinuousFrameRouter router;
            ContinuousFrameRouteSettings route;
            route.savePath = dir.path(); route.flyScan = true; route.autoCor = true;
            route.reverseAngle = reverse; route.projectionCount = n; route.padding = 7;
            route.extension = "tif"; route.previewEnabled = false;
            route.alignment180Path = dir.filePath("alignment180.tif");
            router.configure(route, &writer); router.start();
            QVector<ContinuousFrameMetadata> metadata; bool complete=false, saved=false;
            QObject::connect(&router, &ContinuousFrameRouter::frameBatchFinished,
                [&](const auto& frames, bool ok, const auto&) { metadata=frames;complete=ok; });
            QObject::connect(&writer, &CtTiffWriter::finished, [&](bool ok,const auto&){saved=ok;});
            for(int k=0;k<=n;++k) {
                CameraFrame f; f.logicalIndex=k; f.deviceFrameNumber=100+7*k;
                f.bofTimestampNs=1000000LL+12000000LL*7*k;
                // Encode the physical angular grid index, independently of routing.
                f.image=cv::Mat(8,8,CV_16U,cv::Scalar(reverse ? n-k : k));
                f.width=8;f.height=8;f.cvType=CV_16U;f.strideBytes=16;
                QString error;require(router.submitContinuousFrame(f,&error), "Frame submit");
            }
            router.continuousCaptureFinished(true,"complete");writer.finish();
            require(complete && saved && metadata.size()==n+1,"Complete stream/writer");
            for(int i=1;i<=n;++i) {
                auto image=readImageFile(dir.filePath(QString("Tomo_%1.tif").arg(i,7,10,QLatin1Char('0'))));
                require(!image.empty() && image.at<unsigned short>(0,0)==i-1,"Angle-to-file mapping");
            }
            auto cor=readImageFile(route.alignment180Path);
            require(!cor.empty() && cor.at<unsigned short>(0,0)==n,"180 reference");
            const auto& zero=metadata[reverse ? n : 0];
            const auto& endpoint=metadata[reverse ? 0 : n];
            require(endpoint.cor180 && zero.fileIndex==1
                && endpoint.deviceFrameNumber-zero.deviceFrameNumber==(reverse?-1:1)*n*7,"Signed endpoint interval");
            require(QDir(dir.path()).entryList({"*.tif"},QDir::Files).size()==n+1,"Exact saved count");
        }
        QVector<CtFlatGroup> flats{{"start",0,1,2,1000},{"interval",3,3,2,1000},
            {"interval",6,5,2,1000},{"end",8,7,2,1000}};
        const auto forwardFlats=ctLogicalFlatGroups(flats,8,false);
        const auto reverseFlats=ctLogicalFlatGroups(flats,8,true);
        require(forwardFlats[0].firstFlatIndex==1 && forwardFlats[1].afterProjectionCount==3,
            "Forward flats preserved");
        require(reverseFlats[0].afterProjectionCount==0 && reverseFlats[0].firstFlatIndex==7
            && reverseFlats[1].afterProjectionCount==2 && reverseFlats[1].firstFlatIndex==5
            && reverseFlats[2].afterProjectionCount==5 && reverseFlats[2].firstFlatIndex==3
            && reverseFlats[3].afterProjectionCount==8 && reverseFlats[3].firstFlatIndex==1,
            "Reverse intermediate flats follow logical projection order");
        // Reject missing, duplicated, out-of-order and early-ended streams before accepting a tile.
        for(int invalidIndex : {0,2,9}) {
            QTemporaryDir dir;CtTiffWriter writer;writer.configure(1,16);writer.start();
            ContinuousFrameRouter router;ContinuousFrameRouteSettings route;
            route.savePath=dir.path();route.flyScan=true;route.autoCor=true;route.reverseAngle=true;
            route.projectionCount=8;route.previewEnabled=false;route.alignment180Path=dir.filePath("alignment180.tif");
            router.configure(route,&writer);router.start();
            CameraFrame f;f.image=cv::Mat(8,8,CV_16U,cv::Scalar(7));f.logicalIndex=0;
            QString error;require(router.submitContinuousFrame(f,&error),"First frame");
            f.logicalIndex=invalidIndex;
            require(!router.submitContinuousFrame(f,&error) && !error.isEmpty(),"Invalid stream rejected");
            bool ok=true;QObject::connect(&router,&ContinuousFrameRouter::frameBatchFinished,
                [&](const auto&,bool success,const auto&){ok=success;});
            router.continuousCaptureFinished(true,"early end");writer.finish();
            require(!ok,"Truncated sweep rejected");
        }
        std::cout << "PASS: bidirectional Fly TIFF routing 1/8/32/1080, signed endpoints, motion, settings, invalid streams\n";
        return 0;
    } catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
}
