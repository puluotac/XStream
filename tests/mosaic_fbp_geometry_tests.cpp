#include "core/acq/ContinuousFrameRouter.h"
#include "core/common/SliceGeometry.h"
#include "core/io/ImageFileIo.h"
#include "core/recon/IReconstructionVolume.h"
#include "core/recon/ReconstructionRuntimeCache.h"
#include "core/recon/ReconstructionWorker.h"
#include "core/stitch/Mosaic.h"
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
using namespace ct;
constexpr int width = 96, height = 32, angles = 144;
constexpr double pixel = 0.65;
constexpr double startAngle = 13.25;
struct Marker { int x, y, z; double amplitude; };
constexpr Marker markers[]{{39, 54, 16, .45}, {55, 46, 21, .75}, {42, 36, 24, .59}};

void check(bool ok, const QString &message)
{
    if (!ok) throw std::runtime_error(message.toStdString());
}

QJsonObject read(const QString &path)
{
    QFile f(path);
    check(f.open(QIODevice::ReadOnly), "Cannot read " + path);
    return QJsonDocument::fromJson(f.readAll()).object();
}

// Independent forward model. Positive X0 moves a feature right at 0 degrees,
// positive X90 moves it right at 90 degrees, and positive Z moves it up.
cv::Mat projection(int a, int dx0, int dx90, int dz)
{
    const double radians = (startAngle + 180.0 * a / angles) * std::acos(-1.0) / 180.0;
    const double centre = (width - 1) * .5;
    cv::Mat transmission(height, width, CV_16U);
    for (int row = 0; row < height; ++row)
        for (int col = 0; col < width; ++col)
        {
            double integral = 0;
            for (const auto &m : markers)
            {
                const double u = (m.x - centre + dx0) * std::cos(radians)
                               + (m.y - centre + dx90) * std::sin(radians);
                const double du = col - centre - u, dv = row - m.z + dz;
                integral += m.amplitude * std::exp(-(du * du + dv * dv) / 4.5);
            }
            transmission.at<uint16_t>(row, col) = uint16_t(std::lround(55000 * std::exp(-integral)));
        }
    return transmission;
}

void acquire(const QDir &dir, int dx0, int dx90, int dz, bool reverse)
{
    check(dir.mkpath("."), "Cannot create tile");
    check(writeImageFile(dir.filePath("Flat_0000001.tif"), cv::Mat(height, width, CV_16U, cv::Scalar(55000))),
          "Cannot create flat");
    CtTiffWriter writer;
    writer.configure(2, angles + 2);
    writer.start();
    ContinuousFrameRouter router;
    ContinuousFrameRouteSettings route;
    route.savePath = dir.path();
    route.extension = "tif";
    route.padding = 7;
    route.flyScan = route.autoCor = true;
    route.projectionCount = angles;
    route.reverseAngle = reverse;
    route.previewEnabled = false;
    route.alignment180Path = dir.filePath("alignment180.tif");
    router.configure(route, &writer);
    router.start();
    bool saved = false;
    QObject::connect(&writer, &CtTiffWriter::finished, [&](bool ok, const QString &) { saved = ok; });
    for (int i = 0; i <= angles; ++i)
    {
        CameraFrame frame;
        frame.logicalIndex = i;
        frame.image = projection(reverse ? angles - i : i, dx0, dx90, dz);
        QString error;
        check(router.submitContinuousFrame(frame, &error), "Routing failed: " + error);
    }
    router.continuousCaptureFinished(true, "complete");
    writer.finish();
    check(saved && QFile::exists(route.alignment180Path) && QFile::exists(dir.filePath("Tomo_0000001.tif")),
          "Fly projections missing");
}

void reconstruct(const QDir &dir, SaveDepth depth, bool realtime = false)
{
    AppConfig config;
    config.io.watchDir = dir.path();
    config.io.saveDir = dir.filePath(realtime ? "Live" : depth == SaveDepth::Bit32 ? "Recon" : "Single");
    config.io.reconMethod = realtime ? ReconMethod::RealTimeFBP : ReconMethod::OfflineFBP;
    config.io.correctionMode = CorrectionMode::Flat;
    config.io.saveDepth = depth;
    config.io.tiffThreads = 2;
    config.geometry.volW = width;
    config.geometry.volH = height;
    config.geometry.totalAngles = angles;
    config.geometry.angleOffsetDeg = startAngle;
    config.phase.pixelSizeUm = pixel;
    config.compute.batchSize = 24;
    config.compute.zChunkSize = 8;
    ReconstructionWorker worker(config, realtime ? std::make_shared<ReconstructionRuntimeCache>() : nullptr);
    QString failure;
    QObject::connect(&worker, &ReconstructionWorker::reconstructionFailed, [&](const QString &e) { failure = e; });
    worker.process();
    check(failure.isEmpty(), failure);
    const auto record = read(QDir(config.io.saveDir).filePath("reconstruction.json"));
    check(record["STATUS"] == "done" && record["SLICE_COORDINATE_SYSTEM"] == sliceGeometry::coordinateSystem,
          "Reconstruction did not record the raster convention");
    if (realtime)
    {
        const auto volume = worker.volumeBuffer();
        check(volume && volume->depth() == height, "Missing live reconstruction");
        for (const auto &m : markers)
        {
            const auto image = volume->downloadSlice(m.z);
            cv::Point peak;
            cv::minMaxLoc(image, nullptr, nullptr, nullptr, &peak);
            check(peak == cv::Point(m.x, m.y),
                  QString("Live FBP peak at (%1,%2), expected (%3,%4)").arg(peak.x).arg(peak.y).arg(m.x).arg(m.y));
        }
    }
}

// Each marker has its own peak in Z. At that Z it is the brightest point
// in the entire slice. Check its absolute coordinates, not the placement report.
void verify(const QDir &dir, int offsetX, int offsetY, int offsetZ, int depth, bool mosaic)
{
    for (const auto &m : markers)
    {
        const int z = m.z + offsetZ;
        const auto sliceName = [mosaic](int index) {
            return mosaic ? QString("Slice_%1.tif").arg(index + 1, 7, 10, QLatin1Char('0'))
                          : QString("Slice_%1.tiff").arg(index, 4, 10, QLatin1Char('0'));
        };
        const QString name = sliceName(z);
        const auto image = readImageFile(dir.filePath(name));
        check(image.type() == depth && cv::checkRange(image), "Invalid TIFF " + name);
        cv::Point peak;
        double maximum = 0;
        cv::minMaxLoc(image, nullptr, &maximum, nullptr, &peak);
        cv::Point2d position(peak);
        if (depth == CV_16U && maximum == 65535)
        {
            // The normal 16-bit window can clip a whole marker. minMaxLoc
            // alone returns the top left of that plateau, not its centre.
            cv::Mat labels, stats, centroids;
            const int n = cv::connectedComponentsWithStats(image == maximum, labels, stats, centroids);
            int largest = 1;
            for (int i = 2; i < n; ++i)
                if (stats.at<int>(i, cv::CC_STAT_AREA) > stats.at<int>(largest, cv::CC_STAT_AREA))
                    largest = i;
            position = {centroids.at<double>(largest, 0), centroids.at<double>(largest, 1)};
            std::cout << "16-bit peak plateau: " << stats.at<int>(largest, cv::CC_STAT_AREA)
                      << " pixels, centre " << position << '\n';
        }
        check(maximum > 0 && cv::norm(position - cv::Point2d(m.x + offsetX, m.y + offsetY)) < 0.5,
              QString("Wrong marker in %1: got (%2,%3), expected (%4,%5)")
                  .arg(dir.filePath(name)).arg(position.x).arg(position.y).arg(m.x+offsetX).arg(m.y+offsetY));
        if (depth == CV_32F)
            for (int neighbor : {z - 1, z + 1})
            {
                const auto adjacent = readImageFile(dir.filePath(sliceName(neighbor)));
                check(adjacent.type() == CV_32F && adjacent.size() == image.size() &&
                      adjacent.at<float>(peak) < maximum * .95, "Wrong marker Z in " + dir.filePath(name));
            }
    }
}

void fuse(const QDir &root, const QJsonArray &tiles, int layers)
{
    const QString path = root.filePath(QString("mosaic_%1.json").arg(layers));
    QJsonObject manifest{{"TYPE","CT_STREAM_MOSAIC"}, {"COMPLETED",true}, {"ACQUISITION_ONLY",true},
        {"ORIGIN_CONTROLLER_UM",QJsonArray{100,200,300}}, {"IMAGE_WIDTH",width}, {"IMAGE_HEIGHT",height},
        {"X0_COUNT",2}, {"X90_COUNT",2}, {"Z_COUNT",layers}, {"BEGINNING_ANGLE_DEG",startAngle},
        {"CONFIG",QJsonObject{{"PIXEL_UM",pixel}, {"X0_SIGN",1}, {"Z_SIGN",-1}}}, {"TILES",tiles}};
    QFile file(path);
    check(file.open(QIODevice::WriteOnly) && file.write(QJsonDocument(manifest).toJson()) > 0, "Write failed");
    file.close();
    std::atomic_bool stop{false};
    const QDir output(root.filePath(QString("Mosaic_%1").arg(layers)));
    stitchMosaic(path, output.path(), "Recon", stop, [](const QString &) {});
    const auto report = read(output.filePath("reconstruction.json"));
    check(report["COMPLETED"].toBool() && report["SLICE_COORDINATE_SYSTEM"] == sliceGeometry::coordinateSystem,
          "Mosaic output not versioned");
    check(report["WIDTH"].toInt() == width+18 && report["HEIGHT"].toInt() == width+13 &&
          report["SLICES"].toInt() == height+12*(layers-1), "Wrong volume bounds");
    const auto coverage = report["COVERAGE"].toObject();
    check(coverage["CHECKED_XY_CENTERS"].toInt() == layers &&
          coverage["UNCOVERED_XY_CENTERS"].toInt(-1) == 0 && !coverage.contains("WARNING") &&
          std::abs(coverage["RADIUS_THRESHOLD_PX"].toDouble() - std::hypot(18.,13.) / 2.) < 1e-8,
          "Incorrect Mosaic coverage for a rotated starting angle");
    verify(output, 18, 0, 0, CV_32F, true);
    if (layers == 2) {
        const QDir small(root.filePath("Mosaic_small_radius"));
        QStringList messages;
        stitchMosaic(path, small.path(), "Recon", stop,
                     [&](const QString &line) { messages.append(line); }, {{"RECONSTRUCTION_RADIUS_PX", 8}});
        const auto sparse = read(small.filePath("reconstruction.json"));
        const auto gaps = sparse["COVERAGE"].toObject();
        const auto warning = gaps["WARNING"].toString();
        check(gaps["UNCOVERED_XY_CENTERS"].toInt() == 2 && warning.contains("R >= 12 px")
              && messages.contains(warning) && sparse["COMPLETED"].toBool()
              && sparse["PROCESSING"].toObject()["RECONSTRUCTION_RADIUS_PX"].toDouble() == 8,
              "Missing center coverage warning or user radius overwritten");
    }
}
} // namespace

int main(int argc, char **argv)
{
    QCoreApplication app(argc, argv);
    try
    {
        QTemporaryDir temp;
        check(temp.isValid(), "Missing temporary directory");
        const QDir root(temp.path());
        QJsonArray tiles;
        // Spatial names, snake order, reversed path on the next Z layer.
        const int order[] = {1, 2, 4, 3, 7, 8, 6, 5};
        for (int i = 0; i < 8; ++i)
        {
            const int index = order[i] - 1;
            const int ix = index % 2, iy = (index / 2) % 2, iz = index / 4;
            const int dx0 = 18*ix, dx90 = -13*iy, dz = 12*iz;
            const QString name = QString("Tile_%1").arg(index+1, 4, 10, QLatin1Char('0'));
            const QDir tile(root.filePath(name));
            acquire(tile, dx0, dx90, dz, i % 2 != 0);
            if (i == 0)
            {
                reconstruct(tile, SaveDepth::Bit16);
                verify(QDir(tile.filePath("Single")), 0, 0, 0, CV_16U, false);
                reconstruct(tile, SaveDepth::Bit32, true);
            }
            reconstruct(tile, SaveDepth::Bit32);
            verify(QDir(tile.filePath("Recon")), dx0, dx90, -dz, CV_32F, false);
            tiles.append(QJsonObject{{"DIRECTORY",name}, {"COMPLETED",true}, {"IX",ix}, {"IY",iy}, {"IZ",iz},
                {"ACTUAL_CONTROLLER_UM",QJsonObject{{"X0",100+dx0*pixel},{"X90",200+dx90*pixel},{"Z",300+dz*pixel}}}});
            if (i == 3) fuse(root, tiles, 1);
        }
        fuse(root, tiles, 2);
        std::cout << "PASS: bidirectional projections -> CUDA FBP -> 16/32-bit TIFF -> 2x2x1 and 2x2x2\n";
        return 0;
    }
    catch (const std::exception &e)
    {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
