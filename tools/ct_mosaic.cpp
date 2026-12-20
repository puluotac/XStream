#include "core/io/ReconstructionRecord.h"
#include "core/config/AppConfig.h"
#include "core/io/ImageFileIo.h"
#include "core/stitch/Mosaic.h"
#include "core/stitch/MosaicPairs.h"
#include "core/stitch/MosaicPipeline.h"
#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QElapsedTimer>
#include <QJsonArray>
#include <QJsonDocument>
#include <QSet>
#include <QTemporaryDir>
#include <QThread>
#include <cmath>
#include <iostream>
#include <memory>
#include <opencv2/imgproc.hpp>
#include <thread>

namespace
{
void insist(bool b, const char *m)
{
    if (!b)
        throw std::runtime_error(m);
}
void json(QString p, QJsonObject o)
{
    QFile f(p);
    insist(f.open(QIODevice::WriteOnly), "JSON open failed");
    f.write(QJsonDocument(o).toJson());
}
QJsonObject read(QString p)
{
    QFile f(p);
    insist(f.open(QIODevice::ReadOnly), "JSON read failed");
    return QJsonDocument::fromJson(f.readAll()).object();
}
float phantom(double x, double y, double z)
{
    return float(2 + 0.4 * std::sin(.173 * x + .113 * y + .231 * z) + .31 * std::cos(.321 * x - .231 * y + .171 * z) +
                 .21 * std::sin(.417 * x + .273 * y - .317 * z) + .12 * std::cos(.611 * x - .423 * y + .231 * z));
}
QVector<cv::Mat> volume(int w, int h, cv::Vec3d pos, double gain = 1, double bias = 0)
{
    QVector<cv::Mat> v;
    for (int z = 0; z < h; ++z)
    {
        cv::Mat s(w, w, CV_32F);
        for (int y = 0; y < w; ++y)
            for (int x = 0; x < w; ++x)
                s.at<float>(y, x) = float((phantom(x + pos[0], y + pos[1], z + pos[2]) - bias) / gain);
        v.append(s);
    }
    return v;
}
void selfTest(QString root)
{
    insist(!QFileInfo::exists(root), "Self-test directory must not exist");
    insist(QDir().mkpath(root), "Cannot create self-test directory");
    ct::AppConfig recordConfig;
    recordConfig.io.saveDir = QDir(root).filePath("record_lifecycle");
    recordConfig.geometry.corShift = 0;
    ct::beginReconstructionRecord(recordConfig);
    const auto recordPath = ct::reconstructionRecordPath(recordConfig);
    const QJsonValue request = read(recordPath).value("SETTINGS");
    recordConfig.geometry.corShift = 12.25f;
    ct::recordActualReconstructionParameters(recordConfig);
    ct::finishReconstructionRecord(recordConfig, "done");
    auto record = read(recordPath);
    insist(record["SETTINGS"] == request && record["ACTUAL_PARAMETERS"].toObject()["GEOMETRY"].toObject()["COR_SHIFT"].toDouble() == 12.25,
           "Requested/actual COR were conflated");
    insist(record["STATUS"] == "done" && record["RESULT"].toObject()["STATUS"] == "done", "Unified result missing");
    ct::finishReconstructionRecord(recordConfig, "cancelled", "test stop");
    insist(read(recordPath)["STATUS"] == "cancelled", "Cancelled record missing");
    ct::finishReconstructionRecord(recordConfig, "failed", "test failure");
    insist(read(recordPath)["RESULT"].toObject()["ERROR_MESSAGE"] == "test failure", "Failure record missing");
    insist(QDir(recordConfig.io.saveDir).entryList({"*.json"}, QDir::Files).size() == 1, "Multiple reconstruction JSONs written");
    const auto original = read(recordPath);
    QFile corrupt(recordPath); insist(corrupt.open(QIODevice::WriteOnly), "Fixture write failed");
    corrupt.write("invalid json"); corrupt.close();
    bool rejectedRecord = false;
    try { ct::recordActualReconstructionParameters(recordConfig); } catch (...) { rejectedRecord = true; }
    insist(rejectedRecord, "Corrupt record silently overwritten");
    json(recordPath, original);
    ct::MosaicConfig c;
    for (const int nx : {1, 2, 3, 10})
        for (const int ny : {1, 2, 3, 8})
        {
            QSet<int> visited;
            ct::MosaicGridCell last{};
            for (int z = 0; z < 3; ++z)
                for (int r = 0; r < ny; ++r)
                    for (int k = 0; k < nx; ++k)
                    {
                        const auto cell = ct::mosaicSnakeCell(k, r, z, nx, ny);
                        insist(cell.ix >= 0 && cell.ix < nx && cell.iy >= 0 && cell.iy < ny && cell.iz == z
                               && cell.number == 1 + cell.ix + nx * (cell.iy + ny * z)
                               && !visited.contains(cell.number), "Invalid Mosaic spatial numbering");
                        if (!visited.empty())
                            insist(std::abs(cell.ix - last.ix) + std::abs(cell.iy - last.iy)
                                       + std::abs(cell.iz - last.iz) == 1, "Snake path jumped across cells");
                        last = cell;
                        visited.insert(cell.number);
                    }
            insist(visited.size() == nx * ny * 3, "Snake omitted a grid cell");
        }
    auto plan = ct::makeMosaicPlan(c, 3200, 3200);
    insist(!plan.tiles.empty(), "Empty plan");
    auto legacy = c.toJson();
    legacy["MOTOR_TO_RECON_DEG"] = 93;
    legacy["X0_SIGN"] = 1;
    legacy["X90_SIGN"] = 1;
    legacy["Z_SIGN"] = -1;
    const auto fixed = ct::MosaicConfig::fromJson(legacy);
    const auto otherPlan = ct::makeMosaicPlan(fixed, 3200, 3200);
    insist(fixed.toJson() == c.toJson(), "Old direction settings leaked into acquisition");
    insist(otherPlan.tiles.size() == plan.tiles.size(), "Calibration changed acquisition tile count");
    for (int i = 0; i < plan.tiles.size(); ++i)
        insist(cv::norm(otherPlan.tiles[i].motorOffset - plan.tiles[i].motorOffset) == 0,
               "Reconstruction mapping changed acquisition motion");
    QJsonObject acquisition{{"ACQUISITION_ONLY", true}, {"ORIGIN_CONTROLLER_UM", QJsonArray{100,200,300}}};
    QJsonObject measuredTile{{"ACTUAL_CONTROLLER_UM", QJsonObject{{"X0",110},{"X90",220},{"Z",330}}}};
    auto mapping = fixed; mapping.pixelUm = 1;
    measuredTile["VOXEL_ORIGIN"] = QJsonArray{100,200,300};
    insist(cv::norm(ct::mosaicVoxelOrigin(acquisition, measuredTile, mapping) - cv::Vec3d(-10,-20,30)) < 1e-9,
           "Offline mapping did not use measured acquisition positions");
    bool missingActualRejected = false;
    try { ct::mosaicVoxelOrigin(acquisition, plan.tiles[0].toJson(), mapping); }
    catch (...) { missingActualRejected = true; }
    insist(missingActualRejected, "Acquired tile silently used planned instead of actual position");
    insist(plan.coreXUm * plan.coreXUm + plan.coreYUm * plan.coreYUm <= std::pow(3200 * .65 * .9, 2) + .01,
           "Core exceeds circular support");
    bool bad = false;
    try
    {
        auto invalid = c;
        invalid.pixelUm = 0;
        ct::makeMosaicPlan(invalid, 3200, 3200);
    }
    catch (...)
    {
        bad = true;
    }
    insist(bad, "Invalid pixel size accepted");
    // Fractional mechanical steps are physical. Only decimal roundoff near
    // integer coordinates may be removed when establishing volume bounds.
    mapping.pixelUm = .65;
    measuredTile["ACTUAL_CONTROLLER_UM"] = QJsonObject{{"X0",100+18*.65},{"X90",200-13*.65},{"Z",300+1230.5}};
    const auto fractional = ct::mosaicVoxelOrigin(acquisition, measuredTile, mapping);
    insist(fractional[0] == -18 && fractional[1] == 13 && std::abs(fractional[2] - 1893.076923076923) < 1e-9,
           "Mechanical subvoxel position was lost");
    c.pixelUm = 1;
    c.usableDiameter = .98;
    QJsonObject manifest{{"TYPE", "CT_STREAM_MOSAIC"}, {"VERSION", 1},      {"COMPLETED", true},
                         {"CONFIG", c.toJson()},       {"IMAGE_WIDTH", 64}, {"IMAGE_HEIGHT", 32}};
    QJsonArray tiles;
    int id = 0;
    for (int z = 0; z < 2; ++z)
        for (int y = 0; y < 2; ++y)
            for (int x = 0; x < 2; ++x)
            {
                ct::MosaicTile t;
                t.id = ++id;
                t.ix = x;
                t.iy = y;
                t.iz = z;
                t.directory = QString("Tile_%1").arg(id, 4, 10, QLatin1Char('0'));
                t.motorOffset = {double(-x * 30), double(-y * 30), double(z * 12)};
                t.voxelOrigin = {double(x * 30), double(y * 30), double(z * 12)};
                tiles.append(t.toJson());
                QString dir = QDir(root).filePath(t.directory + "/Recon");
                QDir().mkpath(dir);
                auto v = volume(64, 32, t.voxelOrigin, 1 + .02 * (id - 1), .01 * (id - 1));
                for (int k = 0; k < v.size(); ++k)
                {
                    QString error;
                    insist(
                        ct::writeImageFile(QDir(dir).filePath(QString("Slice_%1.tiff").arg(k, 4, 10, QLatin1Char('0'))),
                                           v[k], &error),
                        "Synthetic TIFF write failed");
                }
                json(QDir(dir).filePath("reconstruction.json"), {{"STATUS", "done"},
                     {"SLICE_COORDINATE_SYSTEM", ct::sliceGeometry::coordinateSystem},
                     {"ACTUAL_PARAMETERS", QJsonObject{{"IO", QJsonObject{{"FILE_PREFIX", "Slice"}, {"SAVE_DEPTH", "32bit"}, {"RECON_METHOD","OfflineFBP"}}},
                         {"PREPROCESS", QJsonObject{{"EDGE_EXTEND_PX", 256}, {"TAPER_WIDTH", 0}}}}}});
            }
    manifest["TILES"] = tiles;
    QString input = QDir(root).filePath("mosaic_manifest.json");
    json(input, manifest);
    std::atomic_bool stop{false};
    auto log = [](const QString &s) { std::cout << s.toStdString() << std::endl; };
    QString output = QDir(root).filePath("MosaicRecon");
    ct::stitchMosaic(input, output, "Recon", stop, log);
    auto report = read(QDir(output).filePath("reconstruction.json"));
    insist(report["COMPLETED"].toBool(), "Fusion not complete");
    auto positions = report["POSITIONS"].toArray();
    for (int i = 0; i < tiles.size(); ++i)
    {
        auto got = positions[i].toArray();
        auto want = tiles[i].toObject()["VOXEL_ORIGIN"].toArray();
        for (int j = 0; j < 3; ++j)
            insist(std::abs(got[j].toDouble() - want[j].toDouble()) < .4, "Global positions differ from ground truth");
    }
    auto saved = ct::readImageFile(QDir(output).filePath("Slice_0000021.tif"));
    insist(saved.type() == CV_32F, "Float output lost");
    double err = 0;
    int n = 0;
    auto origin = report["OUTPUT_ORIGIN"].toArray();
    for (int y = 0; y < saved.rows; ++y)
        for (int x = 0; x < saved.cols; ++x)
            if (saved.at<float>(y, x) != 0)
            {
                err += std::pow(saved.at<float>(y, x) - phantom(x + origin[0].toDouble(), y + origin[1].toDouble(),
                                                                20 + origin[2].toDouble()),
                                2);
                ++n;
            }
    double rmse = std::sqrt(err / std::max(1, n));
    std::cout << "Synthetic fusion RMSE=" << rmse << std::endl;
    insist(n > 100 && rmse < .25, "Fusion intensity or placement regression");
    QString repeat = QDir(root).filePath("RepeatRecon");
    ct::stitchMosaic(input, repeat, "Recon", stop, log);
    insist(read(QDir(repeat).filePath("reconstruction.json"))["POSITIONS"] == report["POSITIONS"],
           "Frozen geometry changed");
    // Fail closed for incomplete data and mixed reconstruction settings.
    auto rejects = [&](const QString &out) {
        bool rejected = false;
        try
        {
            ct::stitchMosaic(input, QDir(root).filePath(out), "Recon", stop, log);
        }
        catch (const std::exception &)
        {
            rejected = true;
        }
        insist(rejected, "Invalid input was fused");
        insist(!QFileInfo::exists(QDir(root).filePath(out)), "Invalid input created output");
    };
    QString firstDir = QDir(root).filePath("Tile_0001/Recon");
    const QString firstRecord = QDir(firstDir).filePath("reconstruction.json");
    auto current = read(firstRecord);
    auto old = current;
    old.remove("SLICE_COORDINATE_SYSTEM");
    json(firstRecord, old);
    rejects("UnversionedCoordinates");
    old["SLICE_COORDINATE_SYSTEM"] = "other";
    json(firstRecord, old);
    rejects("MixedCoordinates");
    json(firstRecord, current);
    auto settings = read(QDir(firstDir).filePath("reconstruction.json"))["ACTUAL_PARAMETERS"].toObject();
    auto mixed = settings;
    mixed["PHASE"] = QJsonObject{{"ENABLE", true}, {"ALPHA_RATIO", 123}};
    ct::updateReconstructionRecord(QDir(firstDir).filePath("reconstruction.json"), {{"ACTUAL_PARAMETERS", mixed}});
    rejects("MixedSettings");
    ct::updateReconstructionRecord(QDir(firstDir).filePath("reconstruction.json"), {{"ACTUAL_PARAMETERS", settings}});
    QString missing = QDir(firstDir).filePath("Slice_0007.tiff");
    insist(QFile::rename(missing, missing + ".held"), "Missing slice fixture failed");
    rejects("MissingSlice");
    insist(QFile::rename(missing + ".held", missing), "Slice restore failed");
    // File order and stale derived coordinates must not override the measured positions.
    QJsonArray shuffled;
    for (int index : {0, 1, 3, 2, 6, 7, 5, 4})
    {
        auto tile = tiles[index].toObject();
        const auto motor = tile.value("MOTOR_OFFSET_UM").toArray();
        tile["ACTUAL_CONTROLLER_UM"] = QJsonObject{{"X0",motor[0]}, {"X90",motor[1]}, {"Z",motor[2]}};
        tile["COMPLETED"] = true;
        tile["VOXEL_ORIGIN"] = QJsonArray{999,999,999};
        shuffled.append(tile);
        const auto rec = QDir(root).filePath(tile["DIRECTORY"].toString() + "/Recon/reconstruction.json");
        auto actual = settings;
        actual["GEOMETRY"] = QJsonObject{{"VOL_W",64}, {"VOL_H",32}, {"TOTAL_ANGLES",1080}, {"ANGLE_OFFSET_DEG",12.5}};
        ct::updateReconstructionRecord(rec, {{"ACTUAL_PARAMETERS", actual}});
    }
    auto grid = manifest;
    grid["X0_COUNT"] = 2;
    grid["X90_COUNT"] = 2;
    grid["Z_COUNT"] = 2;
    grid["ORIGIN_CONTROLLER_UM"] = QJsonArray{0,0,0};
    grid["BEGINNING_ANGLE_DEG"] = 12.5;
    grid["PROJECTION_COUNT"] = 1080;
    grid["TILES"] = shuffled;
    json(input, grid);
    const QString measuredOut = QDir(root).filePath("MeasuredRecon");
    ct::stitchMosaic(input, measuredOut, "Recon", stop, log);
    const auto measured = ct::readImageFile(QDir(measuredOut).filePath("Slice_0000021.tif"));
    insist(cv::norm(saved, measured, cv::NORM_INF) < 1e-5, "Snake order changed the output pixels");
    auto missingTile = shuffled;
    missingTile.removeLast();
    grid["TILES"] = missingTile;
    json(input, grid);
    rejects("MissingGridTile");
    for (const char *key : {"ACTUAL_CONTROLLER_UM", "COMPLETED", "IX"})
    {
        auto incomplete = shuffled;
        auto tile = incomplete[1].toObject();
        tile.remove(key);
        incomplete[1] = tile;
        grid["TILES"] = incomplete;
        json(input, grid);
        rejects(QStringLiteral("Missing_") + key);
    }
    auto wrongIndex = shuffled;
    auto tile = wrongIndex[1].toObject();
    tile["IX"] = 0;
    wrongIndex[1] = tile;
    grid["TILES"] = wrongIndex;
    json(input, grid);
    rejects("DuplicateGridCell");
    grid["TILES"] = shuffled;
    grid["BEGINNING_ANGLE_DEG"] = 192.5;
    json(input, grid);
    rejects("MotorInsteadOfLogicalAngle");
    grid["BEGINNING_ANGLE_DEG"] = 12.5;
    json(input, grid);
    // Stop during output leaves an explicit incomplete report, never a done result.
    QString stoppedOut = QDir(root).filePath("StoppedRecon");
    bool cancelled = false;
    try
    {
        ct::stitchMosaic(input, stoppedOut, "Recon", stop, [&](const QString &s) {
            if (s.startsWith("Mosaic saved 1/"))
                stop = true;
        });
    }
    catch (const std::exception &)
    {
        cancelled = true;
    }
    insist(cancelled && !read(QDir(stoppedOut).filePath("reconstruction.json"))["COMPLETED"].toBool(),
           "Stopped fusion was marked complete");
    stop = false;
    // Exercise the real planner's negative motor coordinates and physical crop.
    ct::MosaicConfig plannedConfig = c;
    plannedConfig.extentX0Um = 120;
    plannedConfig.extentX90Um = 20;
    plannedConfig.extentZUm = 40;
    auto planned = ct::makeMosaicPlan(plannedConfig, 64, 32);
    QString plannedRoot = QDir(root).filePath("Planned");
    QDir().mkpath(plannedRoot);
    for (const auto &tile : planned.tiles)
    {
        const QString dir = QDir(plannedRoot).filePath(tile.directory + "/Recon");
        QDir().mkpath(dir);
        auto data = volume(64, 32, tile.voxelOrigin);
        for (int z = 0; z < data.size(); ++z)
        {
            QString error;
            insist(ct::writeImageFile(QDir(dir).filePath(QString("Slice_%1.tiff").arg(z, 4, 10, QLatin1Char('0'))),
                                      data[z], &error),
                   "Planned TIFF save failed");
        }
        json(QDir(dir).filePath("reconstruction.json"), current);
    }
    auto plannedManifest = planned.toJson();
    plannedManifest["COMPLETED"] = true;
    QString plannedInput = QDir(plannedRoot).filePath("mosaic_manifest.json");
    json(plannedInput, plannedManifest);
    QString plannedOutput = QDir(plannedRoot).filePath("MosaicRecon");
    ct::stitchMosaic(plannedInput, plannedOutput, "Recon", stop, log);
    auto pr = read(QDir(plannedOutput).filePath("reconstruction.json"));
    auto slice = ct::readImageFile(QDir(plannedOutput).filePath("Slice_0000021.tif"));
    auto po = pr["OUTPUT_ORIGIN"].toArray();
    insist(slice.cols >= 120 && slice.cols <= 123 && slice.rows >= 20 && slice.rows <= 23, "Physical target crop or orientation changed");
    for (int y = 2; y < slice.rows - 2; ++y)
        for (int x = 2; x < slice.cols - 2; ++x)
            insist(std::abs(slice.at<float>(y, x) -
                            phantom(x + po[0].toDouble(), y + po[1].toDouble(), 20 + po[2].toDouble())) < .13,
                   "Planned coverage has hole or misplaced structure");
    std::cout << "PASS: planner, fixed mechanical placement, cancellation, float TIFF fusion."
              << std::endl;
}
void makeProjections(QString root)
{
    insist(!QFileInfo::exists(root), "Projection fixture directory must be new");
    insist(QDir().mkpath(root), "Cannot create projection fixture");
    constexpr int w = 64, h = 32, angles = 180;
    ct::MosaicConfig mc;
    mc.pixelUm = 1;
    mc.usableDiameter = .9;
    ct::AppConfig cfg;
    cfg.geometry.volW = w;
    cfg.geometry.volH = h;
    cfg.geometry.totalAngles = angles;
    cfg.io.reconMethod = ct::ReconMethod::OfflineFBP;
    cfg.io.correctionMode = ct::CorrectionMode::Flat;
    cfg.io.saveDepth = ct::SaveDepth::Bit32;
    cfg.io.saveFormat = "tiff";
    cfg.io.filePrefix = "Slice";
    cfg.compute.batchSize = 32;
    cfg.compute.zChunkSize = 8;
    cfg.io.tiffThreads = 2;
    cfg.phase.enable = false;
    cfg.phase.pixelSizeUm = 1;
    cfg.preprocess.flatGap = 0;
    cfg.preprocess.flatNum = 1;
    cfg.preprocess.taperWidth = 0;
    cfg.preprocess.edgeExtendPx = 256;
    cfg.mosaic = mc;
    json(QDir(root).filePath("test_config.json"), cfg.toJsonObject());
    QJsonArray tiles;
    // Analytic line integrals through asymmetric 3-D Gaussian structures.
    struct Blob
    {
        double x, y, z, s, sz, mu;
    };
    const Blob blobs[]{{-7, -5, 10, 3, 5, .018},  {8, 6, 20, 2.5, 4, .025},  {1, -9, 16, 2, 3, .03},
                       {-3, 10, 23, 3.5, 5, .02}, {10, -2, 7, 2.2, 4, .024}, {-10, 3, 17, 2, 3, .02}};
    for (int tile = 0; tile < 2; ++tile)
    {
        ct::MosaicTile t;
        t.id = tile + 1;
        t.ix = tile;
        t.directory = QString("Tile_%1").arg(t.id, 4, 10, QLatin1Char('0'));
        t.voxelOrigin = {tile * 12., 0, 0};
        t.motorOffset = {-tile * 12., 0, 0};
        auto record = t.toJson();
        record.remove("VOXEL_ORIGIN");
        record["ACTUAL_CONTROLLER_UM"] = QJsonObject{{"X0", -tile * 12.}, {"X90", 0}, {"Z", 0}};
        record["COMPLETED"] = true;
        tiles.append(record);
        QString dir = QDir(root).filePath(t.directory);
        QDir().mkpath(dir);
        for (int a = 0; a <= angles; ++a)
        {
            double theta = a * std::acos(-1.) / angles;
            cv::Mat im(h, w, CV_16U);
            for (int z = 0; z < h; ++z)
                for (int u = 0; u < w; ++u)
                {
                    double integral = 0;
                    for (auto b : blobs)
                    {
                        double projected = (b.x - tile * 12.) * std::cos(theta) + b.y * std::sin(theta);
                        double d = u - (w - 1) / 2. - projected;
                        integral += b.mu * std::sqrt(2 * std::acos(-1.)) * b.s *
                                    std::exp(-d * d / (2 * b.s * b.s) - (z - b.z) * (z - b.z) / (2 * b.sz * b.sz));
                    }
                    im.at<uint16_t>(z, u) = uint16_t(std::round(100 + 50000 * std::exp(-integral)));
                }
            QString file =
                a == angles ? "alignment180.tif" : QString("Tomo_%1.tif").arg(a + 1, 7, 10, QLatin1Char('0'));
            QString err;
            insist(ct::writeImageFile(QDir(dir).filePath(file), im, &err), "Projection save failed");
        }
        QString err;
        insist(
            ct::writeImageFile(QDir(dir).filePath("Flat_0000001.tif"), cv::Mat(h, w, CV_16U, cv::Scalar(50100)), &err),
            "Flat save failed");
        json(QDir(dir).filePath("scan_manifest.json"), {{"COMPLETED", true},
                                                        {"ACQUISITION", QJsonObject{{"IMAGE_WIDTH", w},
                                                                                    {"IMAGE_HEIGHT", h},
                                                                                    {"PROJECTION_COUNT", angles},
                                                                                    {"BEGINNING_ANGLE_DEG", 0},
                                                                                    {"FLAT_GAP", 0},
                                                                                    {"FLAT_NUM", 1}}}});
    }
    const auto acquisitionConfig = mc.toJson();
    json(QDir(root).filePath("mosaic_manifest.json"), {{"TYPE", "CT_STREAM_MOSAIC"},
                                                       {"VERSION", 2},
                                                       {"ACQUISITION_ONLY", true},
                                                       {"ORIGIN_CONTROLLER_UM", QJsonArray{0,0,0}},
                                                       {"COMPLETED", true},
                                                       {"IMAGE_WIDTH", w},
                                                       {"IMAGE_HEIGHT", h},
                                                       {"CONFIG", acquisitionConfig},
                                                       {"TILES", tiles}});
    std::cout << "Synthetic raw projection fixture created: 2 tiles, 180 angles, flats (no dark files)\n";
}
} // namespace
int main(int argc, char **argv)
{
    QCoreApplication app(argc, argv);
    auto args = app.arguments();
    try
    {
        if (args.size() == 4 && args[1] == "--check-slices")
        {
            const QStringList files = QDir(args[2]).entryList({"Slice_*.tif", "Slice_*.tiff"}, QDir::Files, QDir::Name);
            insist(!files.empty(), "No slices to verify");
            const int expectedType = args[3] == "32" ? CV_32F : CV_16U;
            double low = 1e300, high = -1e300;
            cv::Size size;
            for (const auto &name : files)
            {
                auto s = ct::readImageFile(QDir(args[2]).filePath(name));
                insist(s.type() == expectedType && cv::checkRange(s), "Slice type/finite check failed");
                if (size.empty())
                    size = s.size();
                insist(size == s.size(), "Slice dimensions differ");
                double a, b;
                cv::minMaxLoc(s, &a, &b);
                low = std::min(low, a);
                high = std::max(high, b);
            }
            insist(high > low, "Empty/constant reconstruction");
            std::cout << "Verified " << files.size() << " slices, " << size.width << "x" << size.height
                      << ", type=" << args[3].toStdString() << ", min=" << low << ", max=" << high << '\n';
            return 0;
        }
        if (args.size() >= 3 && args[1] == "--self-test")
        {
            selfTest(args[2]);
            return 0;
        }
        if (args.size() == 3 && args[1] == "--make-projections")
        {
            makeProjections(args[2]);
            return 0;
        }
        if (args.size() >= 5 && args[1] == "--stitch")
        {
            auto stop = std::make_shared<std::atomic_bool>(false);
            std::thread([stop]() {
                std::string line;
                while (std::getline(std::cin, line))
                {
                    if (line == "stop")
                    {
                        stop->store(true);
                        break;
                    }
                }
            }).detach();
            QJsonObject processing;
            if (args.size() > 5)
            {
                const auto doc = QJsonDocument::fromJson(args[5].toUtf8());
                insist(args.size() == 6 && doc.isObject(), "Expected a JSON object with Mosaic processing options.");
                processing = doc.object();
                for (const auto &key : processing.keys()) {
                    const auto value=processing.value(key);
                    bool valid=false;
                    if (key=="RECONSTRUCTION_RADIUS_PX" || key=="RECONSTRUCTION_FEATHER_PX")
                        valid=value.isDouble() && value.toDouble()>=0;
                    else if (key=="REGISTRATION_MODEL" || key=="REGISTRATION_FROM")
                        valid=value.isString() && !value.toString().trimmed().isEmpty();
                    else if (key=="REGISTRATION_ONLY" || key=="PREPARE_PAIRS" || key=="RESUME") valid=value.isBool();
                    else if (key=="OUTPUT_FIRST_SLICE" || key=="OUTPUT_SLICE_COUNT" || key=="WAIT_FOR_RECON_SECONDS")
                        valid=value.isDouble() && value.toInt(-1)==value.toDouble() && value.toInt(-1)>=0;
                    insist(valid || ct::mosaic::validTuningOption(key,value),
                           "Unsupported or invalid Mosaic processing setting.");
                }
            }
            std::unique_ptr<ct::mosaic::PairCache> pairs;
            const int waitSeconds=processing.take("WAIT_FOR_RECON_SECONDS").toInt(0);
            insist(!waitSeconds || processing.value("PREPARE_PAIRS").toBool(),
                   "WAIT_FOR_RECON_SECONDS requires PREPARE_PAIRS.");
            if (processing.take("PREPARE_PAIRS").toBool()) {
                // Exercise the same CPU worker used for completed queue
                // entries in the GUI. The final solve still validates the
                // input and applies the usual global model.
                insist(args[4] == "Recon" && !processing.contains("REGISTRATION_FROM") &&
                       processing.value("REGISTRATION_MODEL").toString("auto") == "auto",
                       "Pair preparation uses auto registration and the standard Recon directory.");
                const auto manifest=read(args[2]);
                const auto config=manifest.value("CONFIG").toObject();
                const auto width=manifest.value("IMAGE_WIDTH").toInt();
                const auto requested=processing.value("RECONSTRUCTION_RADIUS_PX").toDouble(
                    config.value("RECONSTRUCTION_RADIUS_PX").toDouble());
                const auto radius=requested>0. ? requested : width*ct::MosaicConfig::fromJson(config).usableDiameter/2.;
                pairs=std::make_unique<ct::mosaic::PairCache>();
                QElapsedTimer watch;
                watch.start();
                int prepared=0;
                qint64 active=0;
                QStringList pending;
                for (const auto &v:manifest.value("TILES").toArray()) {
                    const auto tile=v.toObject().value("DIRECTORY").toString();
                    insist(!tile.isEmpty() && tile!="." && tile!=".." && !tile.contains('/') && !tile.contains('\\'),
                           "Invalid tile path for preparation.");
                    pending+=tile;
                }
                const QDir root=QFileInfo(args[2]).dir();
                while (!pending.isEmpty()) {
                    insist(!stop->load(),"Mosaic stopped by user.");
                    bool progressed=false;
                    for (auto it=pending.begin(); it!=pending.end();) {
                        if (waitSeconds) {
                            QFile current(root.filePath(*it+"/Recon/reconstruction.json"));
                            if (!current.open(QIODevice::ReadOnly) ||
                                QJsonDocument::fromJson(current.readAll()).object().value("STATUS")!="done") {
                                ++it;
                                continue;
                            }
                        }
                        QElapsedTimer matchTimer;
                        matchTimer.start();
                        const auto count=ct::prepareMosaicPairs(args[2],*it,radius,*pairs,*stop);
                        active+=matchTimer.elapsed();
                        if (waitSeconds)
                            std::cout<<it->toStdString()<<": "<<count<<" new neighbour matches, elapsed "
                                     <<watch.elapsed()/1000.<<" s."<<std::endl;
                        prepared+=count;
                        it=pending.erase(it);
                        progressed=true;
                    }
                    if (pending.isEmpty()) break;
                    insist(watch.elapsed()<qint64(waitSeconds)*1000,"Timed out waiting for tile reconstructions.");
                    if (!progressed) QThread::msleep(500);
                }
                std::cout<<"Prepared "<<prepared<<" pairs in "<<active/1000.<<" active s ("
                         <<watch.elapsed()/1000.<<" s including waits)."<<std::endl;
            }
            ct::stitchMosaic(args[2], args[3], args[4], *stop,
                             [](const QString &s) { std::cout << s.toStdString() << std::endl; }, processing,pairs.get());
            return 0;
        }
        if (args.size() == 2 && args[1] == "--test")
        {
            QTemporaryDir temp;
            selfTest(temp.filePath("data"));
            return 0;
        }
        std::cerr << "Usage: ct_mosaic --stitch manifest.json NEW_OUTPUT_DIR TILE_RECON_NAME [processing-json]\n     "
                     "  ct_mosaic --self-test NEW_TEST_DIR\n";
        return 2;
    }
    catch (const std::exception &e)
    {
        std::cerr << "Mosaic failed: " << e.what() << std::endl;
        return 1;
    }
}
