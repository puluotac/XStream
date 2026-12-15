#include "core/stitch/Mosaic.h"
#include "core/stitch/MosaicRegistration.h"
#include "core/common/SliceGeometry.h"
#include "core/io/ImageFileIo.h"
#include <QCryptographicHash>
#include <QDir>
#include <QFile>
#include <QElapsedTimer>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QSaveFile>
#include <QSet>
#include <QStorageInfo>
#include <algorithm>
#include <cmath>
#include <opencv2/imgproc.hpp>
#include <stdexcept>

namespace ct
{
namespace
{
cv::Vec3d tilePlacement(const cv::Vec3d &motorUm, double pixelUm)
{
    cv::Vec3d placement{sliceGeometry::x0Placement * motorUm[0] / pixelUm,
                        sliceGeometry::x90Placement * motorUm[1] / pixelUm,
                        sliceGeometry::zPlacement * motorUm[2] / pixelUm};
    // Subtracting decimal controller readings can leave an exact step a
    // few ulps across an integer boundary. Do not add a blank plane for it.
    for (auto &value : placement.val)
        if (std::abs(value - std::round(value)) < 1e-8)
            value = std::round(value);
    return placement;
}

void require(bool yes, const QString &message)
{
    if (!yes)
        throw std::runtime_error(message.toStdString());
}
void checkStop(const std::atomic_bool *stop)
{
    require(!stop || !stop->load(), "Mosaic stopped by user.");
}
QJsonArray vec(cv::Vec3d v)
{
    return {v[0], v[1], v[2]};
}
cv::Vec3d unvec(QJsonArray a)
{
    require(a.size() == 3, "Invalid mosaic coordinate.");
    for (const auto &v : a)
        require(v.isDouble() && std::isfinite(v.toDouble()), "Non-finite mosaic coordinate.");
    return {a[0].toDouble(), a[1].toDouble(), a[2].toDouble()};
}
QJsonObject readJson(QString p)
{
    QFile f(p);
    require(f.open(QIODevice::ReadOnly), "Cannot read " + p);
    QJsonParseError e;
    auto d = QJsonDocument::fromJson(f.readAll(), &e);
    require(e.error == QJsonParseError::NoError && d.isObject(), "Invalid JSON " + p);
    return d.object();
}
void writeJson(QString p, QJsonObject o)
{
    QSaveFile f(p);
    require(f.open(QIODevice::WriteOnly), "Cannot write " + p);
    auto b = QJsonDocument(o).toJson();
    require(f.write(b) == b.size() && f.commit(), "Cannot commit " + p);
}
QVector<double> centres(double extent, double core, double overlap)
{
    double count = extent <= core ? 1 : 1 + std::ceil((extent - core) / (core * (1 - overlap)));
    require(std::isfinite(count) && count <= 1000, "Mosaic axis requires more than 1000 positions.");
    int n = int(count);
    QVector<double> r;
    for (int i = 0; i < n; ++i)
        r.append(n == 1 ? 0 : (i - double(n - 1) / 2) * (extent - core) / (n - 1));
    return r;
}
} // namespace
QJsonObject MosaicConfig::toJson() const
{
    return {{"PIXEL_UM", pixelUm},
            {"EXTENT_X0_UM", extentX0Um},
            {"EXTENT_X90_UM", extentX90Um},
            {"EXTENT_Z_UM", extentZUm},
            {"OVERLAP", overlap},
            {"USABLE_DIAMETER", usableDiameter},
            {"SETTLE_MS", settleMs},
            {"FLAT_MOVE_UM", flatMoveUm},
            {"FLAT_COUNT", flatCount},
            {"RECONSTRUCTION_RADIUS_PX", reconstructionRadiusPx},
            {"RECONSTRUCTION_FEATHER_PX", reconstructionFeatherPx},
            {"PREVIEW_X0_START_UM", previewX0StartUm}, {"PREVIEW_X0_STEP_UM", previewX0StepUm}, {"PREVIEW_X0_COUNT", previewX0Count},
            {"PREVIEW_X90_START_UM", previewX90StartUm}, {"PREVIEW_X90_STEP_UM", previewX90StepUm}, {"PREVIEW_X90_COUNT", previewX90Count},
            {"PREVIEW_Z_START_UM", previewZStartUm}, {"PREVIEW_Z_STEP_UM", previewZStepUm}, {"PREVIEW_Z_COUNT", previewZCount}};
}
MosaicConfig MosaicConfig::fromJson(const QJsonObject &o)
{
    MosaicConfig c;
#define D(key, field) c.field = o.value(key).toDouble(c.field)
    D("PIXEL_UM", pixelUm);
    D("EXTENT_X0_UM", extentX0Um);
    D("EXTENT_X90_UM", extentX90Um);
    D("EXTENT_Z_UM", extentZUm);
    D("OVERLAP", overlap);
    D("USABLE_DIAMETER", usableDiameter);
    D("RECONSTRUCTION_RADIUS_PX", reconstructionRadiusPx);
    D("RECONSTRUCTION_FEATHER_PX", reconstructionFeatherPx);
    D("FLAT_MOVE_UM", flatMoveUm);
    D("PREVIEW_X0_START_UM", previewX0StartUm); D("PREVIEW_X0_STEP_UM", previewX0StepUm);
    D("PREVIEW_X90_START_UM", previewX90StartUm); D("PREVIEW_X90_STEP_UM", previewX90StepUm);
    D("PREVIEW_Z_START_UM", previewZStartUm); D("PREVIEW_Z_STEP_UM", previewZStepUm);
#undef D
    c.settleMs = o.value("SETTLE_MS").toInt(c.settleMs);
    c.flatCount = o.value("FLAT_COUNT").toInt(c.flatCount);
    c.previewX0Count = std::max(1, o.value("PREVIEW_X0_COUNT").toInt(c.previewX0Count));
    c.previewX90Count = std::max(1, o.value("PREVIEW_X90_COUNT").toInt(c.previewX90Count));
    c.previewZCount = std::max(1, o.value("PREVIEW_Z_COUNT").toInt(c.previewZCount));
    return c;
}
QJsonObject MosaicTile::toJson() const
{
    return {{"ID", id},
            {"IX", ix},
            {"IY", iy},
            {"IZ", iz},
            {"MOTOR_OFFSET_UM", vec(motorOffset)},
            {"VOXEL_ORIGIN", vec(voxelOrigin)},
            {"DIRECTORY", directory}};
}
QJsonObject MosaicPlan::toJson() const
{
    QJsonArray a;
    for (auto &t : tiles)
        a.append(t.toJson());
    return {{"TYPE", "CT_STREAM_MOSAIC"}, {"VERSION", 1},         {"CONFIG", config.toJson()}, {"IMAGE_WIDTH", width},
            {"IMAGE_HEIGHT", height},     {"CORE_X_UM", coreXUm}, {"CORE_Y_UM", coreYUm},      {"TILES", a}};
}
MosaicGridCell mosaicSnakeCell(int columnInPath, int rowInPath, int layer, int nx, int ny)
{
    const int iy = (layer & 1) ? ny - 1 - rowInPath : rowInPath;
    const bool reverse = (iy & 1) != (layer & 1);
    const int ix = reverse ? nx - 1 - columnInPath : columnInPath;
    return {ix, iy, layer, (layer * ny + iy) * nx + ix + 1};
}

MosaicPlan makeMosaicPlan(const MosaicConfig &c, int w, int h)
{
    require(w >= 8 && h >= 4 && std::isfinite(c.pixelUm) && c.pixelUm > 0,
            "Invalid mosaic pixel size or image dimensions.");
    require(std::isfinite(c.extentX0Um) && std::isfinite(c.extentX90Um) && std::isfinite(c.extentZUm) &&
                c.extentX0Um > 0 && c.extentX90Um > 0 && c.extentZUm > 0,
            "Sample extents must be finite and positive.");
    require(c.overlap >= 0.1 && c.overlap <= 0.8 && c.usableDiameter >= 0.5 && c.usableDiameter <= 0.98,
            "Invalid overlap or usable diameter.");
    require(c.settleMs >= 0 && c.settleMs <= 60000, "Invalid settling time.");
    MosaicPlan p;
    p.config = c;
    p.width = w;
    p.height = h;
    const double diameter = w * c.pixelUm * c.usableDiameter;
    p.coreYUm = std::min(c.extentX90Um, diameter / std::sqrt(2.));
    p.coreXUm = std::sqrt(diameter * diameter - p.coreYUm * p.coreYUm);
    auto xs = centres(c.extentX0Um, p.coreXUm, c.overlap), ys = centres(c.extentX90Um, p.coreYUm, c.overlap),
         zs = centres(c.extentZUm, h * c.pixelUm * c.usableDiameter, c.overlap);
    require(qint64(xs.size()) * ys.size() * zs.size() <= 10000, "Plan exceeds 10000 tiles.");
    for (int z = 0; z < zs.size(); ++z)
        for (int y = 0; y < ys.size(); ++y)
            for (int k = 0; k < xs.size(); ++k)
            {
                const auto cell = mosaicSnakeCell(k, y, z, int(xs.size()), int(ys.size()));
                MosaicTile t;
                t.id = cell.number;
                t.ix = cell.ix;
                t.iy = cell.iy;
                t.iz = cell.iz;
                t.motorOffset = {xs[cell.ix], ys[cell.iy], zs[cell.iz]};
                t.voxelOrigin = tilePlacement(t.motorOffset, c.pixelUm);
                t.directory = QString("Tile_%1").arg(t.id, 4, 10, QLatin1Char('0'));
                p.tiles.append(t);
            }
    return p;
}

namespace
{
using mosaic::DiskTile;

// Check each four-tile junction at its geometric centre. This is a support
// check, independent of sample intensity and of the snake traversal order.
// It cannot predict registration errors or gaps elsewhere in a distorted grid.
QJsonObject checkGridCenters(const QVector<DiskTile> &inputs, int nx, int ny, int nz,
                             double radius, double maxRadius)
{
    QVector<cv::Point2d> xy(inputs.size());
    for (const auto &tile : inputs)
        xy[(tile.iz * ny + tile.iy) * nx + tile.ix] = {tile.origin[0], tile.origin[1]};
    double threshold = 0;
    int uncovered = 0;
    for (int z = 0; z < nz; ++z)
        for (int y = 0; y + 1 < ny; ++y)
            for (int x = 0; x + 1 < nx; ++x)
            {
                const int i = (z * ny + y) * nx + x;
                const auto center = (xy[i] + xy[i+1] + xy[i+nx] + xy[i+nx+1]) * 0.25;
                const double nearest = std::min({cv::norm(xy[i] - center), cv::norm(xy[i+1] - center),
                                                 cv::norm(xy[i+nx] - center), cv::norm(xy[i+nx+1] - center)});
                threshold = std::max(threshold, nearest);
                // A point exactly on the circle has zero feather weight.
                if (radius <= nearest) ++uncovered;
            }
    QJsonObject result{{"CHECKED_XY_CENTERS", (nx - 1) * (ny - 1) * nz},
                       {"UNCOVERED_XY_CENTERS", uncovered}, {"RADIUS_THRESHOLD_PX", threshold}};
    if (uncovered > 0) {
        const auto hint = threshold < maxRadius
            ? QStringLiteral("Use R >= %1 px for these centers.").arg(std::floor(threshold) + 1, 0, 'f', 0)
            : QStringLiteral("Reduce the X0/X90 spacing on the next scan.");
        result["WARNING"] = QStringLiteral("Mosaic coverage warning: effective R=%1 px leaves %2 four-tile center(s) uncovered. %3")
                                .arg(radius, 0, 'f', 1).arg(uncovered).arg(hint);
    }
    return result;
}

// Use full fractional coordinates. OpenCV 4 warpAffine quantizes the
// interpolation phase to 1/32 px, even with a double-precision transform.
// The same four coefficients weight both the signal and its valid support.
void accumulateRigid(const cv::Mat &plane, const cv::Mat &radial, cv::Point2d center,
                     double angle, float zWeight, cv::Mat &sum, cv::Mat &weights)
{
    const int w = plane.cols;
    const double half = (w-1)*.5;
    const double c = std::cos(angle), s = std::sin(angle);
    const int left = std::max(0, int(std::floor(center.x-half))-1);
    const int right = std::min(sum.cols, int(std::ceil(center.x+half))+2);
    const int top = std::max(0, int(std::floor(center.y-half))-1);
    const int bottom = std::min(sum.rows, int(std::ceil(center.y+half))+2);
    if (left>=right || top>=bottom) return;
    cv::parallel_for_(cv::Range(top,bottom), [&](const cv::Range &rows) {
        for (int y=rows.start; y<rows.end; ++y) {
            auto *dst = sum.ptr<float>(y);
            auto *mask = weights.ptr<float>(y);
            const double u0 = half + s*(y-center.y), v0 = half + c*(y-center.y);
            for (int x=left; x<right; ++x) {
                const double u=u0+c*(x-center.x), v=v0-s*(x-center.x);
                // The outermost row and column have zero radial weight.
                if (u<0 || v<0 || u>=w-1 || v>=w-1) continue;
                const int ix=int(u), iy=int(v);
                const float fx=float(u-ix), fy=float(v-iy);
                const auto *r0=radial.ptr<float>(iy)+ix, *r1=radial.ptr<float>(iy+1)+ix;
                const float a=(1-fx)*(1-fy)*r0[0], b=fx*(1-fy)*r0[1];
                const float d=(1-fx)*fy*r1[0], e=fx*fy*r1[1];
                const float weight=a+b+d+e;
                if (weight==0) continue;
                const auto *p=plane.ptr<float>(iy)+ix, *q=plane.ptr<float>(iy+1)+ix;
                dst[x] += zWeight*(a*p[0]+b*p[1]+d*q[0]+e*q[1]);
                mask[x] += zWeight*weight;
            }
        }
    });
}
} // namespace
cv::Vec3d mosaicVoxelOrigin(const QJsonObject &manifest, const QJsonObject &tile, const MosaicConfig &c)
{
    cv::Vec3d offset;
    const auto actual = tile.value("ACTUAL_CONTROLLER_UM").toObject();
    if (!actual.isEmpty())
    {
        const auto origin = manifest.value("ORIGIN_CONTROLLER_UM").toArray();
        require(origin.size() == 3, "Missing acquisition origin for actual controller positions.");
        const QStringList axes{"X0", "X90", "Z"};
        for (int j = 0; j < 3; ++j) {
            require(actual.value(axes[j]).isDouble() && origin[j].isDouble(), "Invalid controller position.");
            offset[j] = actual.value(axes[j]).toDouble() - origin[j].toDouble();
        }
    }
    else
    {
        require(!manifest.value("ACQUISITION_ONLY").toBool() && !manifest.contains("ORIGIN_CONTROLLER_UM")
                    && !manifest.contains("X0_COUNT") && !manifest.contains("AUTO_RECONSTRUCTION"),
                "Missing actual position in acquired tile.");
        const auto planned = tile.value("MOTOR_OFFSET_UM").toArray();
        require(planned.size() == 3, "Missing motor offsets.");
        offset = unvec(planned);
    }
    require(std::isfinite(c.pixelUm) && c.pixelUm > 0, "Invalid mosaic pixel size.");
    for (int j=0; j<3; ++j) require(std::isfinite(offset[j]), "Nonfinite motor offset.");
    return tilePlacement(offset, c.pixelUm);
}
void stitchMosaic(const QString &manifest, const QString &output, const QString &tileReconName,
                  std::atomic_bool &stop, const MosaicLog &log,
                  const QJsonObject &processing)
{
    const auto m = readJson(manifest);
    require(m.value("TYPE").toString() == "CT_STREAM_MOSAIC" && m.value("COMPLETED").toBool(),
            "Completed mosaic acquisition manifest required.");
    require(!tileReconName.isEmpty() && tileReconName != "." && tileReconName != ".." && !tileReconName.contains('/') &&
                !tileReconName.contains('\\'),
            "Tile reconstruction must be a directory name.");
    require(!QFileInfo::exists(output), "Choose a new mosaic output directory; existing output is never overwritten.");
    auto config = m.value("CONFIG").toObject();
    require(config.value("PIXEL_UM").isDouble(), "Missing effective pixel size in Mosaic manifest.");
    for (const auto *key : {"RECONSTRUCTION_RADIUS_PX", "RECONSTRUCTION_FEATHER_PX"})
        if (processing.contains(key)) config[key] = processing.value(key);
    const auto c = MosaicConfig::fromJson(config);
    int w = m.value("IMAGE_WIDTH").toInt(), h = m.value("IMAGE_HEIGHT").toInt();
    require(w >= 8 && h >= 4 && c.pixelUm > 0,
            "Invalid mosaic reconstruction parameters.");
    auto tiles = m.value("TILES").toArray();
    require(!tiles.empty() && tiles.size() <= 10000, "Invalid tile list.");
    const bool hasGrid = m.contains("X0_COUNT") || m.contains("X90_COUNT") || m.contains("Z_COUNT");
    const int nx = m.value("X0_COUNT").toInt(), ny = m.value("X90_COUNT").toInt(), nz = m.value("Z_COUNT").toInt();
    if (hasGrid)
        require(nx > 0 && ny > 0 && nz > 0 && nx <= tiles.size() && ny <= tiles.size() && nz <= tiles.size()
                    && qint64(nx) * ny * nz == tiles.size(), "Mosaic tile count does not match X0/X90/Z grid.");
    QString root = QFileInfo(manifest).absolutePath();
    QVector<DiskTile> inputs;
    QJsonObject referenceSettings;
    QSet<QString> gridCells, directories;
    QVector<cv::Vec3d> positions;
    for (auto v : tiles)
    {
        checkStop(&stop);
        auto t = v.toObject();
        DiskTile d;
        QString name = t.value("DIRECTORY").toString();
        require(!name.isEmpty() && !name.contains('/') && !name.contains('\\') && name != ".." && name != ".",
                "Invalid tile path.");
        require(!directories.contains(name.toCaseFolded()), "Duplicate tile directory.");
        directories.insert(name.toCaseFolded());
        if (hasGrid || m.contains("ORIGIN_CONTROLLER_UM"))
            require(t.value("COMPLETED").toBool(), "Incomplete Mosaic tile: " + name);
        d.directory = QDir(root).filePath(name + "/" + tileReconName);
        auto result = readJson(QDir(d.directory).filePath("reconstruction.json"));
        require(result.value("STATUS").toString() == "done", "Tile reconstruction is not complete: " + name);
        require(result.value("SLICE_COORDINATE_SYSTEM").toString() == sliceGeometry::coordinateSystem,
                "Missing or incompatible slice coordinates in " + name +
                ". Reconstruct all tiles with the current FBP before stitching.");
        auto params = result.value("ACTUAL_PARAMETERS").toObject();
        require(!params.isEmpty(), "Tile actual reconstruction parameters missing: " + name);
        auto prep = params.value("PREPROCESS").toObject();
        prep.remove("FLAT_GROUPS");
        prep.remove("FLAT_GAP");
        prep.remove("FLAT_NUM");
        require(prep.value("EDGE_EXTEND_PX").toInt(-1) == 256 &&
                    prep.value("TAPER_WIDTH").toInt(-1) == 0,
                "Tile edge treatment mismatch; Mosaic requires EDGE_EXTEND=256 and TAPER=0: " + name);
        auto geom = params.value("GEOMETRY").toObject();
        if (hasGrid || m.contains("ORIGIN_CONTROLLER_UM"))
        {
            require(geom.value("VOL_W").toInt() == w && geom.value("VOL_H").toInt() == h,
                    "Reconstructed tile dimensions do not match acquisition: " + name);
            if (m.contains("PROJECTION_COUNT"))
                require(geom.value("TOTAL_ANGLES").toInt() == m.value("PROJECTION_COUNT").toInt(),
                        "Projection count differs from acquisition: " + name);
            if (m.contains("BEGINNING_ANGLE_DEG"))
            {
                const double start = m.value("BEGINNING_ANGLE_DEG").toDouble();
                require(geom.value("ANGLE_OFFSET_DEG").isDouble()
                            && std::abs(geom.value("ANGLE_OFFSET_DEG").toDouble() - start) < 1e-4
                            && std::abs(t.value("LOGICAL_BEGINNING_ANGLE_DEG").toDouble(start) - start) < 1e-4,
                        "Inconsistent logical start angle in " + name + ". Check forward/reverse numbering.");
            }
        }
        geom.remove("COR_SHIFT");
        geom.remove("COR_AUTO");
        auto io = params.value("IO").toObject();
        require(io.value("SAVE_DEPTH").toString() == "32bit",
                "Mosaic tile must be saved as unwindowed float32: " + name);
        require(io.value("RECON_METHOD").toString() == "OfflineFBP",
                "Mosaic requires OfflineFBP tiles: " + name);
        QJsonObject settings{{"PHASE", params.value("PHASE")},
                             {"PREPROCESS", prep},
                             {"GEOMETRY", geom},
                             {"RECON_METHOD", io.value("RECON_METHOD")},
                             {"CORRECTION_MODE", io.value("CORRECTION_MODE")}};
        if (inputs.isEmpty())
            referenceSettings = settings;
        else
            require(settings == referenceSettings,
                    "Tiles use different reconstruction settings (Alpha, geometry or preprocessing).");
        QString prefix = params.value("IO").toObject().value("FILE_PREFIX").toString("Slice");
        QStringList names =
            QDir(d.directory).entryList({prefix + "_*.tif", prefix + "_*.tiff"}, QDir::Files, QDir::Name);
        require(names.size() == h, "Tile slice count mismatch: " + name);
        for (int k = 0; k < h; ++k)
        {
            const QString stem = QString("%1_%2").arg(prefix).arg(k, 4, 10, QLatin1Char('0'));
            QString path = QDir(d.directory).filePath(stem + ".tiff");
            if (!QFileInfo::exists(path))
                path = QDir(d.directory).filePath(stem + ".tif");
            require(QFileInfo::exists(path), "Missing numbered tile slice: " + path);
            d.files.append(path);
        }
        d.ix = t.value("IX").toInt(-1);
        d.iy = t.value("IY").toInt(-1);
        d.iz = t.value("IZ").toInt(-1);
        require(d.ix >= 0 && d.iy >= 0 && d.iz >= 0
                    && (!hasGrid || (d.ix < nx && d.iy < ny && d.iz < nz)), "Invalid Mosaic grid indices: " + name);
        QString cell = QString("%1/%2/%3").arg(d.ix).arg(d.iy).arg(d.iz);
        require(!gridCells.contains(cell), "Duplicate tile grid cell.");
        gridCells.insert(cell);
        // Always derive placement from the measured controller coordinates and
        // the fixed mechanical calibration.  A stale VOXEL_ORIGIN from an old
        // manifest must never override the hardware position mapping.
        d.origin = mosaicVoxelOrigin(m, t, c);
        positions.append(d.origin);
        inputs.append(d);
    }
    const double maxRadius = (w - 1) / 2.0;
    const double requested = c.reconstructionRadiusPx > 0 ? c.reconstructionRadiusPx : w * c.usableDiameter / 2;
    const double radius = std::clamp(requested, 1.0, maxRadius);
    const auto fit = mosaic::registerTiles(inputs,w,radius,stop,log);
    checkStop(&stop);
    if (!fit.warning.isEmpty()) log("Mosaic registration warning: " + fit.warning);
    for (int i=0; i<inputs.size(); ++i) {
        const auto shift=fit.corrections[i].translation;
        positions[i] += cv::Vec3d(shift.x,shift.y,0.);
        inputs[i].origin = positions[i];
    }
    // Output bounds enclose the complete translated circular support.
    // Rotation is about the support centre and does not change its radius.
    cv::Vec3d lo = positions[0], hi = positions[0] + cv::Vec3d(w, w, h);
    for (auto p : positions)
        for (int j = 0; j < 3; ++j)
        {
            lo[j] = std::min(lo[j], std::floor(p[j]));
            hi[j] = std::max(hi[j], std::ceil(p[j] + (j == 2 ? h : w)));
        }
    if (m.contains("CORE_X_UM"))
    {
        const cv::Vec3d half(c.extentX0Um / (2 * c.pixelUm), c.extentX90Um / (2 * c.pixelUm),
                             c.extentZUm / (2 * c.pixelUm));
        const cv::Vec3d centre((w - 1) / 2., (w - 1) / 2., (h - 1) / 2.);
        for (int j = 0; j < 3; ++j)
        {
            lo[j] = std::max(lo[j], std::floor(centre[j] - half[j]));
            hi[j] = std::min(hi[j], std::ceil(centre[j] + half[j] + 1));
        }
    }
    int outW = int(std::ceil(hi[0] - lo[0])), outH = int(std::ceil(hi[1] - lo[1])),
        outZ = int(std::ceil(hi[2] - lo[2]));
    require(outW > 0 && outH > 0 && outZ > 0, "Invalid output bounds.");
    require(double(outW) * outH * 16 < 4. * 1024 * 1024 * 1024,
            "Output slice working set exceeds 4 GiB; use spatial output chunks.");
    const long double outputBytes = static_cast<long double>(outW) * outH * outZ * sizeof(float);
    const long double requiredBytes = outputBytes * 1.02L + 64.0L * 1024 * 1024;
    const QString outputParent = QFileInfo(output).absolutePath();
    const QStorageInfo storage(outputParent);
    require(storage.isValid() && storage.isReady(), "Output storage is unavailable: " + outputParent);
    const long double availableBytes = static_cast<long double>(storage.bytesAvailable());
    constexpr long double gibibyte = 1024.0L * 1024 * 1024;
    log(QString("Mosaic output estimate: %1 x %2 x %3 float32, %4 GiB required, %5 GiB available.")
            .arg(outW).arg(outH).arg(outZ)
            .arg(static_cast<double>(requiredBytes / gibibyte), 0, 'f', 2)
            .arg(static_cast<double>(availableBytes / gibibyte), 0, 'f', 2));
    require(availableBytes >= requiredBytes,
            QString("Insufficient free space for Mosaic output: need %1 GiB, available %2 GiB.")
                .arg(static_cast<double>(requiredBytes / gibibyte), 0, 'f', 2)
                .arg(static_cast<double>(availableBytes / gibibyte), 0, 'f', 2));
    const QString fingerprint = QString::fromLatin1(
        QCryptographicHash::hash(QJsonDocument(m).toJson(QJsonDocument::Compact), QCryptographicHash::Sha256).toHex());
    require(QDir().mkpath(output), "Cannot create mosaic output directory.");
    QJsonObject report{{"TYPE", "CT_STREAM_MOSAIC_RECON"},
                       {"VERSION", 1},
                       {"SOURCE_SHA256", fingerprint},
                       {"COMPLETED", false},
                       {"TILE_RECON", tileReconName},
                       {"PIXEL_UM", c.pixelUm},
                       {"OUTPUT_ORIGIN", vec(lo)},
                       {"WIDTH", outW},
                       {"HEIGHT", outH},
                       {"SLICES", outZ},
                       {"BLEND", "circular-feather"}};
    report["TILE_SETTINGS"] = referenceSettings;
    report["SLICE_COORDINATE_SYSTEM"] = sliceGeometry::coordinateSystem;
    report["REGISTRATION_MODE"] = fit.report["STATUS"] == "registered" ? "global-rigid-xy" :
        fit.report["STATUS"] == "partial" ? "partial-rigid-xy" : "fixed-mechanical-positions";
    report["REGISTRATION"] = fit.report;
    if (!fit.warning.isEmpty()) report["REGISTRATION_WARNING"] = fit.warning;
    QJsonArray pp, placed;
    for (int i = 0; i < positions.size(); ++i)
    {
        pp.append(vec(positions[i]));
        const auto &d = inputs[i];
        const auto &correction = fit.corrections[i];
        const auto shift = correction.translation;
        const double centre = (w-1)*.5;
        const double cosine = std::cos(correction.radians), sine = std::sin(correction.radians);
        const auto p = positions[i]-lo;
        const QJsonArray affine{QJsonArray{cosine,-sine,p[0]+centre*(1-cosine+sine)},
                                QJsonArray{sine,cosine,p[1]+centre*(1-cosine-sine)}};
        placed.append(QJsonObject{{"DIRECTORY", tiles[i].toObject().value("DIRECTORY")},
                                  {"IX", d.ix}, {"IY", d.iy}, {"IZ", d.iz},
                                  {"MECHANICAL_POSITION_PX", vec(positions[i]-cv::Vec3d(shift.x,shift.y,0.))},
                                  {"CORRECTION_XY_PX", QJsonArray{shift.x,shift.y}},
                                  {"ROTATION_DEG", correction.radians*180./CV_PI},
                                  {"LOCAL_TO_OUTPUT_XY", affine},
                                  {"OUTPUT_ORIGIN_PX", vec(positions[i] - lo)}});
    }
    report["POSITIONS"] = pp;
    report["TILES"] = placed;
    const QString reportPath = QDir(output).filePath("reconstruction.json");
    writeJson(reportPath, report);
    try
    {
        const double feather = c.reconstructionFeatherPx > 0
            ? std::clamp(c.reconstructionFeatherPx, 1.0, radius)
            : std::max(1.0, radius * c.overlap);
        report["PROCESSING"] = QJsonObject{{"REQUESTED_RADIUS_PX", requested},
                                            {"RECONSTRUCTION_RADIUS_PX", radius},
                                            {"RECONSTRUCTION_FEATHER_PX", feather},
                                            {"INTERPOLATION_XY", "bilinear"},
                                            {"RADIOMETRIC_CORRECTION", false}};
        if (hasGrid && nx >= 2 && ny >= 2) {
            const auto coverage = checkGridCenters(inputs, nx, ny, nz, radius, maxRadius);
            report["COVERAGE"] = coverage;
            if (coverage.contains("WARNING")) log(coverage.value("WARNING").toString());
        }
        const double centre = (w - 1) / 2.;
        cv::Mat radial(w,w,CV_32F);
        cv::parallel_for_(cv::Range(0,w), [&](const cv::Range &rows) {
            for (int y=rows.start; y<rows.end; ++y) {
                auto *row = radial.ptr<float>(y);
                for (int x=0; x<w; ++x)
                    row[x] = float(std::clamp((radius-std::hypot(x-centre,y-centre))/feather,0.,1.));
            }
        });
        struct SliceCache { int iz = -1; cv::Mat a, b; };
        const bool cacheSlices = double(inputs.size()) * double(w) * double(w) * 2.0 * sizeof(float)
            < 1024.0 * 1024.0 * 1024.0;
        QVector<SliceCache> sliceCache(inputs.size());
        QElapsedTimer fusionTimer; fusionTimer.start();
        log(QString("Mosaic fusion: slice_cache=%1, parallel_rows=true, interpolation=bilinear")
                .arg(cacheSlices ? "on" : "off"));
        for (int z = 0; z < outZ; ++z)
        {
            checkStop(&stop);
            cv::Mat sum = cv::Mat::zeros(outH, outW, CV_32F), weights = cv::Mat::zeros(outH, outW, CV_32F);
            for (int i = 0; i < inputs.size(); ++i)
            {
                auto p = positions[i] - lo;
                double localZ = z - p[2];
                int iz = int(std::floor(localZ));
                if (iz < 0 || iz >= h)
                    continue;
                cv::Mat a, b;
                if (cacheSlices)
                {
                    auto &cache = sliceCache[i];
                    if (cache.iz + 1 == iz && !cache.b.empty()) {
                        cache.a = cache.b;
                        cache.b = iz + 1 < h ? readImageFile(inputs[i].files[iz + 1]) : cache.a;
                        cache.iz = iz;
                    } else if (cache.iz != iz) {
                        cache.a = readImageFile(inputs[i].files[iz]);
                        cache.b = iz + 1 < h ? readImageFile(inputs[i].files[iz + 1]) : cache.a;
                        cache.iz = iz;
                    }
                    a = cache.a; b = cache.b;
                }
                else
                {
                    a = readImageFile(inputs[i].files[iz]);
                    b = iz + 1 < h ? readImageFile(inputs[i].files[iz + 1]) : a;
                }
                require(a.type() == CV_32F && b.type() == CV_32F && a.size() == cv::Size(w,w) && b.size() == a.size(),
                        "Wrong tile slice type or size: " + inputs[i].files[iz]);
                const float fz = float(localZ - iz);
                const double zWeight = std::min(1., std::min(localZ + 1., h - localZ) / std::max(1., h * c.overlap / 2));
                cv::Mat plane = a, interpolated;
                if (fz>0) {
                    cv::addWeighted(a,1.-fz,b,fz,0.,interpolated);
                    plane=interpolated;
                }
                require(cv::checkRange(plane), "Non-finite reconstructed sample during fusion.");
                accumulateRigid(plane, radial, {p[0]+centre, p[1]+centre}, fit.corrections[i].radians,
                                float(zWeight), sum, weights);
                checkStop(&stop);
            }
            cv::parallel_for_(cv::Range(0, outH), [&](const cv::Range &rows) {
                for (int y = rows.start; y < rows.end; ++y) {
                    float *sv = sum.ptr<float>(y);
                    const float *wv = weights.ptr<float>(y);
                    for (int x = 0; x < outW; ++x)
                        sv[x] = wv[x] > 1.e-5f ? sv[x] / wv[x] : 0.f;
                }
            });
            QString error;
            require(writeImageFile(QDir(output).filePath(QString("Slice_%1.tif").arg(z + 1, 7, 10, QLatin1Char('0'))),
                                   sum, &error),
                    error);
            if (z % 32 == 0 || z == outZ - 1)
                log(QString("Mosaic saved %1/%2 slices (%3 x %4), elapsed=%5 s.")
                        .arg(z + 1).arg(outZ).arg(outW).arg(outH)
                        .arg(fusionTimer.elapsed() / 1000.0, 0, 'f', 1));
        }
        report["FUSION_SECONDS"] = fusionTimer.elapsed() / 1000.0;
        report["COMPLETED"] = true;
        writeJson(reportPath, report);
        log("Mosaic fusion completed.");
    }
    catch (const std::exception &e)
    {
        report["ERROR"] = QString::fromUtf8(e.what());
        writeJson(reportPath, report);
        throw;
    }
}
} // namespace ct
