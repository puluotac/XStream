#include "core/stitch/Mosaic.h"
#include "core/stitch/MosaicFusion.h"
#include "core/stitch/MosaicPipeline.h"
#include "core/stitch/MosaicPairs.h"
#include "core/common/SliceGeometry.h"
#include "core/io/ImageFileIo.h"
#include <QCryptographicHash>
#include <QDir>
#include <QDateTime>
#include <QFile>
#include <QElapsedTimer>
#include <QFileInfo>
#include <QHash>
#include <QJsonArray>
#include <QJsonDocument>
#include <QSaveFile>
#include <QLockFile>
#include <QUuid>
#include <QRegularExpression>
#include <QSet>
#include <QStorageInfo>
#include <QThread>
#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>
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

MosaicCoveragePlan mosaicCoveragePlan(const MosaicConfig &c, int width, int height)
{
    require(std::isfinite(c.pixelUm) && c.pixelUm > 0 && width > 0 && height > 0,
            "Invalid projection size or pixel calibration.");
    MosaicCoveragePlan plan;
    const double x = c.previewX0Count>1 ? std::abs(c.previewX0StepUm)/c.pixelUm : 0.;
    const double y = c.previewX90Count>1 ? std::abs(c.previewX90StepUm)/c.pixelUm : 0.;
    const double z = c.previewZCount>1 ? std::abs(c.previewZStepUm)/c.pixelUm : 0.;
    plan.hasXY = c.previewX0Count>1 || c.previewX90Count>1;
    plan.hasZ = c.previewZCount>1;
    plan.repeatedPosition = (c.previewX0Count>1 && x==0) || (c.previewX90Count>1 && y==0)
                         || (plan.hasZ && z==0);
    plan.radiusThreshold = .5*std::hypot(x,y);
    plan.maximumRadius = .5*(width-1);
    plan.zOverlap = height-z;
    return plan;
}

double mosaicCellRadius(const std::array<cv::Point2d,4> &corners)
{
    // Clip each site's Voronoi polygon against the other three bisectors.
    // Within it, distance to the nearest site is convex and its maximum
    // is attained at a vertex. A skew quadrilateral's centroid can miss it.
    double bound=0;
    for (const auto &site : corners) {
        std::vector<cv::Point2d> cell(corners.begin(),corners.end());
        for (const auto &other : corners) {
            const auto n=other-site;
            if (n.dot(n)<1e-18 || cell.empty()) continue;
            const auto mid=(other+site)*.5;
            std::vector<cv::Point2d> kept;
            auto a=cell.back();
            double da=(a-mid).dot(n);
            for (auto b : cell) {
                const double db=(b-mid).dot(n);
                if ((da<=0)!=(db<=0)) kept.push_back(a+(b-a)*(da/(da-db)));
                if (db<=0) kept.push_back(b);
                a=b;
                da=db;
            }
            cell.swap(kept);
        }
        for (auto p : cell) bound=std::max(bound,cv::norm(p-site));
    }
    return bound;
}

namespace
{
using mosaic::DiskTile;

QString jsonFingerprint(const QJsonObject &object)
{
    return QString::fromLatin1(QCryptographicHash::hash(
        QJsonDocument(object).toJson(QJsonDocument::Compact), QCryptographicHash::Sha256).toHex());
}

mosaic::Registration reuseRegistration(const QJsonObject &reference, const QString &sourceFingerprint,
                                       const QVector<DiskTile> &inputs, const QJsonArray &manifestTiles,
                                       int width, int height)
{
    require(reference.value("TYPE") == "CT_STREAM_MOSAIC_RECON" && reference.value("COMPLETED").toBool()
                && reference.value("SOURCE_SHA256") == sourceFingerprint
                && reference.value("SLICE_COORDINATE_SYSTEM") == sliceGeometry::coordinateSystem,
            "A completed registration from this Mosaic acquisition is required.");
    const auto referenceGeometry = reference.value("TILE_SETTINGS").toObject().value("GEOMETRY").toObject();
    require(referenceGeometry.value("VOL_W").toInt() == width && referenceGeometry.value("VOL_H").toInt() == height,
            "Registration reference has different tile dimensions.");
    mosaic::Registration fit;
    fit.report = reference.value("REGISTRATION").toObject();
    require(fit.report.value("STATUS") == "registered",
            "Registration reference must have a complete image-based fit.");
    fit.volumetric = fit.report.value("METHOD") == "motor-seeded-volume-ncc";
    fit.warning = reference.value("REGISTRATION_WARNING").toString();
    if (reference.contains("GEOMETRY_CORRECTION")) {
        const auto correction = reference.value("GEOMETRY_CORRECTION").toObject();
        const auto values = correction.value("COEFFICIENTS_PX").toArray();
        fit.geometry.xyRadius = correction.value("XY_NORMALIZATION_PX").toDouble();
        fit.geometry.zRadius = correction.value("Z_NORMALIZATION_PX").toDouble();
        require(fit.volumetric && correction.value("MODEL") == "row-and-radius-polynomial-v1"
                    && values.size() == 6 && fit.geometry.xyRadius == width * .5
                    && fit.geometry.zRadius == height * .5, "Registration reference has incompatible local coordinates.");
        for (int i = 0; i < 6; ++i)
            fit.geometry.coefficients[i] = values[i].toDouble(std::numeric_limits<double>::quiet_NaN());
        require(fit.geometry.plausible(), "Registration reference has invalid geometric correction.");
    }
    QHash<QString, QJsonObject> poses;
    for (const auto &entry : reference.value("TILES").toArray()) {
        const auto tile = entry.toObject();
        poses.insert(tile.value("DIRECTORY").toString(), tile);
    }
    require(poses.size() == inputs.size(), "Registration reference has a different tile list.");
    fit.corrections.resize(inputs.size());
    const double invalid = std::numeric_limits<double>::quiet_NaN();
    for (int i = 0; i < inputs.size(); ++i) {
        const auto pose = poses.value(manifestTiles[i].toObject().value("DIRECTORY").toString());
        const auto xy = pose.value("CORRECTION_XY_PX").toArray();
        const auto affine = pose.value("LOCAL_TO_OUTPUT_XYZ").toArray();
        require(xy.size() == 2 && affine.size() == 3 && unvec(pose.value("MECHANICAL_POSITION_PX").toArray()) == inputs[i].origin,
                "Registration reference has an incomplete or mismatched tile pose.");
        auto &tile = fit.corrections[i];
        tile.translation = {xy[0].toDouble(invalid), xy[1].toDouble(invalid)};
        tile.zShift = pose.value("CORRECTION_Z_PX").toDouble(invalid);
        tile.radians = pose.value("ROTATION_RAD").toDouble(pose.value("ROTATION_DEG").toDouble(invalid) * CV_PI / 180.);
        require(cv::norm(cv::Vec3d(tile.translation.x, tile.translation.y, tile.zShift)) <= std::max(128., .08 * width)
                    && std::abs(tile.radians) <= 2.000001 * CV_PI / 180., "Invalid translation or rotation in registration reference.");
        for (int row = 0; row < 3; ++row) {
            const auto values = affine[row].toArray();
            require(values.size() == 4, "Invalid transformation matrix in registration reference.");
            for (int col = 0; col < 3; ++col) tile.linear(row, col) = values[col].toDouble(invalid);
        }
        const double scale = std::cbrt(cv::determinant(tile.linear));
        require(std::abs(scale - 1.) <= .008001, "Invalid scale in registration reference.");
        const auto rotation = tile.linear * (1. / scale);
        require(cv::norm(rotation.t() * rotation - cv::Matx33d::eye()) < 1.e-8
                    && cv::trace(rotation) >= 1. + 2. * std::cos(2.000001 * CV_PI / 180.)
                    && rotation(2, 2) >= std::cos(.500001 * CV_PI / 180.),
                "Invalid rigid rotation in registration reference.");
    }
    fit.report["REFERENCE_SHA256"] = jsonFingerprint(reference);
    return fit;
}

// Keep the original center-only count for comparison with past reports.
QJsonObject checkGridCoverage(const QVector<DiskTile> &inputs,
                              const QVector<mosaic::Placement> &poses, int nx, int ny, int nz,
                              int height, double radius, double maxRadius,
                              const mosaic::GeometryCorrection &geometry)
{
    QVector<mosaic::Placement> grid(inputs.size());
    for (int index=0;index<inputs.size();++index) {
        const auto &tile=inputs[index];
        grid[(tile.iz*ny+tile.iy)*nx+tile.ix]=poses[index];
    }
    const auto interval=[&](const mosaic::Placement &p) {
        const double h=(height-1)*.5;
        const double radial = radius * (1. + geometry.xyScaleChange(radius));
        const double edge = radial * std::hypot(p.linear(2,0), p.linear(2,1))
            + std::abs(p.linear(2,2)) * geometry.zDisplacement(radius);
        return cv::Vec2d(p.center[2]-p.linear(2,2)*h+edge,
                         p.center[2]+p.linear(2,2)*(h+1.)-edge);
    };
    const auto center=[](const mosaic::Placement &p,double z) {
        const double local=(z-p.center[2])/p.linear(2,2);
        return cv::Point2d(p.center[0]+local*p.linear(0,2),p.center[1]+local*p.linear(1,2));
    };
    const auto inPlaneScale=[&](const mosaic::Placement &p) {
        // Largest singular value of the inverse cross-section map
        // gives a conservative inscribed circle in the output XY plane.
        const auto &a=p.inverse;
        const double xx=a(0,0)*a(0,0)+a(1,0)*a(1,0);
        const double yy=a(0,1)*a(0,1)+a(1,1)*a(1,1);
        const double xy=a(0,0)*a(0,1)+a(1,0)*a(1,1);
        const double projected = 1. / std::sqrt(.5 * (xx+yy+std::hypot(xx-yy,2*xy)));
        return projected * (1. - geometry.xyScaleChange(maxRadius));
    };
    double threshold=0,centroidThreshold=0;
    int uncovered=0,cells=0,xyPairsAtRisk=0,xyIntervalsMissing=0;
    // Track the common height interval of each XY layer as well as the
    // overlap across layers at each grid cell.
    QVector<cv::Vec2d> intervals;
    for (const auto &p : grid) intervals.append(interval(p));
    const auto checkPair = [&](int i, int j) {
        const double lo = std::max(intervals[i][0], intervals[j][0]);
        const double hi = std::min(intervals[i][1], intervals[j][1]);
        if (hi <= lo) {
            ++xyIntervalsMissing;
            return;
        }
        const auto &a = grid[i], &b = grid[j];
        const double span = std::max(cv::norm(center(a, lo) - center(b, lo)),
                                     cv::norm(center(a, hi) - center(b, hi)));
        const double required = .5 * span / std::min(inPlaneScale(a), inPlaneScale(b));
        threshold = std::max(threshold, required);
        if (radius <= required) ++xyPairsAtRisk;
    };
    for (int z = 0; z < nz; ++z)
        for (int y = 0; y < ny; ++y)
            for (int x = 0; x < nx; ++x) {
                const int i = (z * ny + y) * nx + x;
                if (x + 1 < nx) checkPair(i, i + 1);
                if (y + 1 < ny) checkPair(i, i + nx);
            }
    int checked = 0, cellsWithoutCommonHeight = 0;
    for (int z = 0; z < nz; ++z)
        for (int y = 0; y + 1 < ny; ++y)
            for (int x = 0; x + 1 < nx; ++x)
            {
                const int i = (z * ny + y) * nx + x;
                const std::array<int,4> indices{i,i+1,i+nx+1,i+nx};
                double lo=-std::numeric_limits<double>::infinity();
                double hi=std::numeric_limits<double>::infinity();
                double scale=std::numeric_limits<double>::infinity();
                for (int j : indices) {
                    lo=std::max(lo,intervals[j][0]);
                    hi=std::min(hi,intervals[j][1]);
                    scale=std::min(scale,inPlaneScale(grid[j]));
                }
                if (hi <= lo) {
                    ++cellsWithoutCommonHeight;
                    continue;
                }
                ++checked;
                double largest=0,centroid=0;
                // For tilted cylinders evaluate the endpoints and midpoint
                // of the common interval. This is a sampled geometry check.
                for (auto zLevel : {lo,(lo+hi)*.5,hi}) {
                    std::array<cv::Point2d,4> centers;
                    for (int k=0;k<4;++k) centers[k]=center(grid[indices[k]],zLevel);
                    const auto middle=(centers[0]+centers[1]+centers[2]+centers[3])*.25;
                    double nearest=std::numeric_limits<double>::infinity();
                    for (auto p : centers) nearest=std::min(nearest,cv::norm(p-middle));
                    centroid=std::max(centroid,nearest/scale);
                    largest=std::max(largest,mosaicCellRadius(centers)/scale);
                }
                if (radius<=centroid) ++uncovered;
                if (radius<=largest) ++cells;
                threshold=std::max(threshold,largest);
                centroidThreshold=std::max(centroidThreshold,centroid);
            }
    QJsonObject result{{"CHECKED_XY_CENTERS", checked},
                       {"UNCOVERED_XY_CENTERS", uncovered}, {"RADIUS_THRESHOLD_PX", threshold},
                       {"CENTROID_THRESHOLD_PX",centroidThreshold}, {"XY_CELLS_AT_RISK",cells},
                       {"XY_PAIRS_AT_RISK", xyPairsAtRisk},
                       {"XY_PAIRS_WITHOUT_COMMON_HEIGHT", xyIntervalsMissing},
                       {"XY_CELLS_WITHOUT_COMMON_HEIGHT", cellsWithoutCommonHeight},
                       {"RADIUS_MARGIN_PX",radius-threshold}};
    QStringList warnings;
    int zGaps=0;
    double zOverlap=std::numeric_limits<double>::infinity();
    for (int i=0;i<(nz-1)*nx*ny;++i) {
        const auto a=intervals[i], b=intervals[i+nx*ny];
        const double overlap=std::min(a[1],b[1])-std::max(a[0],b[0]);
        zOverlap=std::min(zOverlap,overlap);
        if (overlap<=0) ++zGaps;
    }
    if (nz>1) {
        result["MIN_COMMON_Z_PX"]=zOverlap;
        result["Z_NEIGHBOURS_AT_RISK"]=zGaps;
        if (zGaps) warnings.append(QStringLiteral("Z coverage warning: %1 neighbouring stacks lack common axial support.").arg(zGaps));
    }
    if (xyIntervalsMissing || cellsWithoutCommonHeight)
        warnings.append(QStringLiteral("Some XY neighbours have no shared height interval."));
    if (cells > 0 || xyPairsAtRisk > 0) {
        const auto hint = threshold < maxRadius
            ? QStringLiteral("Use R >= %1 px for these cells.").arg(std::floor(threshold) + 1, 0, 'f', 0)
            : QStringLiteral("Reduce the X0/X90 spacing on the next scan.");
        warnings.append(QStringLiteral("Mosaic coverage warning: R=%1 px may leave gaps at %2 XY pairs and %3 four-tile junctions. %4")
                                .arg(radius, 0, 'f', 1).arg(xyPairsAtRisk).arg(cells).arg(hint));
    }
    if (!warnings.isEmpty()) result["WARNING"]=warnings.join('\n');
    return result;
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
namespace
{
void loadTiles(const QString &manifest,const QJsonObject &m,const QJsonArray &tiles,
               const MosaicConfig &c,const QString &tileReconName,const std::atomic_bool &stop,
               bool inventory,QVector<DiskTile> &inputs,QJsonObject &referenceSettings,
               QVector<cv::Vec3d> &positions)
{
    QString root = QFileInfo(manifest).absolutePath();
    QSet<QString> gridCells, directories;
    const int w=m.value("IMAGE_WIDTH").toInt(),h=m.value("IMAGE_HEIGHT").toInt();
    const int nx=m.value("X0_COUNT").toInt(),ny=m.value("X90_COUNT").toInt(),nz=m.value("Z_COUNT").toInt();
    const bool hasGrid=m.contains("X0_COUNT") || m.contains("X90_COUNT") || m.contains("Z_COUNT");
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
        d.corShift=geom.value("COR_SHIFT").toDouble();
        geom.remove("COR_SHIFT");
        geom.remove("COR_AUTO");
        auto io = params.value("IO").toObject();
        require(io.value("SAVE_DEPTH").toString() == "32bit",
                "Mosaic tile must be saved as unwindowed float32: " + name);
        require(io.value("RECON_METHOD").toString() == "OfflineFBP",
                "Mosaic requires OfflineFBP tiles: " + name);
        const auto stripe = params.value("STRIPE").toObject();
        QJsonObject settings{{"PHASE", params.value("PHASE")},
                              {"STRIPE", stripe.value("ENABLE").toBool() ? stripe : QJsonObject{}},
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
        const auto names=QDir(d.directory).entryInfoList(
            {prefix + "_*.tif",prefix + "_*.tiff"},QDir::Files,QDir::Name);
        require(names.size() == h, "Tile slice count mismatch: " + name);
        const auto filenameKey = [](const QString &filename) {
#ifdef Q_OS_WIN
            return filename.toCaseFolded();
#else
            return filename;
#endif
        };
        QHash<QString, QString> filenames;
        QCryptographicHash key(QCryptographicHash::Sha256);
        // Relative identities survive moving the experiment to another SSD.
        key.addData(m.value("EXPERIMENT_ID").toString().toUtf8());
        key.addData((name+"/"+tileReconName).toUtf8());
        key.addData(QJsonDocument(result).toJson(QJsonDocument::Compact));
        key.addData(QJsonDocument(t).toJson(QJsonDocument::Compact));
        for (const auto &file:names) {
            const QString filename=file.fileName();
            filenames.insert(filenameKey(filename),filename);
            if (inventory) {
                key.addData(filename.toUtf8());
                key.addData(QByteArray::number(file.size())+":"+QByteArray::number(file.lastModified().toMSecsSinceEpoch()));
            }
        }
        const QDir tileDirectory(d.directory);
        d.files.reserve(h);
        for (int k = 0; k < h; ++k)
        {
            const QString stem = QString("%1_%2").arg(prefix).arg(k, 4, 10, QLatin1Char('0'));
            QString filename = filenames.value(filenameKey(stem + ".tiff"));
            if (filename.isEmpty()) filename = filenames.value(filenameKey(stem + ".tif"));
            require(!filename.isEmpty(), "Missing numbered tile slice: " + tileDirectory.filePath(stem));
            d.files.append(tileDirectory.filePath(filename));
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
        for (int axis = 0; axis < 3; ++axis)
            require(std::isfinite(d.origin[axis]) &&
                        std::abs(d.origin[axis]) <= double(std::numeric_limits<int>::max() / 2),
                    "Mosaic tile position is outside the supported pixel range: " + name);
        if (inventory) {
            key.addData(QJsonDocument(vec(d.origin)).toJson(QJsonDocument::Compact));
            d.identity=key.result().toHex();
        }
        positions.append(d.origin);
        inputs.append(d);
    }
}
} // namespace

int prepareMosaicPairs(const QString &manifest,const QString &tileDirectory,double radius,
                       mosaic::PairCache &cache,const std::atomic_bool &stop)
{
    checkStop(&stop);
    const auto m=readJson(manifest);
    const auto tiles=m.value("TILES").toArray();
    const int w=m.value("IMAGE_WIDTH").toInt(),h=m.value("IMAGE_HEIGHT").toInt();
    if (m.value("TYPE")!="CT_STREAM_MOSAIC" || w<128 || h<4 || tiles.size()<2) return 0;
    const auto c=MosaicConfig::fromJson(m.value("CONFIG").toObject());
    if (!(c.pixelUm>0.) || !(radius>0.)) return 0;
    QJsonObject center;
    for (const auto &value:tiles)
        if (value.toObject().value("DIRECTORY")==tileDirectory) center=value.toObject();
    if (!center.value("COMPLETED").toBool()) return 0;
    QJsonArray local;
    const auto pending=m.value("PENDING_RETAKES").toArray();
    if (pending.contains(center.value("INDEX"))) return 0;
    const QDir root=QFileInfo(manifest).dir();
    for (const auto &value:tiles) {
        const auto t=value.toObject();
        if (!t.value("COMPLETED").toBool() || pending.contains(t.value("INDEX"))) continue;
        qint64 distance=0;
        for (auto k:{"IX","IY","IZ"})
            distance+=std::abs(qint64(t.value(k).toInt())-center.value(k).toInt());
        if (distance>1) continue;
        const QString name=t.value("DIRECTORY").toString();
        if (name.isEmpty() || name==".." || name=="." || name.contains('/') || name.contains('\\')) continue;
        const auto record=root.filePath(name+"/Recon/reconstruction.json");
        if (QFileInfo::exists(record) && readJson(record).value("STATUS")=="done") local.append(t);
    }
    if (local.size()<2) return 0;
    QVector<DiskTile> inputs;
    QJsonObject settings;
    QVector<cv::Vec3d> positions;
    loadTiles(manifest,m,local,c,"Recon",stop,true,inputs,settings,positions);
    const mosaic::Matching opts{&cache,1,true,root.filePath("MosaicPairs")};
    const auto log=[](const QString &){};
    radius=std::min(radius,(w-1)*.5);
    // Z_COUNT is the final planned grid even if the second height has not
    // arrived. The first row must use the same matcher as the eventual fit.
    const auto fit=m.value("Z_COUNT").toInt()>1
        ? mosaic::registerVolumes(inputs,w,radius,"auto",stop,log,opts)
        : mosaic::registerTiles(inputs,w,radius,stop,log,opts);
    if (fit.report.value("PAIR_SAVE_ERRORS").toInt()>0)
        throw std::runtime_error("Cannot save pair observations. Check free disk space and permissions.");
    return fit.report.value("MATCHED_NOW").toInt();
}

void stitchMosaic(const QString &manifest, const QString &output, const QString &tileReconName,
                  std::atomic_bool &stop, const MosaicLog &log,
                  const QJsonObject &processing,mosaic::PairCache *cache)
{
    const auto m = readJson(manifest);
    require(m.value("TYPE").toString() == "CT_STREAM_MOSAIC" && m.value("COMPLETED").toBool(),
            "Completed mosaic acquisition manifest required.");
    require(!tileReconName.isEmpty() && tileReconName != "." && tileReconName != ".." && !tileReconName.contains('/') &&
                !tileReconName.contains('\\'),
            "Tile reconstruction must be a directory name.");
    const bool resume=processing.value("RESUME").toBool();
    const QFileInfo target(output);
    require(!target.isSymLink() && !target.isJunction() && (!target.exists() || (resume && target.isDir())),
            "Choose a new mosaic output directory; existing output is never overwritten.");
    QLockFile outputLock(target.absoluteFilePath()+".lock");
    outputLock.setStaleLockTime(0);
    require(outputLock.tryLock(0),"Mosaic output is locked or not writable: "+output);
    const bool existing=QFileInfo::exists(output);
    require(!existing || resume,"Mosaic output already exists.");
    const QString reportPath=QDir(output).filePath("reconstruction.json");
    require(!QFileInfo(reportPath).isSymLink(),"Linked Mosaic report is not a valid recovery target.");
    const bool continuing=existing && !QDir(output).isEmpty(QDir::AllEntries|QDir::NoDotAndDotDot|QDir::Hidden);
    const auto previous=continuing ? readJson(reportPath) : QJsonObject{};
    if (continuing && previous["TYPE"]=="CT_STREAM_MOSAIC_RECON" &&
        previous["VERSION"]==2 && previous["OUTPUT_KIND"]=="volume")
        throw MosaicInputsChanged("An older volume has no restart information. Original preserved.");
    require(!continuing || (previous["TYPE"]=="CT_STREAM_MOSAIC_RECON" &&
            previous["VERSION"].toInt()==3 && previous["OUTPUT_KIND"]=="volume" &&
            !processing.value("REGISTRATION_ONLY").toBool()),"Not a resumable Mosaic output. Original preserved.");
    auto config = m.value("CONFIG").toObject();
    require(config.value("PIXEL_UM").isDouble(), "Missing effective pixel size in Mosaic manifest.");
    for (const auto *key : {"RECONSTRUCTION_RADIUS_PX", "RECONSTRUCTION_FEATHER_PX"})
        if (processing.contains(key)) config[key] = processing.value(key);
    const auto c = MosaicConfig::fromJson(config);
    const int w = m.value("IMAGE_WIDTH").toInt(), h = m.value("IMAGE_HEIGHT").toInt();
    require(w >= 8 && h >= 4 && c.pixelUm > 0 && std::isfinite(c.pixelUm)
                && c.overlap >= 0 && c.overlap < 1,
            "Invalid mosaic reconstruction parameters.");
    auto tiles = m.value("TILES").toArray();
    require(!tiles.empty() && tiles.size() <= 10000, "Invalid tile list.");
    const bool hasGrid = m.contains("X0_COUNT") || m.contains("X90_COUNT") || m.contains("Z_COUNT");
    const int nx = m.value("X0_COUNT").toInt(), ny = m.value("X90_COUNT").toInt(), nz = m.value("Z_COUNT").toInt();
    if (hasGrid)
        require(nx > 0 && ny > 0 && nz > 0 && nx <= tiles.size() && ny <= tiles.size() && nz <= tiles.size()
                    && qint64(nx) * ny * nz == tiles.size(), "Mosaic tile count does not match X0/X90/Z grid.");
    QVector<DiskTile> inputs;
    QJsonObject referenceSettings;
    QVector<cv::Vec3d> positions;
    loadTiles(manifest,m,tiles,c,tileReconName,stop,true,inputs,referenceSettings,positions);
    mosaic::PairCache diskPairs;
    if (resume && !cache) cache=&diskPairs;
    mosaic::Matching matching{cache};
    matching.checkpointDir=QFileInfo(manifest).dir().filePath("MosaicPairs");
    const int defaultMatchWorkers=std::clamp(QThread::idealThreadCount()/8,1,4);
    matching.workers=std::clamp(processing.value("MATCH_WORKERS").toInt(defaultMatchWorkers),1,4);
    const double maxRadius = (w - 1) / 2.0;
    const double requested = c.reconstructionRadiusPx > 0 ? c.reconstructionRadiusPx : w * c.usableDiameter / 2;
    const double radius = std::clamp(requested, 1.0, maxRadius);
    const QString mode=processing.value("REGISTRATION_MODEL").toString("auto");
    require(mode=="auto" || mode=="xy" || mode=="axial" || mode=="rigid-3d" ||
            mode=="similarity-3d" || mode=="detector-geometry" || mode=="mechanical",
            "Unknown Mosaic registration model.");
    const bool multiHeight=std::any_of(inputs.cbegin(),inputs.cend(),[&](const DiskTile &t){
        return t.iz!=inputs.front().iz;
    });
    const QString fingerprint = jsonFingerprint(m);
    const QString referencePath = processing.value("REGISTRATION_FROM").toString().trimmed();
    mosaic::Registration fit;
    mosaic::PairCache::Verified session;
    bool validated=false;
    const bool remember=cache && mode=="auto" && referencePath.isEmpty();
    if (remember) {
        auto stable=referenceSettings;
        stable.remove("STRIPE");
        auto phase=stable.value("PHASE").toObject();
        phase.remove("ALPHA_RATIO");
        stable["PHASE"]=phase;
        stable["SOURCE"]=fingerprint;
        stable["RADIUS"]=radius;
        stable["MANIFEST"]=QFileInfo(manifest).absoluteFilePath();
        QJsonArray centers;
        QCryptographicHash inventory(QCryptographicHash::Sha256);
        for (const auto &tile:inputs) {
            centers.append(tile.corShift);
            inventory.addData(tile.identity);
        }
        stable["COR_SHIFTS"]=centers;
        session.geometry=jsonFingerprint(stable).toLatin1();
        session.pipeline=jsonFingerprint(referenceSettings).toLatin1();
        session.inventory=inventory.result();
        const auto prior=cache->previous();
        if (prior.geometry==session.geometry && prior.inventory==session.inventory &&
            prior.pipeline==session.pipeline) {
            fit=prior.fit;
            validated=true;
            fit.report["ORIGINAL_SECONDS"]=fit.report.value("SECONDS");
            fit.report["REUSE"]="unchanged-tiles";
            fit.report["SECONDS"]=0.;
            fit.report["MATCHED_NOW"]=0;
            fit.report["CACHED_PAIRS"]=qint64(fit.checks.size());
        } else if (prior.geometry==session.geometry && prior.pipeline!=session.pipeline) {
            QElapsedTimer timer;
            timer.start();
            validated=mosaic::validatePrevious(inputs,prior.fit,w,h,radius,stop);
            if (validated) {
                fit=prior.fit;
                fit.report["ORIGINAL_SECONDS"]=fit.report.value("SECONDS");
                fit.report["REUSE"]="verified-overlaps";
                fit.report["SECONDS"]=timer.elapsed()/1000.;
                fit.report["MATCHED_NOW"]=0;
                fit.report["CACHED_PAIRS"]=qint64(fit.checks.size());
                log("Mosaic verified previous geometry at multiple heights on every overlap.");
            } else {
                log("Mosaic overlap check inconclusive. Recomputing registration.");
            }
        }
    }
    if (!referencePath.isEmpty()) {
        require(mode == "auto", "Select either a registration reference or an explicit registration model.");
        fit = reuseRegistration(readJson(referencePath), fingerprint, inputs, tiles, w, h);
        log(QString("Mosaic reusing registration for %1 tiles from %2.").arg(inputs.size()).arg(referencePath));
    } else if (mode=="mechanical") {
        fit.corrections.resize(inputs.size());
        fit.report={{"METHOD","mechanical"},{"STATUS","requested"},{"Z_MODE","measured"}};
    } else if (!validated && mode!="xy" && (multiHeight || mode!="auto")) {
        fit=mosaic::registerVolumes(inputs,w,radius,mode,stop,log,matching);
    } else if (!validated) {
        fit=mosaic::registerTiles(inputs,w,radius,stop,log,matching);
    }
    if (remember && !validated && fit.report["STATUS"]=="registered" && fit.warning.isEmpty()) {
        session.fit=fit;
        cache->remember(std::move(session));
    }
    if (fit.report.value("CACHED_PAIRS").toInt())
        log(QString("Mosaic reused %1 neighbour pairs.").arg(fit.report.value("CACHED_PAIRS").toInt()));
    if (fit.report.value("PAIR_SAVE_ERRORS").toInt())
        log("Mosaic pair checkpoint write failed. The affected matches may need recomputing after restart.");
    checkStop(&stop);
    if (!fit.warning.isEmpty()) log("Mosaic registration warning: " + fit.warning);
    QVector<mosaic::Placement> placements;
    const cv::Vec3d half((w-1)*.5,(w-1)*.5,(h-1)*.5);
    const double infinity = std::numeric_limits<double>::infinity();
    cv::Vec3d lo(infinity, infinity, infinity), hi(-infinity, -infinity, -infinity);
    for (int i=0; i<inputs.size(); ++i) {
        auto p=mosaic::placement(inputs[i], fit.corrections[i], w, h, fit.volumetric, fit.geometry);
        placements.append(p);
        positions[i]=p.center-half;
        for (int j=0;j<3;++j) {
            if (j == 2 && fit.volumetric) {
                // Bilinear interpolation extends the discrete radial mask
                // by less than two pixels at its boundary.
                const auto axial = mosaic::axialRange(p, h, radius + 2., fit.geometry);
                lo[j] = std::min(lo[j], std::ceil(axial[0] - 1.e-8));
                hi[j] = std::max(hi[j], std::ceil(axial[1] - 1.e-8));
                continue;
            }
            const double lower=p.center[j]-p.extent[j];
            const double upper=p.center[j]+p.extent[j]+std::abs(p.linear(j,2))*(j==2 ? 1. : 0.);
            // Round harmless floating-point error on nominal integer bounds.
            lo[j]=std::min(lo[j],std::floor(lower+1.e-8));
            hi[j]=std::max(hi[j],std::ceil(upper+(j==2 ? 0. : 1.)-1.e-8));
        }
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
    const cv::Vec3d span=hi-lo;
    for (int j=0;j<3;++j) require(std::isfinite(span[j]) && span[j]>=1 && span[j]<=std::numeric_limits<int>::max(),
                                  "Invalid Mosaic output bounds.");
    const int outW=int(std::ceil(span[0])), outH=int(std::ceil(span[1])), totalZ=int(std::ceil(span[2]));
    const bool registrationOnly=processing.value("REGISTRATION_ONLY").toBool();
    const int firstZ=processing.value("OUTPUT_FIRST_SLICE").toInt(0);
    const int outZ=processing.value("OUTPUT_SLICE_COUNT").toInt(totalZ-firstZ);
    require(firstZ>=0 && firstZ<totalZ && outZ>0 && outZ<=totalZ-firstZ,"Invalid output Z interval.");
    // Each output plane stays a classic TIFF. Row blocks cap memory even on
    // wide grids with hundreds of millions of voxels per plane.
    require(double(outW)*outH*sizeof(float)<double(std::numeric_limits<quint32>::max())-1024.,
            "Each float32 slice must fit the classic TIFF size limit.");
    QJsonObject report{{"TYPE", "CT_STREAM_MOSAIC_RECON"},
                       {"VERSION", 3},
                       {"SOURCE_SHA256", fingerprint},
                       {"COMPLETED", false},
                       {"TILE_RECON", tileReconName},
                       {"PIXEL_UM", c.pixelUm},
                       {"OUTPUT_ORIGIN", vec(lo+cv::Vec3d(0.,0.,firstZ))},
                       {"FULL_OUTPUT_ORIGIN",vec(lo)},
                       {"FULL_OUTPUT_SLICES",totalZ},
                       {"OUTPUT_FIRST_SLICE",firstZ},
                       {"OUTPUT_KIND",registrationOnly ? "registration" : "volume"},
                       {"WRITTEN_SLICES",0},
                       {"WIDTH", outW},
                       {"HEIGHT", outH},
                       {"SLICES", outZ},
                       {"BLEND", "circular-feather"}};
    report["TILE_SETTINGS"] = referenceSettings;
    report["SLICE_COORDINATE_SYSTEM"] = sliceGeometry::coordinateSystem;
    const bool matched=fit.report.value("STATUS")=="registered" || fit.report.value("STATUS")=="partial";
    if (matched && fit.volumetric)
        report["REGISTRATION_MODE"]=fit.report.value("MODEL");
    else
        report["REGISTRATION_MODE"]=fit.report["STATUS"]=="registered" ? "global-rigid-xy" :
            fit.report["STATUS"]=="partial" ? "partial-rigid-xy" : "fixed-mechanical-positions";
    report["REGISTRATION"] = fit.report;
    if (!fit.warning.isEmpty()) report["REGISTRATION_WARNING"] = fit.warning;
    if (fit.geometry.active()) {
        QJsonArray coefficients;
        for (double value : fit.geometry.coefficients.val) coefficients.append(value);
        report["GEOMETRY_CORRECTION"] = QJsonObject{
            {"MODEL", "row-and-radius-polynomial-v1"},
            {"COEFFICIENTS_PX", coefficients},
            {"XY_NORMALIZATION_PX", fit.geometry.xyRadius},
            {"Z_NORMALIZATION_PX", fit.geometry.zRadius},
            {"LOCAL_CENTER_XYZ_PX", vec(half)},
            {"ORDER", "correct-local-coordinates-then-apply-affine"}};
    }
    QJsonArray pp, placed;
    for (int i = 0; i < positions.size(); ++i)
    {
        pp.append(vec(positions[i]));
        const auto &d = inputs[i];
        const auto &correction = fit.corrections[i];
        const auto shift = correction.translation;
        const auto &p=placements[i];
        const auto outputOrigin=lo+cv::Vec3d(0.,0.,firstZ);
        const auto offset=p.center-outputOrigin-p.linear*half;
        QJsonArray affine3;
        for (int j=0;j<3;++j)
            affine3.append(QJsonArray{p.linear(j,0),p.linear(j,1),p.linear(j,2),offset[j]});
        const QJsonArray affine{QJsonArray{p.linear(0,0),p.linear(0,1),offset[0]},
                                QJsonArray{p.linear(1,0),p.linear(1,1),offset[1]}};
        placed.append(QJsonObject{{"DIRECTORY", tiles[i].toObject().value("DIRECTORY")},
                                  {"IX", d.ix}, {"IY", d.iy}, {"IZ", d.iz},
                                  {"MECHANICAL_POSITION_PX",vec(d.origin)},
                                  {"CORRECTION_XY_PX", QJsonArray{shift.x,shift.y}},
                                  {"ROTATION_DEG",correction.radians*180./CV_PI},
                                  {"ROTATION_RAD",correction.radians},
                                  {"CORRECTION_Z_PX",correction.zShift},
                                  {"LOCAL_TO_OUTPUT_XYZ",affine3},
                                  {"LOCAL_TO_OUTPUT_XY", affine},
                                  {"OUTPUT_ORIGIN_PX",vec(positions[i]-outputOrigin)}});
    }
    report["POSITIONS"] = pp;
    report["TILES"] = placed;
    const double feather = c.reconstructionFeatherPx > 0
            ? std::clamp(c.reconstructionFeatherPx, 1.0, radius)
            : std::max(1.0, radius * c.overlap);
    report["PROCESSING"] = QJsonObject{{"REQUESTED_RADIUS_PX", requested},
                                            {"RECONSTRUCTION_RADIUS_PX", radius},
                                            {"RECONSTRUCTION_FEATHER_PX", feather},
                                            {"INTERPOLATION", "trilinear"},
                                            {"RADIOMETRIC_CORRECTION", false}};
    // Include the solved geometry, not timings, cache statistics or thread counts.
    // A replacement tile, a different Z interval or a different fit cannot share slices.
    QJsonArray inventory;
    for (const auto &tile:inputs) inventory.append(QString::fromLatin1(tile.identity));
    report["INPUTS_SHA256"]=jsonFingerprint({{"TILES",inventory}});
    report["FUSION_MODEL"]="float32-v1/"+mode;
    auto signature=report;
    signature.remove("REGISTRATION");
    signature.remove("REGISTRATION_WARNING");
    report["FUSION_SHA256"]=jsonFingerprint(signature);
    if (continuing && (previous["FUSION_SHA256"]!=report["FUSION_SHA256"] ||
            previous["SOURCE_SHA256"]!=fingerprint || previous["TILES"]!=placed ||
            previous["PROCESSING"]!=report["PROCESSING"]))
        throw MosaicInputsChanged("Mosaic input, settings or registration changed. Use a new fusion output. Original preserved.");
    QVector<int> pending;
    QStringList quarantine;
    QDir out(output);
    if (continuing) {
        const auto times=previous["SLICE_MTIME_MS"].toArray();
        QJsonArray verified;
        const QRegularExpression names(R"(^Slice_(\d{7,})\.tif$)");
        // A killed QSaveFile can leave its private six-character suffix
        // either on the final TIFF (one writer) or on the UUID staging file.
        const QRegularExpression orphan(R"(^Slice_\d{7,}\.tif(?:\.[0-9a-f]{32}\.part(?:\.[A-Za-z0-9]{6})?|\.[A-Za-z0-9]{6})$)");
        for (const auto &info:out.entryInfoList({"Slice_*.tif*"},QDir::Files|QDir::Hidden)) {
            const auto match=names.match(info.fileName());
            if (!info.isSymLink() && orphan.match(info.fileName()).hasMatch()) {
                quarantine.append(info.fileName());
                continue;
            }
            require(!info.isSymLink() && match.hasMatch() && match.captured(1).toInt()>=1 &&
                    match.captured(1).toInt()<=outZ,"Unexpected output file: "+info.fileName());
        }
        for (int z=0;z<outZ;++z) {
            checkStop(&stop);
            const QFileInfo file(out,QString("Slice_%1.tif").arg(z+1,7,10,QLatin1Char('0')));
            const auto stamp=file.lastModified().toMSecsSinceEpoch();
            const auto expected=z<times.size() ? times.at(z).toInteger() : 0;
            require(!file.isSymLink() && (!file.exists() || file.isFile()),"Invalid output path: "+file.filePath());
            if (file.exists() && (!expected || expected==stamp) &&
                validNativeTiff(file.filePath(),{outW,outH},CV_32FC1)) {
                verified.append(stamp);
                continue;
            }
            if (file.exists()) quarantine.append(file.fileName());
            verified.append(file.exists() ? expected : 0);
            pending.append(z);
        }
        report["SLICE_MTIME_MS"]=verified;
        report["WRITTEN_SLICES"]=outZ-int(pending.size());
        report["RESUMED_SLICES"]=outZ-int(pending.size());
        log(QString("Mosaic verified %1/%2 slices. %3 missing or damaged.").arg(outZ-pending.size()).arg(outZ).arg(pending.size()));
        if (pending.isEmpty() && quarantine.isEmpty() && previous["COMPLETED"].toBool() &&
            previous["WRITTEN_SLICES"].toInt()==outZ) return;
    }
    const int writes=registrationOnly ? 0 : continuing ? int(pending.size()) : outZ;
    const long double outputBytes=static_cast<long double>(outW)*outH*writes*sizeof(float);
    const long double requiredBytes=outputBytes*1.02L+(writes ? 64.L*1024*1024 : 0.L);
    const QString outputParent=target.absolutePath();
    const QStorageInfo storage(outputParent);
    require(storage.isValid() && storage.isReady(), "Output storage is unavailable: " + outputParent);
    const long double availableBytes=storage.bytesAvailable();
    constexpr long double gibibyte=1024.0L*1024*1024;
    log(QString("Mosaic output estimate: %1 x %2 x %3 float32, %4 GiB required, %5 GiB available.")
            .arg(outW).arg(outH).arg(writes)
            .arg(static_cast<double>(requiredBytes / gibibyte), 0, 'f', 2)
            .arg(static_cast<double>(availableBytes / gibibyte), 0, 'f', 2));
    require(availableBytes>=requiredBytes,"Insufficient free space for Mosaic output. Free space and resume.");
    require(existing || QDir(outputParent).mkdir(target.fileName()),"Cannot create Mosaic output: "+output);
    checkStop(&stop);
    writeJson(reportPath,report);
    try
    {
        if (!quarantine.isEmpty()) {
            const QString folder="Damaged_"+QUuid::createUuid().toString(QUuid::Id128);
            require(out.mkdir(folder),"Cannot isolate damaged slices.");
            for (const auto &name:quarantine)
                require(out.rename(name,folder+"/"+name),"Cannot isolate damaged slice: "+name);
        }
        if (hasGrid && (nx > 1 || ny > 1 || nz > 1)) {
            const auto coverage=checkGridCoverage(inputs, placements, nx, ny, nz, h, radius,
                                                   maxRadius, fit.geometry);
            report["COVERAGE"] = coverage;
            if (coverage.contains("WARNING")) log(coverage.value("WARNING").toString());
        }
        checkStop(&stop);
        if (registrationOnly) {
            report["COMPLETED"]=true;
            writeJson(reportPath,report);
            log("Mosaic registration report saved.");
            return;
        }
        if (writes>0) mosaic::fuseToDisk({inputs,placements,w,h,outW,outH,firstZ,outZ,lo,radius,feather,
                            c.overlap,fit.geometry,output,processing,pending},stop,log,report,
                           [&](int){writeJson(reportPath,report);});
        report["COMPLETED"] = true;
        writeJson(reportPath, report);
        log("Mosaic fusion completed.");
    }
    catch (const std::exception &e)
    {
        report["ERROR"] = QString::fromUtf8(e.what());
        try {
            writeJson(reportPath, report);
        } catch (const std::exception &reportError) {
            // A failed write (for example, a full drive) can also prevent
            // saving the diagnostic record. Preserve the original exception.
            log(QString("Could not update the Mosaic report (%1).").arg(QString::fromUtf8(reportError.what())));
        }
        throw;
    }
}
} // namespace ct
