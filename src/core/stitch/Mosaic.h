#pragma once

#include <QJsonObject>
#include <QString>
#include <QVector>
#include <atomic>
#include <array>
#include <functional>
#include <stdexcept>
#include <opencv2/core.hpp>

namespace ct
{

// All distances are micrometres. The reference is the centre of the sample
// at its initial, aligned X0/X90/Z position, not the lower grid corner.
struct MosaicConfig
{
    double pixelUm = 0.65;
    double extentX0Um = 10000;
    double extentX90Um = 1000;
    double extentZUm = 8000;
    double overlap = 0.25;
    double usableDiameter = 0.90;
    int settleMs = 300;
    double flatMoveUm = 0;
    int flatCount = 10;
    // Reconstruction-only support and blending controls. A zero radius keeps
    // the historical usableDiameter-derived support; a positive radius is in
    // detector pixels and does not change acquisition planning.
    double reconstructionRadiusPx = 0;
    double reconstructionFeatherPx = 0;
    // Acquisition-only preview grid.  These are absolute motor origins and
    // signed steps; the preview state machine uses origin + index * step.
    double previewX0StartUm = 0;
    double previewX0StepUm = 1000;
    int previewX0Count = 1;
    double previewX90StartUm = 0;
    double previewX90StepUm = 1000;
    int previewX90Count = 1;
    double previewZStartUm = 0;
    double previewZStepUm = 1000;
    int previewZCount = 1;
    QJsonObject toJson() const;
    static MosaicConfig fromJson(const QJsonObject &);
};

struct MosaicTile
{
    int id = 0, ix = 0, iy = 0, iz = 0;
    cv::Vec3d motorOffset{0, 0, 0};
    cv::Vec3d voxelOrigin{0, 0, 0};
    QString directory;
    QJsonObject toJson() const;
};

struct MosaicGridCell
{
    int ix, iy, iz;
    int number; // one-based spatial directory number, independent of acquisition order
};

// The next Z plane starts directly above the preceding plane's last cell.
MosaicGridCell mosaicSnakeCell(int columnInPath, int rowInPath, int layer, int nx, int ny);

struct MosaicPlan
{
    MosaicConfig config;
    int width = 0, height = 0;
    QVector<MosaicTile> tiles;
    // Rectangular core wholly inside the circular valid reconstruction area.
    double coreXUm = 0, coreYUm = 0;
    QJsonObject toJson() const;
};

MosaicPlan makeMosaicPlan(const MosaicConfig &, int width, int height);
cv::Vec3d mosaicVoxelOrigin(const QJsonObject &manifest, const QJsonObject &tile, const MosaicConfig &mapping);

// XY is a disk, Z is an independent interval. Radius is a strict lower
// bound because the boundary of the feather mask has zero weight.
struct MosaicCoveragePlan
{
    double radiusThreshold = 0;
    double maximumRadius = 0;
    double zOverlap = 0;
    bool hasXY = false, hasZ = false, repeatedPosition = false;
};
MosaicCoveragePlan mosaicCoveragePlan(const MosaicConfig &c, int width, int height);
double mosaicCellRadius(const std::array<cv::Point2d,4> &cyclicCenters);

using MosaicLog = std::function<void(const QString &)>;

// Only this conflict permits the GUI to offer a fresh numbered output.
// Locks, unknown files, I/O errors and cancellation must propagate as-is.
struct MosaicInputsChanged final : std::runtime_error {
    using std::runtime_error::runtime_error;
};

namespace mosaic { class PairCache; }

// Only completed, neighbouring tile reconstructions are sampled. Acquisition
// may still be extending the manifest. No volume or manifest is written.
int prepareMosaicPairs(const QString &manifest,const QString &tileDirectory,double radius,
                       mosaic::PairCache &cache,const std::atomic_bool &stop);

// manifest: immutable acquisition plan. All input directories must contain
// reconstruction.json with STATUS=done and ACTUAL_PARAMETERS and unwindowed float32 TIFF slices.
// Matching is seeded by measured positions. The complete fit (including
// across-height constraints for a volume) is frozen across all slices.
void stitchMosaic(const QString &manifest, const QString &output, const QString &tileReconName,
                  std::atomic_bool &stop, const MosaicLog &log,
                  const QJsonObject &processing = {},mosaic::PairCache *cache=nullptr);

} // namespace ct
