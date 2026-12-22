#pragma once
#include <QJsonObject>
#include <QString>
#include <opencv2/core.hpp>
#include <array>
#include <atomic>
#include <functional>

namespace ct {
struct ProjectionMap {
    cv::Mat image; // bounded display overview, flat-corrected grayscale units
    QJsonObject report;
};
struct ProjectionPreviewResult {
    std::array<ProjectionMap, 2> maps;
    QString outputDirectory;
};
// Both acquisition and stitching check the same unmodified uint16 flat.
bool previewFlatIsDark(const cv::Mat& flat);
ProjectionPreviewResult stitchProjectionPreview(const QString& manifestPath,
    const QJsonObject& manifest, double fallbackPixelUm, bool saveFullResolution,
    const std::atomic_bool& cancel,
    const std::function<void(int, const ProjectionMap&)>& progress = {});
}
