#pragma once

#include <QString>
#include <functional>
#include <vector>

#include <opencv2/core.hpp>

namespace ct
{

cv::Mat readImageFile(const QString& filePath);
std::vector<cv::Mat> readFloatImageRegions(const QString& path, cv::Size size,
                                           const std::vector<cv::Rect>& regions);
bool writeImageFile(const QString& filePath, const cv::Mat& image, QString* errorMessage = nullptr);
// The producer returns consecutive rows starting at the requested index.
// A failed or cancelled producer leaves no partial TIFF at filePath.
using FloatTiffRows = std::function<cv::Mat(int)>;
bool writeFloatTiff(const QString& filePath, int width, int height, const FloatTiffRows& rows,
                    QString* errorMessage = nullptr);

} // namespace ct
