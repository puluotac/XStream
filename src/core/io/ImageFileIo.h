#pragma once

#include <QString>
#include <functional>
#include <vector>

#include <opencv2/core.hpp>

namespace ct
{

cv::Mat readImageFile(const QString& filePath);
// Reuse a privately owned buffer for native slices. Other encodings use the
// normal decoder. Validate type and dimensions at the consumer.
cv::Mat readTiffPlane(const QString &path, cv::Mat buffer);
// Check dimensions, sample type and every strip boundary without loading pixels.
bool validNativeTiff(const QString &path,cv::Size size,int type);
cv::Mat readRaw16Tiff(const QString &path,cv::Mat buffer={});
std::vector<cv::Mat> readFloatImageRegions(const QString& path, cv::Size size,
                                           const std::vector<cv::Rect>& regions);
bool writeImageFile(const QString& filePath, const cv::Mat& image, QString* errorMessage = nullptr);
// The producer returns consecutive rows starting at the requested index.
// A failed or cancelled producer leaves no partial TIFF at filePath.
using FloatTiffRows = std::function<cv::Mat(int)>;
bool writeFloatTiff(const QString& filePath, int width, int height, const FloatTiffRows& rows,
                    QString* errorMessage = nullptr);

} // namespace ct
