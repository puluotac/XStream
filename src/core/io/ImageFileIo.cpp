#include "core/io/ImageFileIo.h"

#include <QByteArray>
#include <QDataStream>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QSaveFile>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <limits>
#include <cstring>
#include <vector>

namespace ct
{

namespace
{

constexpr quint16 kTiffTypeShort = 3;
constexpr quint16 kTiffTypeLong = 4;
constexpr quint16 kTiffTagImageWidth = 256;
constexpr quint16 kTiffTagImageLength = 257;
constexpr quint16 kTiffTagBitsPerSample = 258;
constexpr quint16 kTiffTagCompression = 259;
constexpr quint16 kTiffTagPhotometricInterpretation = 262;
constexpr quint16 kTiffTagStripOffsets = 273;
constexpr quint16 kTiffTagOrientation = 274;
constexpr quint16 kTiffTagSamplesPerPixel = 277;
constexpr quint16 kTiffTagRowsPerStrip = 278;
constexpr quint16 kTiffTagStripByteCounts = 279;
constexpr quint16 kTiffTagPlanarConfiguration = 284;
constexpr quint16 kTiffTagSampleFormat = 339;
constexpr quint16 kTiffCompressionNone = 1;
constexpr quint16 kTiffPhotometricBlackIsZero = 1;
constexpr quint16 kTiffOrientationTopLeft = 1;
constexpr quint16 kTiffPlanarConfigurationContiguous = 1;
constexpr quint16 kTiffSampleFormatUnsignedInteger = 1;
constexpr quint16 kTiffSampleFormatIeeeFloat = 3;
constexpr quint32 kTiffIfdOffset = 8;
constexpr quint16 kTiffTagCount = 12;
constexpr quint32 kTiffPixelOffset = kTiffIfdOffset + sizeof(quint16)
    + static_cast<quint32>(kTiffTagCount) * 12U + sizeof(quint32);

bool isTiffPath(const QString& path)
{
    const QString suffix = QFileInfo(path).suffix();
    return suffix.compare(QStringLiteral("tif"), Qt::CaseInsensitive) == 0
        || suffix.compare(QStringLiteral("tiff"), Qt::CaseInsensitive) == 0;
}

bool ensureOutputDirectory(const QString& filePath, QString* errorMessage)
{
    const QString directory = QFileInfo(filePath).absolutePath();
    thread_local QString previousDirectory;
    if (directory == previousDirectory)
    {
        return true;
    }
    if (!QDir().mkpath(directory))
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("failed to create output directory: %1").arg(directory);
        }
        return false;
    }
    previousDirectory = directory;
    return true;
}

void writeTiffTag(QDataStream& stream, quint16 tag, quint16 type, quint32 count, quint32 value)
{
    stream << tag << type << count << value;
}

bool writeUncompressedGray16Tiff(const QString& filePath, const cv::Mat& image, QString* errorMessage)
{
    if (image.type() != CV_16UC1 || image.cols <= 0 || image.rows <= 0)
    {
        return false;
    }

    const quint64 pixelBytes64 = static_cast<quint64>(image.cols)
        * static_cast<quint64>(image.rows) * sizeof(quint16);
    if (pixelBytes64 > std::numeric_limits<quint32>::max())
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("uncompressed TIFF image exceeds the 4 GiB classic TIFF limit");
        }
        return false;
    }

    if (!ensureOutputDirectory(filePath, errorMessage))
    {
        return false;
    }
    QFile file(filePath);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate))
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("failed to open output file: %1").arg(file.errorString());
        }
        return false;
    }

    QDataStream stream(&file);
    stream.setByteOrder(QDataStream::LittleEndian);
    stream << static_cast<quint8>('I') << static_cast<quint8>('I')
           << static_cast<quint16>(42) << kTiffIfdOffset;
    stream << kTiffTagCount;
    const quint32 pixelBytes = static_cast<quint32>(pixelBytes64);
    writeTiffTag(stream, kTiffTagImageWidth, kTiffTypeLong, 1, static_cast<quint32>(image.cols));
    writeTiffTag(stream, kTiffTagImageLength, kTiffTypeLong, 1, static_cast<quint32>(image.rows));
    writeTiffTag(stream, kTiffTagBitsPerSample, kTiffTypeShort, 1, 16);
    writeTiffTag(stream, kTiffTagCompression, kTiffTypeShort, 1, kTiffCompressionNone);
    writeTiffTag(stream, kTiffTagPhotometricInterpretation, kTiffTypeShort, 1, kTiffPhotometricBlackIsZero);
    writeTiffTag(stream, kTiffTagStripOffsets, kTiffTypeLong, 1, kTiffPixelOffset);
    writeTiffTag(stream, kTiffTagOrientation, kTiffTypeShort, 1, kTiffOrientationTopLeft);
    writeTiffTag(stream, kTiffTagSamplesPerPixel, kTiffTypeShort, 1, 1);
    writeTiffTag(stream, kTiffTagRowsPerStrip, kTiffTypeLong, 1, static_cast<quint32>(image.rows));
    writeTiffTag(stream, kTiffTagStripByteCounts, kTiffTypeLong, 1, pixelBytes);
    writeTiffTag(stream, kTiffTagPlanarConfiguration, kTiffTypeShort, 1, kTiffPlanarConfigurationContiguous);
    writeTiffTag(stream, kTiffTagSampleFormat, kTiffTypeShort, 1, kTiffSampleFormatUnsignedInteger);
    stream << static_cast<quint32>(0);
    if (stream.status() != QDataStream::Ok)
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("failed to write TIFF header");
        }
        return false;
    }

    const qint64 contiguousBytes = static_cast<qint64>(pixelBytes);
    if (image.isContinuous())
    {
        const qint64 written = file.write(reinterpret_cast<const char*>(image.ptr<quint16>(0)), contiguousBytes);
        if (written != contiguousBytes)
        {
            if (errorMessage)
            {
                *errorMessage = QStringLiteral("short TIFF pixel write: %1 / %2 bytes")
                    .arg(written)
                    .arg(contiguousBytes);
            }
            return false;
        }
        return true;
    }

    const qint64 rowBytes = static_cast<qint64>(image.cols) * static_cast<qint64>(sizeof(quint16));
    for (int row = 0; row < image.rows; ++row)
    {
        const qint64 written = file.write(reinterpret_cast<const char*>(image.ptr<quint16>(row)), rowBytes);
        if (written != rowBytes)
        {
            if (errorMessage)
            {
                *errorMessage = QStringLiteral("short TIFF pixel write: %1 / %2 bytes")
                    .arg(written)
                    .arg(rowBytes);
            }
            return false;
        }
    }
    return true;
}

bool writeUncompressedGray32FloatTiff(const QString& filePath, const cv::Mat& image, QString* errorMessage)
{
    if (image.type() != CV_32FC1 || image.cols <= 0 || image.rows <= 0)
        return false;
    const quint64 rowBytes64 = static_cast<quint64>(image.cols) * sizeof(float);
    const quint64 pixelBytes64 = rowBytes64 * static_cast<quint64>(image.rows);
    if (pixelBytes64 > std::numeric_limits<quint32>::max()) {
        if (errorMessage) *errorMessage = QStringLiteral("uncompressed float TIFF image exceeds the 4 GiB classic TIFF limit");
        return false;
    }
    if (!ensureOutputDirectory(filePath, errorMessage)) return false;
    QFile file(filePath);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
        if (errorMessage) *errorMessage = QStringLiteral("failed to open output file: %1").arg(file.errorString());
        return false;
    }
    QDataStream stream(&file); stream.setByteOrder(QDataStream::LittleEndian);
    stream << static_cast<quint8>('I') << static_cast<quint8>('I') << static_cast<quint16>(42) << kTiffIfdOffset;
    stream << kTiffTagCount;
    const quint32 pixelBytes = static_cast<quint32>(pixelBytes64);
    writeTiffTag(stream, kTiffTagImageWidth, kTiffTypeLong, 1, static_cast<quint32>(image.cols));
    writeTiffTag(stream, kTiffTagImageLength, kTiffTypeLong, 1, static_cast<quint32>(image.rows));
    writeTiffTag(stream, kTiffTagBitsPerSample, kTiffTypeShort, 1, 32);
    writeTiffTag(stream, kTiffTagCompression, kTiffTypeShort, 1, kTiffCompressionNone);
    writeTiffTag(stream, kTiffTagPhotometricInterpretation, kTiffTypeShort, 1, kTiffPhotometricBlackIsZero);
    writeTiffTag(stream, kTiffTagStripOffsets, kTiffTypeLong, 1, kTiffPixelOffset);
    writeTiffTag(stream, kTiffTagSamplesPerPixel, kTiffTypeShort, 1, 1);
    writeTiffTag(stream, kTiffTagRowsPerStrip, kTiffTypeLong, 1, static_cast<quint32>(image.rows));
    writeTiffTag(stream, kTiffTagStripByteCounts, kTiffTypeLong, 1, pixelBytes);
    writeTiffTag(stream, kTiffTagPlanarConfiguration, kTiffTypeShort, 1, kTiffPlanarConfigurationContiguous);
    writeTiffTag(stream, kTiffTagOrientation, kTiffTypeShort, 1, kTiffOrientationTopLeft);
    writeTiffTag(stream, kTiffTagSampleFormat, kTiffTypeShort, 1, kTiffSampleFormatIeeeFloat);
    stream << static_cast<quint32>(0);
    if (stream.status() != QDataStream::Ok) {
        if (errorMessage) *errorMessage = QStringLiteral("failed to write float TIFF header");
        return false;
    }
    // Mosaic slices are normally continuous.  Write the complete payload in
    // one call so a 3200-row slice does not turn into thousands of small I/O
    // operations.  Keep the row path for non-contiguous views.
    if (image.isContinuous()) {
        const qint64 written = file.write(reinterpret_cast<const char*>(image.ptr<float>(0)),
                                          static_cast<qint64>(pixelBytes64));
        if (written != static_cast<qint64>(pixelBytes64)) {
            if (errorMessage) *errorMessage = QStringLiteral("short write: %1 / %2 bytes")
                .arg(written).arg(pixelBytes64);
            return false;
        }
    } else {
        for (int y = 0; y < image.rows; ++y) {
            const qint64 written = file.write(reinterpret_cast<const char*>(image.ptr<float>(y)),
                                              static_cast<qint64>(rowBytes64));
            if (written != static_cast<qint64>(rowBytes64)) {
                if (errorMessage) *errorMessage = QStringLiteral("short write: %1 / %2 bytes")
                    .arg(written).arg(rowBytes64);
                return false;
            }
        }
    }
    return file.flush();
}

// Fast path for the single-strip float TIFF produced by this application.
// Full slices are read directly into their destination. Region reads map the
// payload so the matcher can skip pixels outside its windows.
bool visitNativeFloatTiff(const QString& filePath,
                          const std::function<bool(QFile&, cv::Size, qint64, qint64)>& reader)
{
    QFile file(filePath);
    if (!file.open(QIODevice::ReadOnly) || file.size() < 16)
        return false;
    const auto header = file.read(512);
    const auto headerSize = static_cast<quint64>(header.size());
    const auto *data = reinterpret_cast<const uchar *>(header.constData());
    if (headerSize < 16 || data[0] != 'I' || data[1] != 'I' || data[2] != 42 || data[3] != 0)
        return false;
    auto u16 = [&](quint64 p) -> quint16 {
        return quint16(data[p]) | (quint16(data[p + 1]) << 8);
    };
    auto u32 = [&](quint64 p) -> quint32 {
        return quint32(data[p]) | (quint32(data[p + 1]) << 8) | (quint32(data[p + 2]) << 16) |
            (quint32(data[p + 3]) << 24);
    };
    const quint32 ifd = u32(4);
    if (ifd < 8 || quint64(ifd) + 2 > headerSize) return false;
    const quint16 count = u16(ifd);
    const auto metadataEnd = quint64(ifd) + 2 + static_cast<quint64>(count) * 12 + 4;
    if (metadataEnd > headerSize) return false;
    quint32 width = 0, height = 0, bits = 0, compression = 0, samples = 0, strip = 0, bytes = 0,
            sampleFormat = 0, rowsPerStrip = 0, photometric = kTiffPhotometricBlackIsZero,
            orientation = kTiffOrientationTopLeft;
    auto value = [&](quint64 p, quint16 type, quint32 n) -> quint32 {
        if (n != 1) return 0;
        if (type == kTiffTypeShort) return u16(p);
        if (type == kTiffTypeLong) return u32(p);
        return 0;
    };
    for (quint16 i = 0; i < count; ++i) {
        const quint64 p = ifd + 2 + static_cast<quint64>(i) * 12;
        const quint16 tag = u16(p), type = u16(p + 2);
        const quint32 n = u32(p + 4);
        const quint32 raw = value(p + 8, type, n);
        switch (tag) {
        case kTiffTagImageWidth: width = raw; break;
        case kTiffTagImageLength: height = raw; break;
        case kTiffTagBitsPerSample: bits = raw; break;
        case kTiffTagCompression: compression = raw; break;
        case kTiffTagPhotometricInterpretation: photometric = raw; break;
        case kTiffTagSamplesPerPixel: samples = raw; break;
        case kTiffTagOrientation: orientation = raw; break;
        case kTiffTagStripOffsets: strip = raw; break;
        case kTiffTagRowsPerStrip: rowsPerStrip = raw; break;
        case kTiffTagStripByteCounts: bytes = raw; break;
        case kTiffTagSampleFormat: sampleFormat = raw; break;
        default: break;
        }
    }
    if (width == 0 || height == 0 || width > INT_MAX || height > INT_MAX) return false;
    const quint64 expected = quint64(width) * height * sizeof(float);
    if (orientation != kTiffOrientationTopLeft || photometric != kTiffPhotometricBlackIsZero ||
        file.size()>std::numeric_limits<quint32>::max() || bits != 32 || compression != kTiffCompressionNone ||
        (samples != 0 && samples != 1) || sampleFormat != kTiffSampleFormatIeeeFloat ||
        rowsPerStrip != height || strip < metadataEnd || bytes != expected ||
        quint64(strip) + bytes > static_cast<quint64>(file.size()))
        return false;
    return reader(file, cv::Size(int(width),int(height)), strip, bytes);
}

} // namespace

bool writeFloatTiff(const QString& filePath, int width, int height, const FloatTiffRows& rows,
                    QString* errorMessage)
{
    const auto fail=[&](const QString& message) {
        if (errorMessage) *errorMessage=message;
        return false;
    };
    if (width<=0 || height<=0 || !rows) return fail(QStringLiteral("Invalid float TIFF size or row producer."));
    const quint64 rowBytes64 = quint64(width)*sizeof(float);
    if (rowBytes64>std::numeric_limits<quint32>::max() ||
        quint64(height)>(std::numeric_limits<quint32>::max()-kTiffPixelOffset)/rowBytes64)
        return fail(QStringLiteral("Uncompressed slice exceeds the 4 GiB classic TIFF limit."));
    const quint64 pixelBytes64=rowBytes64*height;
    if (!ensureOutputDirectory(filePath,errorMessage)) return false;
    QSaveFile file(filePath);
    if (!file.open(QIODevice::WriteOnly)) return fail(file.errorString());
    QDataStream stream(&file);
    stream.setByteOrder(QDataStream::LittleEndian);
    stream << static_cast<quint8>('I') << static_cast<quint8>('I') << static_cast<quint16>(42) << kTiffIfdOffset;
    stream << kTiffTagCount;
    const quint32 pixelBytes = static_cast<quint32>(pixelBytes64);
    writeTiffTag(stream, kTiffTagImageWidth, kTiffTypeLong, 1, static_cast<quint32>(width));
    writeTiffTag(stream, kTiffTagImageLength, kTiffTypeLong, 1, static_cast<quint32>(height));
    writeTiffTag(stream, kTiffTagBitsPerSample, kTiffTypeShort, 1, 32);
    writeTiffTag(stream, kTiffTagCompression, kTiffTypeShort, 1, kTiffCompressionNone);
    writeTiffTag(stream, kTiffTagPhotometricInterpretation, kTiffTypeShort, 1, kTiffPhotometricBlackIsZero);
    writeTiffTag(stream, kTiffTagStripOffsets, kTiffTypeLong, 1, kTiffPixelOffset);
    writeTiffTag(stream, kTiffTagSamplesPerPixel, kTiffTypeShort, 1, 1);
    writeTiffTag(stream, kTiffTagRowsPerStrip, kTiffTypeLong, 1, static_cast<quint32>(height));
    writeTiffTag(stream, kTiffTagStripByteCounts, kTiffTypeLong, 1, pixelBytes);
    writeTiffTag(stream, kTiffTagPlanarConfiguration, kTiffTypeShort, 1, kTiffPlanarConfigurationContiguous);
    writeTiffTag(stream, kTiffTagOrientation, kTiffTypeShort, 1, kTiffOrientationTopLeft);
    writeTiffTag(stream, kTiffTagSampleFormat, kTiffTypeShort, 1, kTiffSampleFormatIeeeFloat);
    stream << static_cast<quint32>(0);
    if (stream.status() != QDataStream::Ok) {
        if (errorMessage) *errorMessage = QStringLiteral("failed to write float TIFF header");
        return false;
    }
    for (int row=0; row<height;) {
        const cv::Mat image=rows(row);
        if (image.empty() || image.type()!=CV_32FC1 || image.cols!=width || image.rows>height-row)
            return fail(QStringLiteral("Invalid float TIFF row block."));
        const qint64 rowBytes=static_cast<qint64>(rowBytes64);
        if (image.isContinuous()) {
            if (file.write(reinterpret_cast<const char*>(image.ptr<float>(0)),rowBytes*image.rows)!=rowBytes*image.rows)
                return fail(file.errorString());
        } else {
            for (int y=0;y<image.rows;++y)
                if (file.write(reinterpret_cast<const char*>(image.ptr<float>(y)),rowBytes)!=rowBytes)
                    return fail(file.errorString());
        }
        row+=image.rows;
    }
    return file.commit() || fail(file.errorString());
}

cv::Mat readImageFile(const QString& filePath)
{
    if (isTiffPath(filePath)) {
        cv::Mat native;
        if (visitNativeFloatTiff(filePath,[&](QFile &file, cv::Size size, qint64 offset, qint64 length) {
            native.create(size,CV_32F);
            return file.seek(offset) && file.read(reinterpret_cast<char *>(native.data), length) == length;
        })) return native;
    }
    QFile file(filePath);
    if (!file.open(QIODevice::ReadOnly))
    {
        return {};
    }

    const QByteArray encoded = file.readAll();
    if (encoded.isEmpty())
    {
        return {};
    }

    std::vector<uchar> buffer(encoded.begin(), encoded.end());
    cv::Mat image = cv::imdecode(buffer, cv::IMREAD_UNCHANGED);
    if (!image.empty() && image.channels() > 1)
    {
        cv::cvtColor(image, image, cv::COLOR_BGR2GRAY);
    }
    return image;
}

std::vector<cv::Mat> readFloatImageRegions(const QString& path, cv::Size size,
                                           const std::vector<cv::Rect>& regions)
{
    for (auto r:regions)
        if (r.empty() || (r & cv::Rect(0,0,size.width,size.height))!=r)
            throw std::runtime_error("Invalid float TIFF region.");
    std::vector<cv::Mat> result;
    result.reserve(regions.size());
    if (visitNativeFloatTiff(path,[&](QFile &file, cv::Size actual, qint64 offset, qint64 length) {
        if (actual != size) return true;
        const auto *data = file.map(offset, length);
        if (!data) return false;
        for (auto r:regions) {
            cv::Mat crop(r.size(),CV_32F);
            for (int y=0;y<r.height;++y) {
                const auto idx=size_t(r.y+y)*size.width+r.x;
                std::memcpy(crop.ptr(y),data+idx*sizeof(float),size_t(r.width)*sizeof(float));
            }
            result.push_back(std::move(crop));
        }
        file.unmap(const_cast<uchar *>(data));
        return true;
    })) return result;
    const auto plane=readImageFile(path);
    if (plane.type()==CV_32FC1 && plane.size()==size)
        for (auto r:regions) result.push_back(plane(r).clone());
    return result;
}

bool writeImageFile(const QString& filePath, const cv::Mat& image, QString* errorMessage)
{
    if (image.empty())
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("image is empty");
        }
        return false;
    }

    if (isTiffPath(filePath) && image.type() == CV_16UC1)
    {
        return writeUncompressedGray16Tiff(filePath, image, errorMessage);
    }
    if (isTiffPath(filePath) && image.type() == CV_32FC1)
    {
        return writeUncompressedGray32FloatTiff(filePath, image, errorMessage);
    }

    const QString suffix = QFileInfo(filePath).suffix().isEmpty()
        ? QStringLiteral("tiff")
        : QFileInfo(filePath).suffix();
    const QString extension = QStringLiteral(".") + suffix;
    std::vector<int> params;
    if (extension.compare(QStringLiteral(".tif"), Qt::CaseInsensitive) == 0
        || extension.compare(QStringLiteral(".tiff"), Qt::CaseInsensitive) == 0)
    {
        params = { cv::IMWRITE_TIFF_COMPRESSION, 1 };
    }

    std::vector<uchar> encoded;
    if (!cv::imencode(extension.toStdString(), image, encoded, params))
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("cv::imencode failed for extension %1").arg(extension);
        }
        return false;
    }

    if (!ensureOutputDirectory(filePath, errorMessage))
    {
        return false;
    }
    QFile file(filePath);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate))
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("failed to open output file: %1").arg(file.errorString());
        }
        return false;
    }
    const qint64 written = file.write(reinterpret_cast<const char*>(encoded.data()),
        static_cast<qint64>(encoded.size()));
    if (written != static_cast<qint64>(encoded.size()))
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("short write: %1 / %2 bytes")
                .arg(written)
                .arg(encoded.size());
        }
        return false;
    }
    return true;
}

} // namespace ct
