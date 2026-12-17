#include "core/recon/RingRemoval.h"
#include "cuda/offline_tomo_kernels.h"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace ct::ring
{
namespace
{
void check(cudaError_t status, const char* stage)
{
    if (status != cudaSuccess)
        throw std::runtime_error(std::string("Ring removal ") + stage + ": " + cudaGetErrorString(status));
}

// All filtering is along detector columns. No spatial smoothing of output
// slices, filtering across Z or smoothing between consecutive projections.
cv::Mat smooth(const cv::Mat& profiles, float sigma)
{
    cv::Mat result;
    const int radius = static_cast<int>(std::ceil(3 * sigma));
    cv::GaussianBlur(profiles, result, {2 * radius + 1, 1}, sigma, 0, cv::BORDER_REFLECT | cv::BORDER_ISOLATED);
    return result;
}

float medianAbs(const cv::Mat& row)
{
    std::vector<float> values(row.cols);
    const float* data = row.ptr<float>();
    std::transform(data, data + row.cols, values.begin(), [](float v) { return std::abs(v); });
    const auto mid = values.begin() + row.cols / 2;
    std::nth_element(values.begin(), mid, values.end());
    if (row.cols % 2) return *mid;
    return (*mid + *std::max_element(values.begin(), mid)) * 0.5f;
}

float robustScale(const cv::Mat& highPass)
{
    // The high-pass residual is centered at zero. A few strong edges must
    // not set the noise scale for the entire detector.
    return std::max(1.e-6f, 1.4826f * medianAbs(highPass));
}

float ramp(float v, float lo, float hi)
{
    const float t = std::clamp((v - lo) / (hi - lo), 0.f, 1.f);
    return t * t * (3.f - 2.f * t);
}

cv::Mat expandGuard(const cv::Mat& mask, float sigma)
{
    const int radius = static_cast<int>(std::ceil(sigma));
    cv::Mat expanded;
    cv::dilate(mask, expanded, cv::getStructuringElement(cv::MORPH_RECT, {2 * radius + 1, 1}));
    return expanded;
}

// A real concentric shell also produces stationary features. Preserve the
// shared response where both halves of the full-angle profile agree around
// the actual (possibly fractional) COR and rise above the noise floor.
cv::Mat symmetryGuard(const cv::Mat& profile, float corShift, float sigma)
{
    const cv::Mat high = profile - smooth(profile, sigma);
    const float noise = robustScale(high);
    const int width = high.cols;
    const float twiceCenter = (width - 1) + 2.f * corShift;
    cv::Mat mirror = cv::Mat::zeros(1, width, CV_32F);
    const float* h = high.ptr<float>();
    for (int x = 0; x < width; ++x)
    {
        const float u = twiceCenter - x;
        if (u < 0 || u > width - 1) continue;
        const int i = static_cast<int>(u);
        mirror.at<float>(0, x) = h[i] + (u - i) * (h[std::min(i + 1, width - 1)] - h[i]);
    }
    const float window = std::max(3.f, sigma);
    const cv::Mat left = smooth(high.mul(high), window);
    const cv::Mat right = smooth(mirror.mul(mirror), window);
    const cv::Mat cross = smooth(high.mul(mirror), window);
    cv::Mat mask(1, width, CV_32F);
    for (int x = 0; x < width; ++x)
    {
        const float xy = std::max(0.f, cross.at<float>(0, x));
        const float norm = std::sqrt(left.at<float>(0, x) * right.at<float>(0, x));
        mask.at<float>(0, x) = ramp(xy / (norm + 1.e-12f), 0.37f, 0.78f)
            * ramp(std::sqrt(xy) / noise, 0.9f, 1.6f);
    }
    return smooth(expandGuard(mask, sigma), std::max(1.f, 0.5f * sigma));
}

// Estimate only the angle-independent offset within this flat segment.
// Adjacent angular sectors can differ appreciably near a moving high-contrast
// feature. Attenuate the estimate there instead of imprinting an inverse arc.
void estimateBias(const cv::Mat& means, int count, const cv::Mat& symmetry,
    float sigma, cv::Mat& mean, cv::Mat& confidence)
{
    const cv::Mat high = means - smooth(means, sigma);
    mean = cv::Mat::zeros(1, means.cols, CV_32F);
    for (int i = 0; i < sectors; ++i)
    {
        const int length = count / sectors + (i < count % sectors);
        mean += high.row(i) * (static_cast<float>(length) / count);
    }
    cv::Mat variance = cv::Mat::zeros(1, means.cols, CV_32F);
    for (int i = 0; i < sectors; ++i)
    {
        const cv::Mat residual = high.row(i) - mean;
        variance += residual.mul(residual);
    }
    variance *= 1.f / sectors;
    const float window = std::max(2.f, sigma * 0.7f);
    cv::Mat motion, signal;
    cv::sqrt(smooth(variance, window), motion);
    cv::sqrt(smooth(mean.mul(mean), window), signal);
    const float noise = robustScale(mean);
    const float motionScale = std::max(noise, 1.45f * medianAbs(motion));
    cv::Mat mask(1, means.cols, CV_32F);
    for (int x = 0; x < means.cols; ++x)
    {
        const float m = motion.at<float>(0, x) / motionScale;
        const float s = signal.at<float>(0, x) / noise;
        mask.at<float>(0, x) = std::max(ramp(m, 1.f, 1.9f),
            ramp(m, 0.5f, 1.f) * ramp(s, 1.35f, 2.25f));
    }
    cv::multiply(1.f - symmetry, 1.f - expandGuard(mask, sigma), confidence);
}

// Never subtract the shared full-scan signal from a single flat segment:
// this could invert the correction for one half of a small ring. Where the
// broad estimate is ambiguous, use only a separately guarded fine estimate.
constexpr float fineSigma = 2.f;

void blendBias(const cv::Mat& means, int count, const cv::Mat& symmetry, const cv::Mat& fineSymmetry,
    const StripeConfig& config, cv::Mat output)
{
    cv::Mat bias, confidence;
    estimateBias(means, count, symmetry, config.sigma, bias, confidence);
    cv::multiply(bias, confidence, output);
    if (!fineSymmetry.empty())
    {
        cv::Mat fineBias, fineConfidence;
        estimateBias(means, count, fineSymmetry, fineSigma, fineBias, fineConfidence);
        const cv::Mat fine = fineBias.mul(fineConfidence);
        output += fine.mul(1.f - confidence);
    }
    output *= config.strengthPercent / 100.f;
}
} // namespace

std::vector<Range> flatRanges(const std::vector<int>& flatByAngle)
{
    std::vector<Range> ranges;
    for (int i = 0; i < static_cast<int>(flatByAngle.size()); ++i)
    {
        if (ranges.empty() || ranges.back().flatGroup != flatByAngle[i])
            ranges.push_back({i, 0, flatByAngle[i]});
        ++ranges.back().count;
    }
    return ranges;
}

void correct(const StripeConfig& config, const std::vector<Range>& ranges, float corShift,
    float* sinograms, int zCount, int angleCount, int width, float* scratch,
    size_t scratchSize, cudaStream_t stream)
{
    if (!config.enable || config.strengthPercent == 0) return;
    int end = 0;
    for (const auto& range : ranges)
    {
        if (range.first != end || range.count <= 0 || range.count > angleCount - end)
            throw std::invalid_argument("Invalid ring removal flat range.");
        end += range.count;
    }
    if (end != angleCount || !std::isfinite(corShift) || !std::isfinite(config.sigma)
        || config.sigma < StripeConfig::minSigma || config.sigma > StripeConfig::maxSigma
        || config.strengthPercent < 0 || config.strengthPercent > 100
        || width <= 0 || zCount <= 0 || zCount > 65535 || angleCount <= 0)
        throw std::invalid_argument("Invalid ring removal geometry or parameters.");
    if (std::none_of(ranges.begin(), ranges.end(), [](const Range& r) { return r.eligible(); })) return;
    const size_t pixels = static_cast<size_t>(zCount) * width;
    if (!sinograms || !scratch || scratchSize < pixels * sectors)
        throw std::invalid_argument("Insufficient ring removal workspace.");

    // Transfer only short row profiles, never another complete sinogram.
    // Host memory stays O(zCount * width), independent of angles or flat count.
    cv::Mat profiles(zCount * sectors, width, CV_32F);
    cv::Mat symmetry(zCount, width, CV_32F);
    cv::Mat fineSymmetry;
    if (config.sigma > fineSigma) fineSymmetry.create(zCount, width, CV_32F);
    cv::Mat bias(zCount, width, CV_32F);
    auto downloadMeans = [&](int first, int count, int parts) {
        launchRingProfileMeans(sinograms, scratch, zCount, angleCount, width, first, count, parts, stream);
        check(cudaGetLastError(), "profile reduction");
        check(cudaMemcpyAsync(profiles.data, scratch, pixels * parts * sizeof(float),
            cudaMemcpyDeviceToHost, stream), "profile download");
        check(cudaStreamSynchronize(stream), "profile synchronization");
        if (!cv::checkRange(profiles.rowRange(0, zCount * parts), true))
            throw std::runtime_error("Non-finite value in ring removal profiles.");
    };

    downloadMeans(0, angleCount, 1);
    cv::parallel_for_(cv::Range(0, zCount), [&](const cv::Range& rows) {
        for (int z = rows.start; z < rows.end; ++z)
        {
            symmetryGuard(profiles.row(z), corShift, config.sigma).copyTo(symmetry.row(z));
            if (!fineSymmetry.empty())
                symmetryGuard(profiles.row(z), corShift, fineSigma).copyTo(fineSymmetry.row(z));
        }
    });

    for (const auto& range : ranges)
    {
        if (!range.eligible()) continue;
        downloadMeans(range.first, range.count, sectors);
        cv::parallel_for_(cv::Range(0, zCount), [&](const cv::Range& rows) {
            for (int z = rows.start; z < rows.end; ++z)
                blendBias(profiles.rowRange(z * sectors, (z + 1) * sectors), range.count,
                    symmetry.row(z), fineSymmetry.empty() ? cv::Mat() : fineSymmetry.row(z), config, bias.row(z));
        });
        check(cudaMemcpyAsync(scratch, bias.data, pixels * sizeof(float), cudaMemcpyHostToDevice, stream),
            "bias upload");
        launchSubtractRingBias(sinograms, scratch, zCount, angleCount, width, range.first, range.count, stream);
        check(cudaGetLastError(), "bias correction");
    }
    check(cudaStreamSynchronize(stream), "bias synchronization");
}
} // namespace ct::ring
