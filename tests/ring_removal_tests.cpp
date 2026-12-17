#include "core/recon/RingRemoval.h"
#include "core/recon/OfflineTomoReconstruction.h"
#include "core/io/ReconstructionRecord.h"

#include <QCoreApplication>
#include <QJsonArray>
#include <QTemporaryDir>
#include <cuda_runtime.h>
#include <opencv2/imgcodecs.hpp>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

namespace
{
void require(bool ok, const char* message)
{
    if (!ok) throw std::runtime_error(message);
}
void cudaCheck(cudaError_t result)
{
    require(result == cudaSuccess, cudaGetErrorString(result));
}
struct Device
{
    float* ptr = nullptr;
    explicit Device(size_t count) { cudaCheck(cudaMalloc(&ptr, count * sizeof(float))); }
    ~Device() { cudaFree(ptr); }
    Device(const Device&) = delete;
    Device& operator=(const Device&) = delete;
};

std::vector<float> run(const std::vector<float>& input, int width, int height, float shift,
    const std::vector<ct::ring::Range>& ranges, const ct::StripeConfig& cfg)
{
    const int angles = static_cast<int>(input.size() / width / height);
    Device data(input.size());
    const size_t scratchCount = static_cast<size_t>(height) * width * ct::ring::sectors;
    Device work(scratchCount);
    const size_t bytes = input.size() * sizeof(float);
    cudaCheck(cudaMemcpy(data.ptr, input.data(), bytes, cudaMemcpyHostToDevice));
    ct::ring::correct(cfg, ranges, shift, data.ptr, height, angles, width, work.ptr, scratchCount, nullptr);
    std::vector<float> out(input.size());
    cudaCheck(cudaMemcpy(out.data(), data.ptr, bytes, cudaMemcpyDeviceToHost));
    return out;
}

void testRanges()
{
    std::vector<int> indices(1080, 1);
    std::fill_n(indices.begin(), 539, 0);
    const auto split = ct::ring::flatRanges(indices);
    require(split.size() == 2 && split[0].count == 539 && split[1].first == 539
        && split[1].count == 541 && split[1].eligible(), "flat switch split");
    const auto repeated = ct::ring::flatRanges({1, 1, 2, 1, 1});
    require(repeated.size() == 3 && repeated[1].first == 2 && !repeated[1].eligible(), "contiguous ranges");
    require(ct::ring::flatRanges({}).empty(), "empty plan");
    require(ct::ring::flatRanges(std::vector<int>(32, -1)).front().eligible(), "32-angle lower bound");
    const auto cfg = ct::StripeConfig::fromJsonObject({{"METHOD", ct::StripeConfig::method},
        {"ENABLE", true}, {"SIGMA_PX", -3.0}, {"STRENGTH_PERCENT", 500}});
    require(cfg.enable && cfg.sigma == ct::StripeConfig::minSigma && cfg.strengthPercent == 100, "config clamp");
    ct::ring::correct(cfg, {{0, 8, 0}}, 0.f, nullptr, 1, 8, 32, nullptr, 0, nullptr);
    for (const auto& invalid : std::vector<std::vector<ct::ring::Range>>{
        {{0, 30, 0}}, {{0, 50, 0}, {49, 51, 1}}, {{0, 101, 0}}, {{0, 0, 0}, {0, 100, 1}}})
    {
        bool rejected = false;
        try { ct::ring::correct(cfg, invalid, 0.f, nullptr, 1, 100, 1, nullptr, 0, nullptr); }
        catch (const std::invalid_argument& e)
        { rejected = std::string(e.what()).find("Invalid") == 0; }
        require(rejected, "bad plan not rejected");
    }
}

void testColumnOffsets()
{
    constexpr int width = 383, height = 3, angles = 211;
    const std::vector<ct::ring::Range> ranges{{0, 87, 0}, {87, 17, 1}, {104, 107, 2}};
    std::vector<float> input(angles * width * height), expected(input.size());
    for (int z = 0; z < height; ++z)
        for (int a = 0; a < angles; ++a)
            for (int x = 0; x < width; ++x)
            {
                const int index = (z * angles + a) * width + x;
                expected[index] = 0.5f + z + a * 0.001f;
                const float delta = (x % 2 == 0 ? 1.f : -1.f) * (a < 87 ? 0.015f : -0.018f);
                input[index] = expected[index] + (z == 0 ? 0.f : z * delta);
            }
    ct::StripeConfig cfg;
    require(run(input, width, height, -17.35f, ranges, cfg) == input, "disabled must be bitwise identical");
    cfg.enable = true;
    cfg.strengthPercent = 0;
    require(run(input, width, height, -17.35f, ranges, cfg) == input, "zero must be bitwise identical");
    cfg.strengthPercent = 100;
    const auto result = run(input, width, height, -17.35f, ranges, cfg);
    cfg.strengthPercent = 50;
    const auto half = run(input, width, height, -17.35f, ranges, cfg);
    for (int z = 0; z < height; ++z)
        for (int a = 0; a < angles; ++a)
            for (int x = 0; x < width; ++x)
            {
                const int i = (z * angles + a) * width + x;
                require(std::isfinite(result[i]), "ring removal generated non-finite data");
                if (a >= 87 && a < 104) require(result[i] == input[i], "short flat group was modified");
                else if (x >= 16 && x < width - 16)
                    require(std::abs(result[i] - expected[i]) < 0.0002f, "opposite flat offsets were not removed");
                require(std::abs(half[i] - 0.5f * (input[i] + result[i])) < 0.000001f, "strength is not linear");
            }
    const std::vector<float> last(input.end() - angles * width, input.end());
    const auto single = run(last, width, 1, -17.35f, ranges, cfg);
    require(std::equal(single.begin(), single.end(), half.end() - single.size()), "Z chunk dependence");
    cfg.sigma = ct::StripeConfig::minSigma;
    const auto narrow = run(input, width, height, 0.0f, ranges, cfg);
    require(std::abs(narrow[angles * width + 55] - expected[angles * width + 55]) < 0.008f,
        "single-scale correction at minimum sigma");
    input.front() = std::numeric_limits<float>::infinity();
    bool rejected = false;
    try { run(input, width, height, -17.35f, ranges, cfg); }
    catch (const std::runtime_error&) { rejected = true; }
    require(rejected, "non-finite sinogram accepted");
}

void testShell()
{
    // Analytic parallel-beam projections. A concentric shell and central wire
    // are stationary in detector coordinates, just like stripe artifacts.
    constexpr int width = 768, angles = 181;
    constexpr float shift = -21.2f;
    std::vector<float> input(width * angles);
    for (int a = 0; a < angles; ++a)
        for (int x = 0; x < width; ++x)
        {
            const float u = x - (width - 1) * 0.5f - shift;
            auto chord = [u](float r) { return 2.f * std::sqrt(std::max(0.f, r * r - u * u)); };
            input[a * width + x] = 0.2f + 0.004f * (chord(116) - chord(111)) + 0.025f * chord(1.6f);
        }
    ct::StripeConfig cfg;
    cfg.enable = true;
    const auto corrected = run(input, width, 1, shift, {{0, angles, -1}}, cfg);
    for (int x = 0; x < width; ++x)
    {
        const float radius = std::abs(x - (width - 1) * 0.5f - shift);
        if (radius < 3.f || std::abs(radius - 113.f) < 6.f)
            require(std::abs(corrected[x] - input[x]) < 0.0015f, "true concentric feature weakened");
    }

    // A structure present in only the second segment must never inject a
    // mirror image or an inverse ring into an entirely flat first segment.
    std::fill_n(input.begin(), width * 91, 0.75f);
    const auto mixed = run(input, width, 1, shift, {{0, 91, 0}, {91, 90, 1}}, cfg);
    for (int i = 0; i < width * 91; ++i)
        require(std::abs(mixed[i] - 0.75f) < 1.e-6f, "cross-segment bias leakage");
}

// Exercise the real TIFF reader, flat assignment, log, projection store, FBP
// and output record. The flat changes inside a batch and the last Z chunk is
// short. A single correction for all angles would leave two opposite arcs.
void testOfflineFlatSwitch()
{
    QTemporaryDir temp;
    require(temp.isValid(), "temporary directory unavailable");
    constexpr int w = 512, h = 3, n = 96;
    ct::AppConfig cfg;
    cfg.geometry = {w, h, n, -4.6f, false};
    cfg.compute.batchSize = 17;
    cfg.compute.zChunkSize = 2;
    cfg.io.watchDir = temp.path();
    cfg.io.reconMethod = ct::ReconMethod::OfflineFBP;
    cfg.io.saveDepth = ct::SaveDepth::Bit32;
    cfg.io.correctionMode = ct::CorrectionMode::Flat;
    cfg.io.tiffThreads = 2;
    cfg.preprocess.flatGroups = {{"start", 0, 1, 1}, {"end", n, 2, 1}};
    const auto writeInput = [&](const QString& name, const cv::Mat& m) {
        std::vector<unsigned char> bytes;
        require(cv::imencode(".tif", m, bytes), "could not encode test projection");
        QFile file(temp.filePath(name));
        const auto size = static_cast<qint64>(bytes.size());
        require(file.open(QIODevice::WriteOnly)
            && file.write(reinterpret_cast<const char*>(bytes.data()), size) == size, "write test projection");
    };
    const cv::Mat uniform(h, w, CV_16U, cv::Scalar(44000));
    for (int i = 1; i <= n; ++i)
        writeInput(QStringLiteral("Tomo_%1.tif").arg(i, 7, 10, QChar('0')), uniform);
    cv::Mat start(h, w, CV_16U), end(h, w, CV_16U);
    cv::RNG rng(4931);
    rng.fill(start, cv::RNG::UNIFORM, 48000, 52000);
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x)
            end.at<unsigned short>(y, x) = static_cast<unsigned short>(100000 - start.at<unsigned short>(y, x));
    writeInput("Flat_0000001.tif", start);
    writeInput("Flat_0000002.tif", end);
    const auto readJob = [&]() {
        QFile f(ct::reconstructionRecordPath(cfg));
        require(f.open(QIODevice::ReadOnly), "missing reconstruction record");
        return QJsonDocument::fromJson(f.readAll()).object();
    };
    const auto reconstruct = [&](bool enabled) {
        cfg.io.saveDir = temp.filePath(enabled ? "on" : "off");
        cfg.stripe.enable = enabled;
        ct::beginReconstructionRecord(cfg);
        std::atomic_bool stop{false};
        auto ignore = [](const auto&...) {};
        const auto result = ct::OfflineTomoReconstruction::run(cfg, stop, ignore, ignore, ignore, ignore, ignore, ignore);
        require(!stop && result.config.stripe.enable == enabled, "incorrect effective correction state");
        ct::finishReconstructionRecord(result.config, "done");
        const auto job = readJob();
        require(job.contains("RING_REMOVAL") == enabled, "unexpected ring record");
        if (enabled)
        {
            const auto plan = job["RING_REMOVAL"].toObject();
            const auto segments = plan["SEGMENTS"].toArray();
            require(plan["APPLIED_ANGLES"].toInt() == n && segments.size() == 2
                && segments.at(0).toObject()["COUNT"].toInt() == 47
                && segments.at(1).toObject()["FIRST_PROJECTION"].toInt() == 48
                && segments.at(1).toObject()["COUNT"].toInt() == 49, "flat switch inside input batch");
        }
        const QDir out(cfg.io.saveDir);
        const auto names = out.entryList({"*.tiff"}, QDir::Files);
        require(names.size() == h, "unexpected output slice count");
        QFile last(out.filePath(names.last()));
        require(last.open(QIODevice::ReadOnly), "missing final slice");
        const auto bytes = last.readAll();
        const std::vector<unsigned char> encoded(bytes.begin(), bytes.end());
        const auto slice = cv::imdecode(encoded, cv::IMREAD_UNCHANGED);
        require(slice.type() == CV_32F && slice.rows == w && slice.cols == w && cv::checkRange(slice),
            "bad float slice");
        cv::Scalar mean, deviation;
        cv::meanStdDev(slice(cv::Rect(156, 156, 200, 200)), mean, deviation);
        return deviation[0];
    };
    const auto before = reconstruct(false);
    const auto after = reconstruct(true);
    require(before > 0 && after < 0.65 * before, "offline ring suppression at flat switch");
    cfg.stripe.enable = false;
    ct::beginReconstructionRecord(cfg);
    require(!readJob().contains("RING_REMOVAL"), "retry inherited the old correction plan");
}
} // namespace

int main(int argc, char** argv)
{
    QCoreApplication app(argc, argv);
    try
    {
        testRanges();
        testColumnOffsets();
        testShell();
        testOfflineFlatSwitch();
        std::cout << "Ring suppression, grouping, strength, isolation and shell protection passed\n";
        return 0;
    }
    catch (const std::exception& e)
    {
        std::cerr << "Ring regression failed: " << e.what() << '\n';
        return 1;
    }
}
