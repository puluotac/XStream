#include "core/stitch/MosaicGpu.h"
#include "core/stitch/MosaicGraph.h"
#include "cuda/mosaic_fusion.h"
#include <cuda_runtime.h>
#include <algorithm>
#include <array>
#include <cstring>
#include <limits>
#include <stdexcept>

namespace ct::mosaic
{
namespace
{
void checked(cudaError_t code,const char *op)
{
    if (code!=cudaSuccess)
        throw std::runtime_error(QString("Mosaic CUDA %1: %2").arg(op,cudaGetErrorString(code)).toStdString());
}
constexpr size_t MiB=size_t(1)<<20;
} // namespace

struct GpuFuser::State
{
    const FusionJob &job;
    double axial, radiusSquared;
    cudaStream_t stream=nullptr;
    int *badIndex=nullptr;
    float *canvas=nullptr,*mask=nullptr,*output=nullptr;
    size_t planeBytes=0,canvasBytes=0,maxPlanes=0;
    int blockRows=0;
    size_t blockPixels=0;
    struct Staging { float *data=nullptr; cudaEvent_t complete=nullptr; };
    Staging staging[2];
    struct Slot {
        int tile=-1,z=-1;
        size_t used=0;
        float *pixels=nullptr;
    };
    std::vector<Slot> pages;
    size_t age=0;
    qint64 uploads=0,hits=0,blocks=0,bytesOut=0;
    QString device;

    State(const FusionJob &j,const Fuser &cpu) : job(j),axial(cpu.axialFeather())
    {
        const double r=j.radius+2.;
        const double corrected=r*(1.+j.geometry.xyScaleChange(r));
        radiusSquared=corrected*corrected;
    }
    ~State()
    {
        if (stream) cudaStreamSynchronize(stream);
        for (auto &page:pages)
            if (page.pixels) cudaFree(page.pixels);
        for (auto &s:staging) {
            if (s.complete) cudaEventDestroy(s.complete);
            if (s.data) cudaFreeHost(s.data);
        }
        if (output) cudaFreeHost(output);
        if (badIndex) cudaFree(badIndex);
        if (canvas) cudaFree(canvas);
        if (mask) cudaFree(mask);
        if (stream) cudaStreamDestroy(stream);
    }

    void init(const cv::Mat &window,int rows)
    {
        int index=0;
        checked(cudaGetDevice(&index),"select device");
        cudaDeviceProp properties{};
        checked(cudaGetDeviceProperties(&properties,index),"device properties");
        device=QString::fromUtf8(properties.name);
        size_t free=0,total=0;
        checked(cudaMemGetInfo(&free,&total),"memory status");
        planeBytes=size_t(job.width)*job.width*sizeof(float);
        canvasBytes=size_t(rows)*job.outWidth*sizeof(float);
        // Keep at least half the currently free device memory available for
        // display, acquisition and FBP. Slots are allocated lazily.
        const size_t budget=std::min(free/2,6144*MiB);
        if (budget<2*canvasBytes+3*planeBytes || planeBytes>512*MiB ||
            size_t(job.width)*job.width>size_t(std::numeric_limits<int>::max()))
            throw std::runtime_error("Mosaic CUDA: insufficient space for a canvas and input pair.");
        maxPlanes=std::min<size_t>(512,(budget-2*canvasBytes-planeBytes)/planeBytes);
        pages.reserve(maxPlanes);
        checked(cudaStreamCreateWithFlags(&stream,cudaStreamNonBlocking),"create stream");
        checked(cudaMalloc(&canvas,canvasBytes*2),"allocate canvas");
        checked(cudaMalloc(&mask,planeBytes),"allocate weight mask");
        checked(cudaMalloc(&badIndex,sizeof(int)),"allocate bounds flag");
        checked(cudaMemcpyAsync(mask,window.ptr<float>(),planeBytes,cudaMemcpyHostToDevice,stream),"copy mask");
        for (auto &s:staging) {
            checked(cudaHostAlloc(&s.data,planeBytes,cudaHostAllocDefault),"pin input buffer");
            checked(cudaEventCreateWithFlags(&s.complete,cudaEventDisableTiming),"create input event");
        }
        checked(cudaHostAlloc(&output,canvasBytes,cudaHostAllocDefault),"pin output buffer");
    }

    Slot &source(int tile,int z,const cv::Mat &image)
    {
        for (auto &p:pages) {
            if (p.tile==tile && p.z==z) {
                ++hits;
                p.used=++age;
                return p;
            }
        }
        Slot *page=nullptr;
        if (pages.size()<maxPlanes) {
            pages.emplace_back();
            page=&pages.back();
            checked(cudaMalloc(&page->pixels,planeBytes),"allocate device slice");
        } else {
            page=&*std::min_element(pages.begin(),pages.end(),
                [](const Slot &a,const Slot &b){return a.used<b.used;});
        }
        auto &s=staging[uploads%2];
        if (uploads>=2) checked(cudaEventSynchronize(s.complete),"wait for staging buffer");
        if (!image.isContinuous()) throw std::runtime_error("Mosaic CUDA requires contiguous float planes.");
        std::memcpy(s.data,image.ptr<float>(),planeBytes);
        // A single stream also orders eviction after the last kernel read.
        checked(cudaMemcpyAsync(page->pixels,s.data,planeBytes,cudaMemcpyHostToDevice,stream),"upload plane");
        checked(cudaEventRecord(s.complete,stream),"record upload");
        page->tile=tile; page->z=z; page->used=++age;
        ++uploads;
        return *page;
    }
};

GpuFuser::GpuFuser(const FusionJob &job,const Fuser &cpu,int rows)
    : gpu_(std::make_unique<State>(job,cpu))
{
    gpu_->init(cpu.mask(),rows);
}
GpuFuser::~GpuFuser()=default;

void GpuFuser::begin(int rows)
{
    auto &g=*gpu_;
    const size_t count=size_t(rows)*g.job.outWidth;
    const auto bytes=count*sizeof(float);
    if (bytes>g.canvasBytes || count>size_t(std::numeric_limits<int>::max())-255)
        throw std::runtime_error("Mosaic CUDA block too large.");
    g.blockRows=rows;
    g.blockPixels=count;
    checked(cudaMemsetAsync(g.canvas,0,bytes*2,g.stream),"clear canvas");
    checked(cudaMemsetAsync(g.badIndex,0,sizeof(int),g.stream),"clear bounds flag");
}

void GpuFuser::accumulate(const Fuser::Batch &batch,const std::atomic_bool &stop)
{
    auto &g=*gpu_;
    const auto &j=g.job;
    auto *weights=g.canvas+g.blockPixels;
    for (const auto &s:batch) {
        checkStop(stop);
        const auto &placement=j.placements[s.tileIndex];
        cuda_mosaic::Tile t{};
        t.width=j.width; t.height=j.height; t.stride=j.outWidth;
        t.x=s.roi.x; t.y=s.roi.y; t.columns=s.roi.width; t.rows=s.roi.height;
        t.first=s.first; t.last=s.last; t.fraction=s.localZ-s.first;
        t.volume=s.volume; t.correct=j.geometry.active();
        t.center[0]=s.center[0]; t.center[1]=s.center[1]; t.center[2]=s.relativeZ;
        std::copy_n(placement.inverse.val,9,t.m);
        std::copy_n(j.geometry.coefficients.val,6,t.coefficient);
        t.radiusSquared=g.radiusSquared;
        t.axial=g.axial;
        t.mask=g.mask;
        // LRU retains all planes selected for the current source slab.
        if (s.planes.size()>std::min(g.maxPlanes,size_t(cuda_mosaic::maxPlanes)))
            throw std::runtime_error("Mosaic CUDA source slab exceeds device cache.");
        for (int k=s.first;k<=s.last;++k) {
            const int index=k-s.first;
            t.planes[index]=g.source(s.tileIndex,k,*s.planes[index]).pixels;
        }
        checked(cuda_mosaic::accumulate(t,g.canvas,weights,g.badIndex,g.stream),"accumulate");
    }
}

cv::Mat GpuFuser::finish()
{
    auto &g=*gpu_;
    const auto bytes=g.blockPixels*sizeof(float);
    int invalid=0;
    checked(cuda_mosaic::normalize(g.canvas,g.canvas+g.blockPixels,int(g.blockPixels),g.stream),"normalize");
    checked(cudaMemcpyAsync(g.output,g.canvas,bytes,cudaMemcpyDeviceToHost,g.stream),"download");
    checked(cudaMemcpyAsync(&invalid,g.badIndex,sizeof(int),cudaMemcpyDeviceToHost,g.stream),"bounds read");
    checked(cudaStreamSynchronize(g.stream),"complete block");
    if (invalid) throw std::runtime_error("Mosaic CUDA exceeded its source slab bounds.");
    ++g.blocks;
    g.bytesOut+=qint64(bytes);
    return cv::Mat(g.blockRows,g.job.outWidth,CV_32F,g.output).clone();
}

QJsonObject GpuFuser::stats() const
{
    const auto &g=*gpu_;
    return {{"DEVICE",g.device},{"UPLOADS",g.uploads},{"DEVICE_CACHE_HITS",g.hits},
            {"DEVICE_CACHE_PLANES",qint64(g.pages.size())},{"BLOCKS",g.blocks},
            {"DEVICE_BYTES",qint64(g.planeBytes*(1+g.pages.size())+g.canvasBytes*2+sizeof(int))},
            {"PINNED_BYTES",qint64(g.planeBytes*2+g.canvasBytes)},{"DOWNLOADED_BYTES",g.bytesOut}};
}
} // namespace ct::mosaic
