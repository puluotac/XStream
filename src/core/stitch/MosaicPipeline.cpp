#include "core/stitch/MosaicPipeline.h"
#include "core/stitch/MosaicGpu.h"
#include "core/io/ImageFileIo.h"
#include "core/recon/GpuWorkPriority.h"
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QDateTime>
#include <QJsonArray>
#include <QUuid>
#include <QElapsedTimer>
#include <QThread>
#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <exception>
#include <future>
#include <mutex>
#include <stdexcept>
#include <thread>
#ifdef Q_OS_WIN
#include <qt_windows.h>
#elif defined(Q_OS_LINUX)
#include <unistd.h>
#endif

namespace ct::mosaic
{
namespace
{
constexpr size_t MiB=size_t(1)<<20;

size_t availableMiB()
{
#ifdef Q_OS_WIN
    MEMORYSTATUSEX m{};
    m.dwLength=sizeof(m);
    if (GlobalMemoryStatusEx(&m))
        return std::min(m.ullAvailPhys,m.ullAvailPageFile)/MiB;
#elif defined(Q_OS_LINUX)
    const auto pages=sysconf(_SC_AVPHYS_PAGES), bytes=sysconf(_SC_PAGESIZE);
    if (pages>0 && bytes>0) return size_t(pages)*size_t(bytes)/MiB;
#endif
    return 8192; // Conservative when the OS cannot report memory pressure.
}

struct Plan
{
    size_t available, cache, planes;
    int rows, reads, prefetch, writes, writers;
    size_t canvasBytes;

    explicit Plan(const FusionJob &j)
    {
        const auto limit=[&](const char *key,int fallback,int hi){
            return std::clamp(j.options.value(key).toInt(fallback),1,std::max(1,hi));
        };
        available=availableMiB();
        const size_t plane=size_t(j.width)*j.width*sizeof(float);
        const size_t row=size_t(j.outWidth)*2*sizeof(float);
        // Keep headroom for acquisition, single-tile reconstruction, the OS
        // and additional references retained in the in-flight block queues.
        if (plane>available*MiB/8 || row>available*MiB/16)
            throw std::runtime_error("Insufficient available memory for Mosaic input or output row.");
        const int cap=int(std::min<size_t>(32768,available/10));
        cache=size_t(limit("SLICE_CACHE_MIB",available>=196608 ? 16384 : 8192,cap))*MiB;
        cache=std::max(cache,plane);
        const auto canvas=limit("CANVAS_MIB",1024,int(std::min<size_t>(2048,available/32)));
        rows=int(std::clamp<size_t>(size_t(canvas)*MiB/row,1,j.outHeight));
        canvasBytes=row*rows;
        const int readCap=qint64(j.outWidth)>3*qint64(j.width) ? 6 : 3;
        reads=limit("READ_THREADS",std::clamp(QThread::idealThreadCount()/4,2,readCap),16);
        prefetch=limit("PREFETCH_BLOCKS",3,8);
        writes=limit("WRITE_QUEUE_BLOCKS",6,int(std::min<size_t>(12,(available*MiB/16)/(canvasBytes/2))));
        const int defaultWriters=canvasBytes/2>=64*MiB && available>=8192 ? 2 : 1;
        writers=rows==j.outHeight ? limit("TIFF_WRITERS",defaultWriters,std::min(writes,4)) : 1;
        // Bound each batch even with thousands of tiles. Ordinarily queued
        // blocks share virtually all their immutable planes with the LRU.
        planes=std::max<size_t>(1,std::min(cache/plane,(available*MiB/8)/(prefetch+2)/plane));
    }
};

struct Source {
    int z, y, rows;
    bool last;
    Fuser::Batch tiles;
};
struct Output {
    int z, y;
    cv::Mat image;
};

// Workers flush independently, but only the ordered consumer may publish
// Slice_N. Uncommitted, private staging files disappear on stop or failure.
struct PendingFile {
    QString staging,finalPath;
    qint64 nanos=0;
    bool saved=false;
    ~PendingFile() { if (saved) QFile::remove(staging); }
    void publish()
    {
        QFile f(staging);
        if (!f.rename(finalPath))
            throw std::runtime_error(QString("Could not save Mosaic slice %1 (%2).")
                                     .arg(finalPath,f.errorString()).toStdString());
        saved=false;
    }
};

std::unique_ptr<PendingFile> stageSlice(QString path,cv::Mat block)
{
    QElapsedTimer timer;
    timer.start();
    auto pending=std::make_unique<PendingFile>();
    pending->finalPath=path;
    pending->staging=path+"."+QUuid::createUuid().toString(QUuid::Id128)+".part";
    QString error;
    if (!writeFloatTiff(pending->staging,block.cols,block.rows,[&](int){return block;},&error))
        throw std::runtime_error(QString("Could not save Mosaic slice %1 (%2).").arg(path,error).toStdString());
    pending->saved=true;
    pending->nanos=timer.nsecsElapsed();
    return pending;
}

// One failure path for all three stages. Producers must be able to unwind
// even if the consumer has failed while the queue was at capacity.
class Pipeline
{
public:
    explicit Pipeline(const std::atomic_bool &stop) : stop_(stop) {}
    void check() const
    {
        if (stop_.load()) throw std::runtime_error("Mosaic stopped by user.");
        if (aborted_.load()) throw std::runtime_error("Mosaic pipeline interrupted.");
    }
    void fail(std::exception_ptr error)
    {
        std::lock_guard lock(mutex_);
        if (!failure_) failure_=error;
        aborted_.store(true);
        ready_.notify_all();
    }
    void rethrow() const { if (failure_) std::rethrow_exception(failure_); }
    template<typename T> void put(std::deque<T> &queue,T item,int limit,int &peak,
                                  const std::function<void()> &whileWaiting={})
    {
        std::unique_lock lock(mutex_);
        while (int(queue.size())>=limit) {
            check();
            wait(lock,whileWaiting);
        }
        check();
        queue.push_back(std::move(item));
        peak=std::max(peak,int(queue.size()));
        ready_.notify_all();
    }
    template<typename T> T get(std::deque<T> &queue,const std::function<void()> &whileWaiting={})
    {
        std::unique_lock lock(mutex_);
        while (queue.empty()) {
            check();
            wait(lock,whileWaiting);
        }
        check();
        T item=std::move(queue.front());
        queue.pop_front();
        ready_.notify_all();
        return item;
    }
    std::deque<Source> inputs;
    std::deque<Output> outputs;
    int readPeak=0,writePeak=0;
private:
    void wait(std::unique_lock<std::mutex> &lock,const std::function<void()> &whileWaiting)
    {
        ready_.wait_for(lock,std::chrono::milliseconds(50));
        if (whileWaiting) {
            lock.unlock();
            whileWaiting();
            lock.lock();
        }
    }
    const std::atomic_bool &stop_;
    std::atomic_bool aborted_{false};
    std::exception_ptr failure_;
    std::mutex mutex_;
    std::condition_variable ready_;
};
} // namespace

bool validTuningOption(const QString &key,const QJsonValue &value)
{
    if (key=="FUSION_BACKEND") return value=="auto" || value=="cpu" || value=="cuda";
    const auto range=[&](int limit){return value.isDouble() && value.toInt()>=1 && value.toInt()<=limit;};
    if (key=="SLICE_CACHE_MIB") return range(32768);
    if (key=="CANVAS_MIB") return range(2048);
    if (key=="PREFETCH_BLOCKS") return range(8);
    if (key=="WRITE_QUEUE_BLOCKS") return range(12);
    if (key=="READ_THREADS") return range(16);
    if (key=="TIFF_WRITERS") return range(4);
    if (key=="MATCH_WORKERS") return range(4);
    return false;
}

void fuseToDisk(const FusionJob &j,const std::atomic_bool &stop,const MosaicLog &log,
                QJsonObject &report,const std::function<void(int)> &checkpoint)
{
    const Plan p(j);
    QVector<int> work=j.pending;
    if (work.empty()) {
        work.reserve(j.count);
        for (int z=0;z<j.count;++z) work.append(z);
    }
    if (work.empty() || work.front()<0 || work.back()>=j.count ||
        std::adjacent_find(work.cbegin(),work.cend(),std::greater_equal<int>())!=work.cend())
        throw std::logic_error("Invalid Mosaic slice work list.");
    const int reused=j.count-int(work.size());
    QJsonArray stamps=report.value("SLICE_MTIME_MS").toArray();
    while (stamps.size()<j.count) stamps.append(0);
    Fuser fuser(j.width,j.height,j.radius,j.feather,j.overlap,stop,j.geometry,p.cache,p.reads);
    Pipeline pipe(stop);
    log(QString("Mosaic fusion: %1 row(s) per block, %2 MiB slice cache, %3 output planes. "
                "%4 readers, prefetch %5, writer queue %6, %7 TIFF writers.")
        .arg(p.rows).arg(p.cache/MiB).arg(j.count).arg(p.reads).arg(p.prefetch).arg(p.writes).arg(p.writers));
    QElapsedTimer wall;
    wall.start();
    qint64 resample=0,write=0,readWait=0,writeWait=0,backpressure=0;
    size_t trimmed=p.cache;
    const QString backend=j.options.value("FUSION_BACKEND").toString("auto");
    QJsonObject gpuStats;
    QString fallback;
    int gpuBlocks=0,cpuBlocks=0;
    qint64 replayReads=0;
    int sourceBatches=0,replayBlocks=0;

    const auto reader=[&] {
        try {
            const size_t planeBytes=size_t(j.width)*j.width*sizeof(float);
            for (const int z:std::as_const(work)) {
                if (z%16==0 && trimmed>256*MiB) {
                    const size_t free=availableMiB()*MiB;
                    if (free<3*trimmed) {
                        trimmed=std::max<size_t>(256*MiB,free/5);
                        fuser.trim(trimmed);
                    }
                }
                for (int y=0;y<j.outHeight;y+=p.rows) {
                    pipe.check();
                    const int rows=std::min(p.rows,j.outHeight-y);
                    const size_t planes=std::min(p.planes,std::max<size_t>(1,trimmed/planeBytes));
                    fuser.prepare(j.tiles,j.placements,j.origin,y,j.first+z,{j.outWidth,rows},planes,
                        [&](Fuser::Batch tiles,bool last) {
                            pipe.put(pipe.inputs,Source{z,y,rows,last,std::move(tiles)},p.prefetch,pipe.readPeak);
                        });
                }
            }
        } catch (...) { pipe.fail(std::current_exception()); }
    };
    const auto compute=[&] {
        try {
            cv::Mat sum,weights;
            auto &priority=gpuWorkPriority();
            std::unique_lock device(priority.device,std::defer_lock);
            std::unique_ptr<GpuFuser> gpu;
            bool attempt=backend=="cuda" || (backend=="auto" && j.width>=512);
            bool gpuInProgress=false,replay=false;
            const auto zero=[&](int rows) {
                sum=cv::Mat::zeros(rows,j.outWidth,CV_32F);
                weights=cv::Mat::zeros(rows,j.outWidth,CV_32F);
            };
            const auto switchToCpu=[&](QString reason) {
                fallback=std::move(reason);
                if (gpu) gpuStats=gpu->stats();
                gpu.reset();
                if (device.owns_lock()) device.unlock();
                attempt=false;
                replay=gpuInProgress;
                gpuInProgress=false;
            };
            const std::function<void()> yieldGpu=[&] {
                if (attempt && backend=="auto" && priority.foregroundRequests.load()>0)
                    switchToCpu(QStringLiteral("GPU reserved for CT reconstruction."));
            };
            for (;;) {
                QElapsedTimer timer;
                timer.start();
                auto src=pipe.get(pipe.inputs,yieldGpu);
                ++sourceBatches;
                readWait+=timer.nsecsElapsed();
                timer.restart();
                bool fused=false;
                yieldGpu();
                if (attempt) {
                    try {
                        if (!gpu) {
                            if (!device.try_lock())
                                throw std::runtime_error("GPU reserved for CT reconstruction.");
                            gpu=std::make_unique<GpuFuser>(j,fuser,p.rows);
                        }
                        if (!gpuInProgress) gpu->begin(src.rows);
                        gpu->accumulate(src.tiles,stop);
                        fused=true;
                        if (src.last) {
                            sum=gpu->finish();
                            ++gpuBlocks;
                            gpuInProgress=false;
                        } else {
                            gpuInProgress=true;
                        }
                    } catch (const std::runtime_error &e) {
                        if (stop.load() || backend=="cuda") throw;
                        switchToCpu(QString::fromUtf8(e.what()));
                        fused=false;
                    }
                }
                if (!fused) {
                    if (replay) {
                        if (src.last) {
                            src.tiles.clear();
                            zero(src.rows);
                            replayReads+=fuser.replay(j.tiles,j.placements,j.origin,src.y,
                                                      j.first+src.z,sum,weights);
                            ++replayBlocks;
                            replay=false;
                        }
                    } else {
                        if (sum.empty()) zero(src.rows);
                        fuser.blend(j.placements,src.tiles,sum,weights);
                    }
                    if (src.last) {
                        fuser.normalize(sum,weights);
                        ++cpuBlocks;
                    }
                }
                src.tiles.clear();
                resample+=timer.nsecsElapsed();
                if (src.last) {
                    timer.restart();
                    pipe.put(pipe.outputs,Output{src.z,src.y,std::move(sum)},p.writes,pipe.writePeak,yieldGpu);
                    backpressure+=timer.nsecsElapsed();
                    if (src.z==work.constLast() && src.y+src.rows==j.outHeight) break;
                }
            }
            if (gpu) gpuStats=gpu->stats();
        } catch (...) { pipe.fail(std::current_exception()); }
    };
    std::thread readThread,computeThread;
    try {
        readThread=std::thread(reader);
        computeThread=std::thread(compute);
        QThreadPool tiffPool;
        tiffPool.setMaxThreadCount(p.writers);
        std::deque<std::future<std::unique_ptr<PendingFile>>> pending;
        int published=0;
        const auto complete=[&](const QString &path) {
            const int z=work.at(published++);
            stamps[z]=QFileInfo(path).lastModified().toMSecsSinceEpoch();
            const int total=reused+published;
            report["WRITTEN_SLICES"]=total;
            if (published%32==1 || total==j.count) {
                report["SLICE_MTIME_MS"]=stamps;
                checkpoint(total);
                log(QString("Mosaic saved %1/%2 slices (%3 x %4), elapsed=%5 s.")
                    .arg(total).arg(j.count).arg(j.outWidth).arg(j.outHeight).arg(wall.elapsed()/1000.,0,'f',1));
            }
        };
        const auto commitOne=[&] {
            auto ready=pending.front().get();
            pending.pop_front();
            pipe.check();
            QElapsedTimer timer;
            timer.start();
            ready->publish();
            write+=ready->nanos+timer.nsecsElapsed();
            complete(ready->finalPath);
        };
        for (const int z:std::as_const(work)) {
            pipe.check();
            const auto path=QDir(j.output).filePath(QString("Slice_%1.tif").arg(z+1,7,10,QLatin1Char('0')));
            const auto consume=[&](int row) {
                QElapsedTimer timer;
                timer.start();
                auto block=pipe.get(pipe.outputs);
                writeWait+=timer.nsecsElapsed();
                if (block.z!=z || block.y!=row) throw std::logic_error("Out-of-order Mosaic rows.");
                return std::move(block.image);
            };
            const auto waited=writeWait;
            if (p.writers>1) {
                std::packaged_task<std::unique_ptr<PendingFile>()> fileTask(
                    [path,image=consume(0)]() mutable {return stageSlice(path,std::move(image));});
                pending.push_back(fileTask.get_future());
                tiffPool.start(std::move(fileTask));
                if (int(pending.size())==p.writers) commitOne();
                continue;
            }
            QElapsedTimer timer;
            timer.start();
            QString error;
            if (!writeFloatTiff(path,j.outWidth,j.outHeight,consume,&error))
                throw std::runtime_error(QString("Could not save Mosaic slice %1 (%2).").arg(path,error).toStdString());
            write+=timer.nsecsElapsed()-(writeWait-waited);
            complete(path);
        }
        while (!pending.empty()) commitOne();
    } catch (...) { pipe.fail(std::current_exception()); }
    if (computeThread.joinable()) computeThread.join();
    if (readThread.joinable()) readThread.join();
    report["SLICE_MTIME_MS"]=stamps;
    report["FUSION_SECONDS"]=wall.elapsed()/1000.;
    const auto stats=fuser.readStats();
    report["FUSION_TIMING"]=QJsonObject{
        {"OVERLAPPED",true},{"BACKEND",gpuBlocks ? (cpuBlocks ? "CUDA+CPU" : "CUDA") : "CPU"},
        {"CUDA",gpuStats},{"CPU_BLOCKS",cpuBlocks},{"GPU_BLOCKS",gpuBlocks},{"GPU_FALLBACK",fallback},
        {"SOURCE_BATCHES",sourceBatches},{"CPU_REPLAY_BLOCKS",replayBlocks},{"CPU_REPLAY_READS",replayReads},
        {"TILE_READ_SECONDS",stats.nanoseconds*1.e-9},
        {"RESAMPLE_SECONDS",resample*1.e-9},{"TIFF_WRITE_SECONDS",write*1.e-9},
        {"RESAMPLE_WAIT_INPUT_SECONDS",readWait*1.e-9},{"WRITE_WAIT_OUTPUT_SECONDS",writeWait*1.e-9},
        {"RESAMPLE_BACKPRESSURE_SECONDS",backpressure*1.e-9},
        {"TILE_SLICES_READ",stats.slices},{"TILE_SLICES_READ_IN_PARALLEL",stats.parallelReads},
        {"TILE_SLICE_CACHE_HITS",stats.cacheHits},{"REUSED_BUFFERS",stats.reusedBuffers},
        {"PEAK_CACHED_PLANES",stats.peakPlanes},{"AVAILABLE_MIB",qint64(p.available)},
        {"CACHE_LIMIT_MIB",qint64(p.cache/MiB)},{"FINAL_CACHE_LIMIT_MIB",qint64(trimmed/MiB)},
        {"CANVAS_BYTES",qint64(p.canvasBytes)},{"ROWS_PER_BLOCK",p.rows},
        {"READ_THREADS",p.reads},{"TIFF_WRITERS",p.writers},
        {"PREFETCH_PEAK",pipe.readPeak},{"WRITE_QUEUE_PEAK",pipe.writePeak}};
    pipe.rethrow();
    if (!fallback.isEmpty()) log("Mosaic CUDA fallback to CPU: "+fallback);
    log(QString("Mosaic fusion: %1 CUDA blocks, %2 CPU blocks, %3 s wall time.")
        .arg(gpuBlocks).arg(cpuBlocks).arg(wall.elapsed()/1000.,0,'f',2));
}
} // namespace ct::mosaic
