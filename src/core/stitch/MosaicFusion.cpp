#include "core/stitch/MosaicFusion.h"
#include "core/stitch/MosaicGraph.h"

#include <QElapsedTimer>
#include <QSemaphore>
#include <exception>
#include <memory>
#include <vector>

namespace ct::mosaic
{
Placement placement(const DiskTile &tile,const Correction &correction,int width,int height,
                    bool volumetric, const GeometryCorrection &geometry)
{
    const cv::Vec3d half((width-1)*.5,(width-1)*.5,(height-1)*.5);
    const double c=std::cos(correction.radians),s=std::sin(correction.radians);
    Placement p;
    p.center=tile.origin+half+cv::Vec3d(correction.translation.x,correction.translation.y,correction.zShift);
    p.linear=volumetric ? correction.linear : cv::Matx33d(c,-s,0.,s,c,0.,0.,0.,1.);
    p.inverse=p.linear.inv(cv::DECOMP_LU);
    const double radial = half[0] * (1. + geometry.xyScaleChange(half[0]));
    const double axial = half[2] + geometry.zDisplacement(half[0]);
    for (int a = 0; a < 3; ++a)
        p.extent[a] = radial * std::hypot(p.linear(a, 0), p.linear(a, 1)) +
            axial * std::abs(p.linear(a, 2));
    return p;
}

cv::Vec2d axialRange(const Placement &pose, int height, double radius,
                     const GeometryCorrection &geometry)
{
    const double half = .5 * (height - 1);
    const double gainZ = pose.linear(2, 2);
    const double gainXY = std::hypot(pose.linear(2, 0), pose.linear(2, 1));
    if (!geometry.active())
        return {pose.center[2] - gainZ * half - gainXY * radius,
                pose.center[2] + gainZ * (height - half) + gainXY * radius};

    const auto &a = geometry.coefficients;
    const double maxR = radius / geometry.xyRadius;
    const auto bound = [&](double z, double side) {
        const double normalizedZ = z / geometry.zRadius;
        const double constant = pose.center[2] + gainZ * (z + a[2] * normalizedZ * normalizedZ);
        const double linear = side * gainXY * (geometry.xyRadius +
            (a[0] + a[1] * normalizedZ) * normalizedZ);
        const double quadratic = gainZ * (a[3] + a[5] * normalizedZ);
        const double cubic = side * gainXY * a[4];
        double best = constant;
        const auto evaluate = [&](double r) {
            if (r <= 0 || r > maxR) return;
            const double value = constant + r * (linear + r * (quadratic + r * cubic));
            best = side < 0 ? std::min(best, value) : std::max(best, value);
        };
        evaluate(maxR);
        if (std::abs(cubic) > 1.e-12) {
            const double discriminant = quadratic * quadratic - 3. * cubic * linear;
            if (discriminant >= 0) {
                const double root = std::sqrt(discriminant);
                evaluate((-quadratic - root) / (3. * cubic));
                evaluate((-quadratic + root) / (3. * cubic));
            }
        } else if (std::abs(quadratic) > 1.e-12) {
            evaluate(-linear / (2. * quadratic));
        }
        return best;
    };
    // The validated correction and tilt limits preserve monotonic Z for
    // every ray of the local cylinder. Only the two end faces can extend Z.
    return {bound(-half, -1.), bound(height - half, 1.)};
}

Fuser::Fuser(int width,int height,double radius,double feather,double overlap,
             const std::atomic_bool &stop, const GeometryCorrection &geometry,
             size_t cacheBytes,int readerCount)
    :width_(width),height_(height),halfWidth_((width-1)*.5),halfHeight_((height-1)*.5),
     axialFeather_(std::max(1.,height*overlap*.5)),radius_(radius),
     mask_(width,width,CV_32F),stop_(stop),
     geometry_(geometry),
     cacheLimit_(std::max<size_t>(1,cacheBytes/(size_t(width)*width*sizeof(float))))
{
    readers_.setMaxThreadCount(std::clamp(readerCount,1,16));
    cv::parallel_for_(cv::Range(0,width),[&](const cv::Range &rows) {
        for (int y=rows.start;y<rows.end;++y) {
            if (stop_.load()) return;
            auto *row=mask_.ptr<float>(y);
            for (int x=0;x<width;++x)
                row[x]=float(std::clamp((radius-std::hypot(x-halfWidth_,y-halfWidth_))/feather,0.,1.));
        }
    });
}

cv::Mat Fuser::evictOldest()
{
    auto &entry=recent_.back();
    cv::Mat reusable;
    if (entry.plane.use_count()==1) reusable=std::move(*entry.plane);
    cache_.erase(entry.key);
    recent_.pop_back();
    return reusable;
}

void Fuser::trim(size_t bytes)
{
    cacheLimit_=std::min(cacheLimit_,std::max<size_t>(1,bytes/(size_t(width_)*width_*sizeof(float))));
    while (recent_.size()>cacheLimit_) evictOldest();
}

void Fuser::cache(SliceKey key, cv::Mat plane, bool prefetched)
{
    if (recent_.size() >= cacheLimit_) evictOldest();
    recent_.push_front({key, std::make_shared<cv::Mat>(std::move(plane)), prefetched});
    cache_.emplace(key, recent_.begin());
    readStats_.peakPlanes=std::max(readStats_.peakPlanes,qint64(recent_.size()));
}

std::shared_ptr<const cv::Mat> Fuser::slice(const DiskTile &tile,int tileIndex,int planeIndex)
{
    const SliceKey key{tileIndex,planeIndex};
    const auto found=cache_.find(key);
    if (found!=cache_.end()) {
        if (found->second->prefetched) found->second->prefetched = false;
        else ++readStats_.cacheHits;
        recent_.splice(recent_.begin(),recent_,found->second);
        return found->second->plane;
    }
    checkStop(stop_);
    QElapsedTimer timer;
    timer.start();
    auto buffer=recent_.size()>=cacheLimit_ ? evictOldest() : cv::Mat{};
    if (!buffer.empty()) ++readStats_.reusedBuffers;
    auto plane=readPlane(tile,planeIndex,width_,std::move(buffer));
    readStats_.nanoseconds += timer.nsecsElapsed();
    ++readStats_.slices;
    cache(key,std::move(plane),false);
    return recent_.front().plane;
}

void Fuser::prefetch(const QVector<DiskTile> &tiles, const std::vector<Slab> &batch)
{
    std::vector<SliceKey> missing;
    for (const auto &slab : batch)
        for (int planeIndex = slab.first; planeIndex <= slab.last; ++planeIndex) {
            const SliceKey key{slab.tileIndex, planeIndex};
            const auto found = cache_.find(key);
            if (found == cache_.end()) missing.push_back(key);
            else recent_.splice(recent_.begin(), recent_, found->second);
        }
    if (missing.size() < 2) return;

    // Reserve space before reading. Needed cache entries were moved to the
    // front, and the batch is no larger than the cache itself.
    QElapsedTimer timer;
    timer.start();
    const int count=int(missing.size());
    std::vector<cv::Mat> images(count);
    int recycled=0;
    while (recent_.size()+missing.size()>cacheLimit_) {
        auto buffer=evictOldest();
        if (!buffer.empty()) images[recycled++]=std::move(buffer);
    }
    readStats_.reusedBuffers+=recycled;
    // Dedicated workers avoid nesting I/O inside CPU resampling's OpenCV pool.
    const int workers=std::min(count,readers_.maxThreadCount());
    auto done=std::make_shared<QSemaphore>();
    std::atomic_int next{0};
    std::vector<std::exception_ptr> errors(workers);
    const auto read=[&](int worker) {
        try {
            for (int k=next++;k<count;k=next++) {
                checkStop(stop_);
                const auto [tileIndex,planeIndex]=missing[k];
                images[k]=readPlane(tiles[tileIndex],planeIndex,width_,std::move(images[k]));
            }
        } catch (...) {
            errors[worker]=std::current_exception();
            next.store(count);
        }
    };
    int started=0;
    try {
        for (int i=1;i<workers;++i) {
            readers_.start([&,i,done] {read(i); done->release();});
            ++started;
        }
    } catch (...) {
        done->acquire(started);
        throw;
    }
    read(0);
    done->acquire(started);
    for (auto error:errors) if (error) std::rethrow_exception(error);
    readStats_.nanoseconds += timer.nsecsElapsed();
    readStats_.slices += count;
    if (workers>1) readStats_.parallelReads += count;
    for (int k = 0; k < count; ++k) cache(missing[k], std::move(images[k]), true);
}

float Fuser::axialWeight(double z) const
{
    return float(std::min(1.,std::min(z+1.,height_-z)/axialFeather_));
}

Fuser::Slab Fuser::sourceSlab(int tileIndex, const Placement &pose, const cv::Vec3d &origin,
                            int rowStart, int planeIndex, cv::Size outputSize) const
{
    Slab slab{tileIndex};
    slab.center = pose.center - origin - cv::Vec3d(0., rowStart, 0.);
    const auto &center = slab.center;
    const double z = planeIndex - center[2];
    if (std::abs(z) > pose.extent[2] + 1.5) return slab;
    const int left = std::max(0, int(std::floor(center[0] - pose.extent[0])) - 1);
    const int right = std::min(outputSize.width, int(std::ceil(center[0] + pose.extent[0])) + 2);
    const int top = std::max(0, int(std::floor(center[1] - pose.extent[1])) - 1);
    const int bottom = std::min(outputSize.height, int(std::ceil(center[1] + pose.extent[1])) + 2);
    if (left >= right || top >= bottom) return slab;
    slab.roi = cv::Rect(left, top, right - left, bottom - top);
    slab.relativeZ = z;
    const auto &inverse = pose.inverse;
    const bool correct = geometry_.active();
    slab.volume = correct || std::abs(inverse(2, 0)) + std::abs(inverse(2, 1)) > 1.e-12;
    slab.localZ = halfHeight_ + inverse(2, 2) * z;
    if (!slab.volume) {
        if (slab.localZ < 0 || slab.localZ >= height_) return slab;
        slab.first = int(slab.localZ);
        slab.last = slab.first;
        if (slab.localZ > slab.first && slab.first + 1 < height_) ++slab.last;
        return slab;
    }

    double low = height_, high = -1;
    for (int y : {top, bottom - 1})
        for (int x : {left, right - 1}) {
            const double k = slab.localZ + inverse(2, 0) * (x - center[0]) + inverse(2, 1) * (y - center[1]);
            low = std::min(low, k);
            high = std::max(high, k);
        }
    if (correct) {
        const auto offset = geometry_.zOffsetRange(low - halfHeight_, high - halfHeight_, radius_ + 2.);
        low -= offset[1];
        high -= offset[0];
    }
    if (low >= height_ || high < 0) return slab;
    slab.first = std::max(0, int(std::floor(low)));
    slab.last = std::min(height_ - 1, int(std::floor(high)) + 1);
    return slab;
}

void Fuser::prepare(const QVector<DiskTile> &tiles, const QVector<Placement> &placements,
                    const cv::Vec3d &origin, int rowStart, int planeIndex, cv::Size size,
                    size_t batchPlanes, const Consumer &consume)
{
    Batch batch;
    size_t count=0;
    const auto flush=[&](bool last) {
        if (count<=cacheLimit_) prefetch(tiles,batch);
        for (auto &slab:batch) {
            checkStop(stop_);
            for (int k=slab.first;k<=slab.last;++k)
                slab.planes.push_back(slice(tiles[slab.tileIndex],slab.tileIndex,k));
        }
        consume(std::move(batch),last);
        batch.clear();
        count=0;
    };
    for (int i=0;i<tiles.size();++i) {
        auto slab=sourceSlab(i,placements[i],origin,rowStart,planeIndex,size);
        if (slab.last<slab.first) continue;
        const size_t planes=slab.last-slab.first+1;
        if (!batch.empty() && count+planes>batchPlanes) flush(false);
        count+=planes;
        batch.push_back(std::move(slab));
    }
    flush(true); // Also emits empty blocks outside all tile cylinders.
}

void Fuser::blend(const QVector<Placement> &placements,const Batch &batch,
                  cv::Mat &sum,cv::Mat &weights) const
{
    for (const auto &slab:batch) {
        checkStop(stop_);
        const auto &pose=placements[slab.tileIndex];
        if (slab.volume) {
            addVolume(pose,slab,sum,weights);
        } else {
            cv::Mat plane=*slab.planes.front();
            if (slab.last!=slab.first) {
                const double fraction=slab.localZ-slab.first;
                cv::Mat interpolated;
                cv::addWeighted(plane,1.-fraction,*slab.planes.back(),fraction,0.,interpolated);
                plane=std::move(interpolated);
            }
            addPlane(pose,slab.center,slab.roi,slab.relativeZ,plane,sum,weights);
        }
    }
}

void Fuser::accumulate(const QVector<DiskTile> &tiles,const QVector<Placement> &placements,
                       const cv::Vec3d &origin,int rowStart,int planeIndex,cv::Mat &sum,cv::Mat &weights)
{
    prepare(tiles,placements,origin,rowStart,planeIndex,sum.size(),cacheLimit_,
            [&](Batch batch,bool){blend(placements,batch,sum,weights);});
}

qint64 Fuser::replay(const QVector<DiskTile> &tiles,const QVector<Placement> &placements,
                    const cv::Vec3d &origin,int rowStart,int planeIndex,
                    cv::Mat &sum,cv::Mat &weights) const
{
    qint64 reads=0;
    for (int i=0;i<tiles.size();++i) {
        checkStop(stop_);
        auto slab=sourceSlab(i,placements[i],origin,rowStart,planeIndex,sum.size());
        if (slab.last<slab.first) continue;
        for (int k=slab.first;k<=slab.last;++k) {
            checkStop(stop_);
            slab.planes.push_back(std::make_shared<const cv::Mat>(readPlane(tiles[i],k,width_)));
            ++reads;
        }
        Batch batch;
        batch.push_back(std::move(slab));
        blend(placements,batch,sum,weights);
    }
    return reads;
}

namespace
{
struct Weights
{
    float a,b,c,d;
    float sum() const {return a+b+c+d;}
    float sample(const float *row0,const float *row1) const {
        return a*row0[0]+b*row0[1]+c*row1[0]+d*row1[1];
    }
};

Weights xyWeights(const cv::Mat &mask,int x,int y,float fx,float fy)
{
    const auto *r=mask.ptr<float>(y)+x,*q=mask.ptr<float>(y+1)+x;
    return {(1-fx)*(1-fy)*r[0],fx*(1-fy)*r[1],(1-fx)*fy*q[0],fx*fy*q[1]};
}
} // namespace

void Fuser::addPlane(const Placement &pose,cv::Vec3d center,const cv::Rect &roi,double z,
                     const cv::Mat &plane,cv::Mat &sum,cv::Mat &weights) const
{
    const auto &A=pose.inverse;
    const float wz=axialWeight(halfHeight_+z*A(2,2));
    cv::parallel_for_(cv::Range(roi.y,roi.y+roi.height),[&](const cv::Range &rows) {
        for (int y=rows.start;y<rows.end;++y) {
            if (stop_.load()) return;
            auto *s=sum.ptr<float>(y),*w=weights.ptr<float>(y);
            const double u0=halfWidth_+A(0,1)*(y-center[1])+A(0,2)*z;
            const double v0=halfWidth_+A(1,1)*(y-center[1])+A(1,2)*z;
            for (int x=roi.x;x<roi.x+roi.width;++x) {
                const double u=u0+A(0,0)*(x-center[0]),v=v0+A(1,0)*(x-center[0]);
                if (u<0 || v<0 || u>=width_-1 || v>=width_-1) continue;
                const int ix=int(u),iy=int(v);
                const auto m=xyWeights(mask_,ix,iy,float(u-ix),float(v-iy));
                const float weight=m.sum();
                if (weight<=0) continue;
                s[x]+=wz*m.sample(plane.ptr<float>(iy)+ix,plane.ptr<float>(iy+1)+ix);
                w[x]+=wz*weight;
            }
        }
    });
}

void Fuser::addVolume(const Placement &pose, const Slab &slab,
                      cv::Mat &sum, cv::Mat &weights) const
{
    const auto &A=pose.inverse;
    const auto &center = slab.center;
    const auto &roi = slab.roi;
    const double z = slab.relativeZ;
    const int first = slab.first, last = slab.last;
    const bool correct = geometry_.active();
    // A small tilted slab touches only the source planes crossed by this
    // output row block. Previously read planes are reused by the LRU cache.
    const auto &planes=slab.planes;
    const cv::Vec3d half(halfWidth_, halfWidth_, halfHeight_);
    const double extendedRadius = radius_ + 2.;
    const double correctedRadius = extendedRadius * (1. + geometry_.xyScaleChange(extendedRadius));
    const double correctedRadiusSquared = correctedRadius * correctedRadius;
    cv::parallel_for_(cv::Range(roi.y,roi.y+roi.height),[&](const cv::Range &rows) {
        for (int y=rows.start;y<rows.end;++y) {
            if (stop_.load()) return;
            const auto baseXYZ = A * cv::Vec3d(0., y-center[1], z);
            auto *s=sum.ptr<float>(y),*w=weights.ptr<float>(y);
            for (int x=roi.x;x<roi.x+roi.width;++x) {
                const double dx=x-center[0];
                auto local = baseXYZ + cv::Vec3d(A(0, 0), A(1, 0), A(2, 0)) * dx;
                if (local[0] * local[0] + local[1] * local[1] > correctedRadiusSquared) continue;
                if (correct) local = geometry_.inverse(local);
                const double u = local[0] + half[0], v = local[1] + half[1], d = local[2] + half[2];
                if (d<0 || d>=height_ || u<0 || v<0 || u>=width_-1 || v>=width_-1) continue;
                const int ix=int(u),iy=int(v),iz=int(d);
                const auto m=xyWeights(mask_,ix,iy,float(u-ix),float(v-iy));
                const float weight=m.sum();
                if (weight<=0) continue;
                const int next = std::min(iz + 1, height_ - 1);
                if (iz < first || next > last)
                    throw std::runtime_error("Mosaic resampling exceeded its source slab bounds.");
                const auto &a=*planes[iz-first];
                const auto &b=*planes[next-first];
                const float wz=axialWeight(d),fraction=float(d-iz);
                const float old=m.sample(a.ptr<float>(iy)+ix,a.ptr<float>(iy+1)+ix);
                const float upper=m.sample(b.ptr<float>(iy)+ix,b.ptr<float>(iy+1)+ix);
                s[x]+=wz*(old+fraction*(upper-old));
                w[x]+=wz*weight;
            }
        }
    });
}

void Fuser::normalize(cv::Mat &sum,const cv::Mat &weights) const
{
    cv::parallel_for_(cv::Range(0,sum.rows),[&](const cv::Range &rows){
        for (int y=rows.start;y<rows.end;++y) {
            if (stop_.load()) return;
            auto *sv=sum.ptr<float>(y);
            const auto *wv=weights.ptr<float>(y);
            for (int x=0;x<sum.cols;++x) sv[x]=wv[x]>1.e-5f ? sv[x]/wv[x] : 0.f;
        }
    });
}
} // namespace ct::mosaic
