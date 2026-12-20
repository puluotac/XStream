#pragma once
#include "core/stitch/MosaicGraph.h"
#include <QElapsedTimer>
#include <QThreadPool>
#include <any>
#include <future>
#include <map>
#include <mutex>
#include <QCryptographicHash>
#include <QJsonArray>
#include <type_traits>

namespace ct::mosaic
{
// Persist the actual tie points, including their sampling heights. The global
// solver needs all of them, not just a translation or an average NCC score.
QJsonObject loadObservation(const QString &dir,const QByteArray &key);
bool saveObservation(const QString &dir,const QByteArray &key,const QJsonObject &observation);

template<class Edge> QJsonObject packObservation(const Edge &e)
{
    QJsonArray points;
    for (const auto &p:e.points) {
        if constexpr (std::is_same_v<decltype(p.a),cv::Point2d>)
            points.append(QJsonArray{p.a.x,p.a.y,p.b.x,p.b.y,p.score,p.sample});
        else
            points.append(QJsonArray{p.a[0],p.a[1],p.a[2],p.b[0],p.b[1],p.b[2],p.score,p.sample});
    }
    return {{"AXIS",e.axis},{"PLANES",e.planes},{"CANDIDATES",e.candidates},{"TIES",points}};
}

template<class Edge> bool unpackObservation(const QJsonObject &o,Edge &edge,int height)
{
    if (o.isEmpty() || o["AXIS"]!=edge.axis) return false;
    Edge restored=edge;
    restored.candidates=o["CANDIDATES"].toInt(-1);
    restored.planes=o["PLANES"].toArray();
    const auto points=o["TIES"].toArray();
    if (points.isEmpty() || points.size()>restored.candidates || restored.planes.isEmpty()) return false;
    for (auto v:restored.planes) {
        auto plane=v.toArray();
        if (plane.size()!=2) return false;
        for (auto k:plane) if (k.toInt(-1)<0 || k.toInt()>=height) return false;
    }
    using Tie=typename std::decay_t<decltype(restored.points)>::value_type;
    for (auto v:points) {
        auto a=v.toArray();
        for (auto x:a) if (!x.isDouble() || !std::isfinite(x.toDouble())) return false;
        Tie p{};
        constexpr bool xy=std::is_same_v<decltype(p.a),cv::Point2d>;
        if (a.size()!=(xy?6:8)) return false;
        if constexpr (xy) {
            p.a={a[0].toDouble(),a[1].toDouble()};
            p.b={a[2].toDouble(),a[3].toDouble()};
        } else {
            p.a=cv::Vec3d(a[0].toDouble(),a[1].toDouble(),a[2].toDouble());
            p.b=cv::Vec3d(a[3].toDouble(),a[4].toDouble(),a[5].toDouble());
        }
        p.sample=a.last().toInt(-1);
        p.score=a.at(a.size()-2).toDouble();
        const int index=p.sample-int(xy); // XY samples are 1-based, volume samples 0-based.
        if (index<0 || index>=restored.planes.size() || p.score<0 || p.score>1.001) return false;
        restored.points.push_back(p);
    }
    edge=std::move(restored);
    return true;
}

// Only cache local observations, never a partial global fit. The two
// endpoints have stable content identities, but the array indices change
// as tiles arrive in snake order.
class PairCache
{
public:
    template<class Edge> bool get(const QByteArray &key,Edge &e) const
    {
        std::lock_guard lock(mutex_);
        const auto it=entries_.find(key);
        if (it==entries_.end()) return false;
        const auto *edge=std::any_cast<Edge>(&it->second);
        if (!edge) return false;
        const int i=e.i,j=e.j;
        e=*edge;
        e.i=i;
        e.j=j;
        return true;
    }
    template<class Edge> void put(const QByteArray &key,const Edge &e)
    {
        std::lock_guard lock(mutex_);
        if (entries_.size()>=2048) entries_.erase(entries_.begin());
        entries_.insert_or_assign(key,e);
    }
    struct Verified {
        QByteArray geometry, pipeline, inventory;
        Registration fit;
    };
    Verified previous() const
    {
        std::lock_guard lock(mutex_);
        return last_;
    }
    void remember(Verified solution)
    {
        std::lock_guard lock(mutex_);
        last_=std::move(solution);
    }
private:
    mutable std::mutex mutex_;
    std::map<QByteArray,std::any> entries_;
    Verified last_;
};

// Validate a session's previous solution against the new pixels before
// reusing it after an Alpha or stripe-filter change.
bool validatePrevious(const QVector<DiskTile> &tiles,const Registration &previous,
                      int width,int height,double radius,const std::atomic_bool &stop);

// Jobs run independently but commits and the solver see the same sorted
// spatial order as the sequential implementation, even if one edge is slow.
template<class Edge,class Match,class Progress>
QJsonObject matchPairs(const QVector<DiskTile> &tiles,std::vector<Edge> &edges,
                       const Matching &opts,double radius,bool volume,
                       const std::atomic_bool &stop,Match match,Progress progress)
{
    QElapsedTimer timer;
    timer.start();
    int hits=0,done=0;
    std::atomic_int restored{0},saveErrors{0};
    const int workers=std::clamp(opts.workers,1,std::max(1,std::min(4,int(edges.size()))));
    auto work=[&](Edge &e) {
        checkStop(stop);
        const auto &a=tiles[e.i],&b=tiles[e.j];
        const bool cacheable=opts.cache && !a.identity.isEmpty() && !b.identity.isEmpty();
        QByteArray key;
        if (cacheable) {
            key=(volume?QByteArray("volume:"):QByteArray("xy:"))+QByteArray::number(radius,'g',17)
                +":"+a.identity+":"+b.identity;
            if (opts.cache->get(key,e)) return true;
            if (!opts.checkpointDir.isEmpty() &&
                unpackObservation(loadObservation(opts.checkpointDir,key),e,int(a.files.size()))) {
                opts.cache->put(key,e);
                ++restored;
                return true;
            }
        }
        match(e,a,b);
        checkStop(stop);
        if (cacheable && e.rejected.isEmpty()) {
            if (!opts.checkpointDir.isEmpty()) {
                auto o=packObservation(e);
                o["A"]=QJsonArray{a.ix,a.iy,a.iz};
                o["B"]=QJsonArray{b.ix,b.iy,b.iz};
                if (!saveObservation(opts.checkpointDir,key,o)) ++saveErrors;
            }
            opts.cache->put(key,e);
        }
        return false;
    };
    if (workers==1) {
        for (auto &edge:edges) {
            hits+=int(work(edge));
            progress(edge,++done);
        }
    } else {
        // A long edge may delay a progress message, but it must not leave
        // other workers idle. Only reporting and the fit need spatial order.
        QThreadPool pool;
        pool.setMaxThreadCount(workers);
        std::vector<std::future<bool>> matches;
        matches.reserve(edges.size());
        try {
            for (auto &edge:edges) {
                checkStop(stop);
                std::packaged_task<bool()> task([&,entry=&edge] {return work(*entry);});
                matches.push_back(task.get_future());
                pool.start(std::move(task));
            }
            for (auto &match:matches) {
                hits+=int(match.get());
                progress(edges[done],done+1);
                ++done;
            }
        } catch (...) {
            pool.clear();
            pool.waitForDone();
            throw;
        }
    }
    return {{"CACHED_PAIRS",hits},{"RESTORED_PAIRS",restored.load()},{"PAIR_SAVE_ERRORS",saveErrors.load()},
            {"MATCHED_NOW",done-hits},{"MATCH_WORKERS",workers},
            {"MATCH_SECONDS",timer.elapsed()/1000.}};
}
} // namespace ct::mosaic
