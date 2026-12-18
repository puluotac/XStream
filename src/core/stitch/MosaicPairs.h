#pragma once
#include "core/stitch/MosaicGraph.h"
#include <QElapsedTimer>
#include <QThreadPool>
#include <any>
#include <future>
#include <map>
#include <mutex>
#include <QCryptographicHash>

namespace ct::mosaic
{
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
        }
        match(e,a,b);
        checkStop(stop);
        if (cacheable && e.rejected.isEmpty()) opts.cache->put(key,e);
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
    return {{"CACHED_PAIRS",hits},{"MATCHED_NOW",done-hits},{"MATCH_WORKERS",workers},
            {"MATCH_SECONDS",timer.elapsed()/1000.}};
}
} // namespace ct::mosaic
