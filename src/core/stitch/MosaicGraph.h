#pragma once

#include "core/stitch/MosaicRegistration.h"
#include "core/io/ImageFileIo.h"
#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <vector>

namespace ct::mosaic
{
inline void checkStop(const std::atomic_bool &stop)
{
    if (stop.load()) throw std::runtime_error("Mosaic stopped by user.");
}

inline double percentile(std::vector<double> values, double fraction = .5)
{
    if (values.empty()) return 0;
    std::sort(values.begin(), values.end());
    const double pos = (values.size() - 1) * fraction;
    const auto j = static_cast<size_t>(pos);
    return values[j] + (values[std::min(j + 1, values.size() - 1)] - values[j]) * (pos - j);
}

inline cv::Mat readPlane(const DiskTile &tile, int k, int w, cv::Mat buffer = {})
{
    const auto image = readTiffPlane(tile.files[k],std::move(buffer));
    if (image.type()!=CV_32FC1 || image.size()!=cv::Size(w,w) || !cv::checkRange(image))
        throw std::runtime_error(("Invalid float32 registration slice: " + tile.files[k]).toStdString());
    return image;
}

struct Components
{
    std::vector<int> root;
    explicit Components(int n) : root(n) { std::iota(root.begin(),root.end(),0); }
    int find(int i)
    {
        while (root[i]!=i) { root[i]=root[root[i]]; i=root[i]; }
        return i;
    }
    void join(int i, int j)
    {
        i=find(i); j=find(j);
        root[std::max(i,j)]=std::min(i,j);
    }
};

// Block-Jacobi preconditioned conjugate gradients. One block per tile
// and one off-diagonal block per accepted neighbour pair.
template<int N> struct GraphLink { int i,j; cv::Matx<double,N,N> cross; };
template<int N>
std::vector<cv::Vec<double,N>> solveNormal(const std::vector<cv::Matx<double,N,N>> &diag,
                                           const std::vector<GraphLink<N>> &links,
                                           const std::vector<cv::Vec<double,N>> &rhs,
                                           const std::atomic_bool &stop)
{
    using Mat = cv::Matx<double,N,N>;
    using Field = std::vector<cv::Vec<double,N>>;
    const auto dot = [](const Field &x, const Field &y) {
        double total = 0;
        for (size_t i=0; i<x.size(); ++i) total+=x[i].dot(y[i]);
        return total;
    };
    const size_t n = diag.size();
    std::vector<Mat> inverse(n);
    Field delta(n), r=rhs, d(n), q(n);
    for (size_t i=0; i<n; ++i) {
        bool ok=false;
        inverse[i] = diag[i].inv(cv::DECOMP_CHOLESKY,&ok);
        if (!ok) throw std::runtime_error("Mosaic graph has an unconstrained tile.");
        d[i] = inverse[i]*r[i];
    }
    double rho = dot(r,d);
    const double limit = std::max(1e-20, rho*1e-18);
    for (size_t iter=0; iter<2*N*n+20 && rho>limit; ++iter)
    {
        checkStop(stop);
        for (size_t i=0; i<n; ++i) q[i] = diag[i]*d[i];
        for (const auto &link : links) {
            q[link.i] += link.cross*d[link.j];
            q[link.j] += link.cross.t()*d[link.i];
        }
        const double denom = dot(d,q);
        if (!(denom>0)) throw std::runtime_error("Mosaic normal matrix is singular.");
        const double alpha = rho/denom;
        for (size_t i=0; i<n; ++i) {
            delta[i] += d[i]*alpha;
            r[i] -= q[i]*alpha;
            q[i] = inverse[i]*r[i];
        }
        const double next = dot(r,q);
        for (size_t i=0; i<n; ++i) d[i] = q[i] + d[i]*(next/rho);
        rho = next;
    }
    if (!(rho<=limit)) throw std::runtime_error("Mosaic rigid solver did not converge.");
    return delta;
}


} // namespace ct::mosaic
