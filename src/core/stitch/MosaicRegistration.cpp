#include "core/stitch/MosaicRegistration.h"
#include "core/io/ImageFileIo.h"

#include <QElapsedTimer>
#include <QFileInfo>
#include <QDir>
#include <QJsonArray>
#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <numeric>
#include <opencv2/imgproc.hpp>
#include <stdexcept>
#include <vector>

namespace ct::mosaic
{
namespace
{
using Point = cv::Point2d;
using Vec = cv::Vec3d;
using Mat = cv::Matx33d;
using Cell = std::array<int, 3>; // Z, X90, X0 in spatial order, regardless of snake acquisition
constexpr double minScore = .25;
constexpr double robustScale = 1.3; // Huber transition in pixels
constexpr double maxRotation = 2. * CV_PI / 180.;

void checkStop(const std::atomic_bool &stop)
{
    if (stop.load()) throw std::runtime_error("Mosaic stopped by user.");
}

Point rotate(Point p, double theta)
{
    const double c = std::cos(theta), s = std::sin(theta);
    return {c * p.x - s * p.y, s * p.x + c * p.y};
}

Point xy(const DiskTile &tile) { return {tile.origin[0], tile.origin[1]}; }

double percentile(std::vector<double> values, double fraction = .5)
{
    if (values.empty()) return 0;
    std::sort(values.begin(), values.end());
    const double pos = (values.size() - 1) * fraction;
    const auto j = static_cast<size_t>(pos);
    return values[j] + (values[std::min(j + 1, values.size() - 1)] - values[j]) * (pos - j);
}

struct Match
{
    Point a, b; // coordinates relative to the two local tile centres
    double score;
    int sample;
};

struct Edge
{
    int i, j;
    QString axis;
    std::vector<Match> points;
    QJsonArray sampled;
    int candidates = 0;
    QString rejected;
};

struct Sampling
{
    int half, search, margin;
    double sigmaSmall, sigmaLarge, support;
};

Sampling sampling(int width, double radius)
{
    const double scale = width / 3200.;
    const int half = std::clamp(cvRound(92 * scale), 12, 128);
    const int search = std::clamp(cvRound(30 * scale), 8, 64);
    const double large = std::clamp(8 * scale, 2.4, 10.);
    // Keep the NCC window and search inside the trusted circle, away from the truncation ring.
    return {half, search, cvRound(2.75 * large), std::clamp(1.2 * scale, .65, 1.5), large,
            std::min(width * .441, radius - std::sqrt(2.) * (half + search))};
}

cv::Mat highPass(const cv::Mat &image, cv::Point p, int half, const Sampling &s)
{
    const int k = half + s.margin;
    const cv::Mat region(image(cv::Rect(p.x-k, p.y-k, 2*k, 2*k)));
    cv::Mat low, smooth;
    cv::GaussianBlur(region, smooth, {}, s.sigmaSmall, 0, cv::BORDER_REFLECT_101 | cv::BORDER_ISOLATED);
    cv::GaussianBlur(region, low, {}, s.sigmaLarge, 0, cv::BORDER_REFLECT_101 | cv::BORDER_ISOLATED);
    smooth -= low;
    return smooth(cv::Rect(s.margin, s.margin, 2*half, 2*half));
}

double peakOffset(double a, double b, double c)
{
    const double curvature = a - 2*b + c;
    return curvature < -1e-8 ? std::clamp(.5 * (a-c) / curvature, -.5, .5) : 0.;
}

bool matchPatch(const cv::Mat &a, const cv::Mat &b, Point pa, Point pb,
                const Sampling &s, int sample, Match &match)
{
    const auto integer = [](Point p) {
        return cv::Point(int(std::floor(p.x+.5)), int(std::floor(p.y+.5)));
    };
    const auto ca = integer(pa), cb = integer(pb);
    const double halfWidth = .5 * (a.cols-1);
    const Point center(halfWidth, halfWidth);
    for (const auto &p : {ca, cb})
    {
        const int k = s.half + s.search + s.margin;
        if (p.x < k || p.x > a.cols-k || p.y < k || p.y > a.rows-k ||
            cv::norm(Point(p) - center) > s.support) return false;
    }
    const auto ref = highPass(a, ca, s.half, s);
    const auto area = highPass(b, cb, s.half+s.search, s);
    cv::Scalar mean, dev;
    cv::meanStdDev(ref, mean, dev);
    if (!(dev[0] > 1e-9)) return false; // OpenCV gives a constant template a perfect score.
    cv::Mat scores;
    cv::matchTemplate(area, ref, scores, cv::TM_CCOEFF_NORMED);
    cv::Point peak;
    double best = 0;
    cv::minMaxLoc(scores, nullptr, &best, nullptr, &peak);
    const int x = peak.x, y = peak.y;
    if (!(best >= minScore) || x == 0 || y == 0 || x+1 == scores.cols || y+1 == scores.rows)
        return false;
    const double dx = peakOffset(scores.at<float>(y,x-1), best, scores.at<float>(y,x+1));
    const double dy = peakOffset(scores.at<float>(y-1,x), best, scores.at<float>(y+1,x));
    // Repeated textures can yield several indistinguishable peaks.
    scores(cv::Rect(x-1,y-1,3,3)).setTo(-1);
    double second = 0;
    cv::minMaxLoc(scores, nullptr, &second);
    if (second > best - .003) return false;
    match = {Point(ca)-center, Point(cb)-center+Point(x+dx-s.search,y+dy-s.search), best, sample};
    return true;
}

cv::Mat readPlane(const DiskTile &tile, int k, int w)
{
    const auto image = readImageFile(tile.files[k]);
    if (image.type()!=CV_32FC1 || image.size()!=cv::Size(w,w) || !cv::checkRange(image))
        throw std::runtime_error(("Invalid float32 registration slice: " + tile.files[k]).toStdString());
    return image;
}

void sampleEdge(Edge &edge, const DiskTile &a, const DiskTile &b, int w, const Sampling &s,
                const std::atomic_bool &stop)
{
    const Point delta = xy(b)-xy(a);
    const double start = std::max(a.origin[2], b.origin[2]);
    const double end = std::min(a.origin[2]+a.files.size()-1, b.origin[2]+b.files.size()-1);
    if (end < start || cv::norm(delta) >= 2*s.support) {
        edge.rejected = "insufficient overlap";
        return;
    }
    const bool acrossZ = edge.axis == "Z";
    const bool horizontal = std::abs(delta.x) >= std::abs(delta.y);
    const Point center((w-1)*.5, (w-1)*.5);
    // Read a pair at a time. Never load the projection stack or the full CT volume.
    int lastA = -1, lastB = -1;
    for (double fraction : {.1,.3,.7,.9})
    {
        checkStop(stop);
        const double z = start + fraction*(end-start);
        const int ia = int(std::round(z-a.origin[2])), ib = int(std::round(z-b.origin[2]));
        if (ia == lastA && ib == lastB) continue;
        lastA = ia; lastB = ib;
        const auto A = readPlane(a,ia,w);
        const auto B = readPlane(b,ib,w);
        edge.sampled.append(QJsonArray{ia,ib});
        const int sample = int(edge.sampled.size());
        for (int k = acrossZ ? -2 : -4; k <= (acrossZ ? 2 : 4); ++k)
        {
            checkStop(stop);
            for (int j = acrossZ ? -2 : -1; j <= (acrossZ ? 2 : 1); ++j)
            {
                const double cross = j*w*(acrossZ ? .125 : .05625);
                const double along = k*w*(acrossZ ? .125 : .0625);
                const Point local = center + (horizontal ? Point(cross,along) : Point(along,cross));
                Match match;
                if (matchPatch(A,B,local+delta*.5,local-delta*.5,s,sample,match))
                    edge.points.push_back(match);
            }
        }
    }
    edge.candidates = int(edge.points.size());
}

// Reject isolated and ambiguous NCC peaks before they can move an entire row.
// Test deterministic, well-separated point pairs instead of random sampling.
void filterEdge(Edge &edge, int width)
{
    if (!edge.rejected.isEmpty()) return;
    const auto &points = edge.points;
    const double minSpan = width * .10;
    const double tolerance = std::clamp(width * .00125, 1.25, 4.);
    std::vector<Match> best;
    double quality = 0;
    for (size_t i=0; i<points.size(); ++i)
        for (size_t j=i+1; j<points.size(); ++j)
        {
            const auto a = points[i].a-points[j].a, b = points[i].b-points[j].b;
            const double span = cv::norm(a);
            if (span < minSpan || std::abs(span-cv::norm(b)) > tolerance) continue;
            const double angle = std::atan2(b.cross(a), b.dot(a));
            if (std::abs(angle) > maxRotation) continue;
            const Point offset = points[i].a-rotate(points[i].b, angle);
            std::vector<Match> inliers;
            double total = 0;
            for (const auto &p : points)
            {
                const double error = cv::norm(p.a-rotate(p.b,angle)-offset);
                if (error > tolerance) continue;
                inliers.push_back(p);
                total += p.score * (1 - .5 * error / tolerance);
            }
            if (total > quality) {
                quality = total;
                best = std::move(inliers);
            }
        }
    const auto samples = int(edge.sampled.size());
    std::array<bool,5> used{};
    for (const auto &p : best) used[p.sample] = true;
    if (best.size() < 6 || best.size()*2 < points.size() ||
        std::count(used.begin(),used.end(),true) < std::min(2,samples))
    {
        edge.rejected = "insufficient consistent matches";
        edge.points.clear();
        return;
    }
    edge.points = std::move(best);
}

// One 3x3 block per tile and per measured neighbour. Rotations are optimized
// in units of displacement at the detector radius for numerical conditioning.
struct Link { int i, j; Mat cross; };
using Field = std::vector<Vec>;

double dot(const Field &x, const Field &y)
{
    double total = 0;
    for (size_t i=0; i<x.size(); ++i) total += x[i].dot(y[i]);
    return total;
}

Field solveNormal(const std::vector<Mat> &diag, const std::vector<Link> &links,
                  const Field &rhs, const std::atomic_bool &stop)
{
    const size_t n = diag.size();
    std::vector<Mat> inverse(n);
    Field delta(n), r=rhs, d(n), q(n);
    for (size_t i=0; i<n; ++i) {
        inverse[i] = diag[i].inv(cv::DECOMP_CHOLESKY);
        d[i] = inverse[i]*r[i];
    }
    double rho = dot(r,d);
    const double limit = std::max(1e-20, rho*1e-18);
    for (size_t iter=0; iter<6*n+20 && rho>limit; ++iter)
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

using PoseList = QVector<Correction>;
using Jacobian = cv::Matx<double,2,3>;
Jacobian jacobian(Point p, double scale)
{
    return {1.,0.,-p.y/scale, 0.,1.,p.x/scale};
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

double errorAt(const Match &m, const Point &delta, const Correction &a, const Correction &b)
{
    return cv::norm(delta + a.translation - b.translation + rotate(m.a,a.radians) - rotate(m.b,b.radians));
}

void optimize(const QVector<DiskTile> &tiles, const std::vector<Edge> &edges, int width,
              PoseList &pose, Components &components, const std::atomic_bool &stop)
{
    const int n = int(tiles.size());
    const double scale = .5*width;
    components = Components(n);
    for (const auto &edge : edges)
        if (edge.rejected.isEmpty()) components.join(edge.i,edge.j);
    pose.fill(Correction{},n);
    for (int iteration=0; iteration<20; ++iteration)
    {
        checkStop(stop);
        Field rhs(n);
        std::vector<Mat> diag(n, Mat::eye()*1e-10);
        std::vector<Link> links;
        for (const auto &e : edges)
        {
            if (!e.rejected.isEmpty()) continue;
            const int i=e.i, j=e.j;
            const bool fixedA = components.find(i)==i, fixedB = components.find(j)==j;
            const Point delta = xy(tiles[i])-xy(tiles[j])+pose[i].translation-pose[j].translation;
            Mat cross = Mat::zeros();
            for (const auto &m : e.points)
            {
                const auto a = rotate(m.a,pose[i].radians), b = rotate(m.b,pose[j].radians);
                const auto error = delta+a-b;
                const double weight = m.score*std::min(1.,robustScale/std::max(1e-9,cv::norm(error)));
                const cv::Vec2d residual(error.x,error.y);
                const auto A=jacobian(a,scale), B=jacobian(b,scale);
                if (!fixedA) {
                    diag[i] += (A.t()*A)*weight;
                    rhs[i] -= (A.t()*residual)*weight;
                }
                if (!fixedB) {
                    diag[j] += (B.t()*B)*weight;
                    rhs[j] += (B.t()*residual)*weight;
                }
                if (!fixedA && !fixedB) cross -= (A.t()*B)*weight;
            }
            if (!fixedA && !fixedB) links.push_back({i,j,cross});
        }
        const auto step = solveNormal(diag,links,rhs,stop);
        double maxStep = 0;
        for (int i=0; i<n; ++i) {
            if (!std::isfinite(cv::norm(step[i]))) throw std::runtime_error("Non-finite Mosaic pose update.");
            pose[i].translation += Point(step[i][0],step[i][1]);
            pose[i].radians += step[i][2]/scale;
            maxStep = std::max(maxStep,cv::norm(step[i]));
        }
        if (maxStep < 1e-5) return;
    }
    throw std::runtime_error("Mosaic registration failed to stabilize. Check overlaps and motion.");
}

std::vector<double> errors(const Edge &e, const QVector<DiskTile> &tiles, const PoseList &pose)
{
    const Point delta = xy(tiles[e.i])-xy(tiles[e.j]);
    std::vector<double> result;
    for (const auto &p : e.points)
        result.push_back(errorAt(p,delta,pose[e.i],pose[e.j]));
    return result;
}
} // namespace

Registration registerTiles(const QVector<DiskTile> &input, int width, double radius,
                           const std::atomic_bool &stop, const MosaicLog &log)
{
    checkStop(stop);
    QElapsedTimer timer; timer.start();
    const int n = int(input.size());
    Registration result;
    result.corrections.resize(n);
    result.report = {{"METHOD","motor-seeded-rigid-xy"}, {"Z_MODE","measured"},
                     {"MIN_NCC",minScore}, {"HUBER_PX",robustScale}};
    if (n==1 || width<128) {
        result.report["STATUS"] = "not-applicable";
        if (n>1) result.warning = "Image too small for reliable patch matching. Using motor positions.";
        return result;
    }
    // Stable spatial ordering also fixes the gauge of each connected component.
    std::map<Cell,int> ordered;
    for (int i=0; i<n; ++i) ordered[{input[i].iz,input[i].iy,input[i].ix}]=i;
    QVector<DiskTile> tiles;
    std::map<Cell,int> index;
    std::vector<int> original;
    for (auto [key,i] : ordered) {
        index[key]=int(tiles.size());
        tiles.push_back(input[i]);
        original.push_back(i);
    }
    const auto name = [&](int i){return QFileInfo(tiles[i].directory).dir().dirName();};
    const auto cfg = sampling(width,radius);
    result.report["SEARCH_PX"] = cfg.search;
    result.report["PATCH_WIDTH_PX"] = 2*cfg.half;
    result.report["MAX_ROTATION_DEG"] = maxRotation*180./CV_PI;
    std::vector<Edge> edges;
    for (auto [cell,i] : index) {
        for (int axis : {2,1,0}) {
            auto next = cell; ++next[axis];
            auto neighbor = index.find(next);
            if (neighbor==index.end()) continue;
            Edge e{};
            e.i=i; e.j=neighbor->second;
            e.axis=axis==2 ? "X0" : axis==1 ? "X90" : "Z";
            edges.push_back(std::move(e));
        }
    }
    int done = 0;
    log(QString("Mosaic rigid XY registration: %1 tiles, %2 adjacent pairs.").arg(n).arg(edges.size()));
    for (auto &e : edges)
    {
        checkStop(stop);
        sampleEdge(e,tiles[e.i],tiles[e.j],width,cfg,stop);
        filterEdge(e,width);
        ++done;
        if (edges.size()<=10 || done%10==0 || done==int(edges.size()))
            log(QString("Mosaic matching %1/%2: %3 - %4, %5 accepted patches.")
                    .arg(done).arg(edges.size()).arg(name(e.i),name(e.j)).arg(e.points.size()));
    }

    Components components(n);
    PoseList pose;
    const PoseList initial(n);
    // If a bad loop pulls good edges apart, discard the most inconsistent
    // edge and refit. A weak edge can still be constrained via other neighbours.
    for (int pass=0; ; ++pass)
    {
        optimize(tiles,edges,width,pose,components,stop);
        Edge *bad = nullptr;
        double worst = 4.;
        for (auto &e : edges) {
            if (!e.rejected.isEmpty()) continue;
            const auto residual = percentile(errors(e,tiles,pose));
            if (residual>worst) { worst=residual; bad=&e; }
        }
        if (!bad) break;
        if (pass>=7) throw std::runtime_error("Inconsistent Mosaic loop closures. Check overlap and motor calibration.");
        bad->rejected="inconsistent global residual";
    }

    QJsonArray anchors, reportEdges;
    int used = 0;
    for (int i=0; i<n; ++i)
    {
        if (components.find(i)==i) anchors.append(name(i));
        if (std::abs(pose[i].radians)>maxRotation ||
            cv::norm(pose[i].translation) > std::max(3.*cfg.search, .08*width))
            throw std::runtime_error(("Implausible rigid correction in " + name(i) + ". Check motor positions and overlap.").toStdString());
        result.corrections[original[i]] = pose[i];
    }
    for (const auto &e : edges)
    {
        QJsonObject info{{"A",name(e.i)},{"B",name(e.j)},{"AXIS",e.axis},
                         {"SLICE_PAIRS_ZERO_BASED",e.sampled},{"CANDIDATES",e.candidates},
                         {"INLIERS",int(e.points.size())},{"ACCEPTED",e.rejected.isEmpty()}};
        if (e.rejected.isEmpty()) {
            ++used;
            std::vector<double> scores;
            for (const auto &p : e.points) scores.push_back(p.score);
            info["MEDIAN_NCC"]=percentile(scores);
            const auto residuals=errors(e,tiles,pose);
            info["MOTOR_MEDIAN_PX"]=percentile(errors(e,tiles,initial));
            info["RESIDUAL_MEDIAN_PX"]=percentile(residuals);
            info["RESIDUAL_P90_PX"]=percentile(residuals,.9);
        }
        else info["REASON"]=e.rejected;
        reportEdges.append(info);
    }
    result.report["ANCHORS"]=anchors;
    result.report["EDGES"]=reportEdges;
    result.report["ACCEPTED_PAIRS"]=used;
    result.report["SECONDS"]=timer.elapsed()/1000.;
    result.report["STATUS"]=used==0 ? "motor-only" : (anchors.size()>1 || used<int(edges.size())) ? "partial" : "registered";
    if (used==0)
        result.warning = "No reliable image matches. Using measured motor positions only. Check seams.";
    else if (anchors.size()>1)
        result.warning = QString("Only %1/%2 pairs matched. %3 groups use separate motor anchors. Check seams between groups.")
                             .arg(used).arg(edges.size()).arg(anchors.size());
    else if (used<int(edges.size()))
        result.warning = QString("Only %1/%2 pairs matched. Indirectly aligned seams need inspection.").arg(used).arg(edges.size());
    log(QString("Mosaic rigid fit: %1/%2 pairs, %3 anchor(s), %4 s.")
        .arg(used).arg(edges.size()).arg(anchors.size()).arg(timer.elapsed()/1000.,0,'f',2));
    return result;
}
} // namespace ct::mosaic
