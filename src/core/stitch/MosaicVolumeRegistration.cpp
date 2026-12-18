#include "core/stitch/MosaicVolumeMatch.h"
#include "core/stitch/MosaicPairs.h"

#include <QDir>
#include <QElapsedTimer>
#include <QFileInfo>
#include <map>

namespace ct::mosaic
{
namespace
{
using namespace volume;
using Cell=std::array<int,3>;
using Edges=std::vector<Edge>;
using Tiles=QVector<DiskTile>;
constexpr double huber=1.3;

// A common 7-column Jacobian. Unused columns are explicitly fixed at zero.
// Rotation increments and log scale are conditioned in detector-edge pixels.
enum Model { Axial, Rigid, Similarity, Detector };
using Param=cv::Vec<double,7>;
using Block=cv::Matx<double,7,7>;
using Jacobian=cv::Matx<double,3,7>;
struct Pose
{
    Vec t{};
    Mat R=Mat::eye();
    double scale=1.;
    Vec linear(Vec p) const { return (R*p)*scale; }
};
using Poses=std::vector<Pose>;

struct Fit
{
    Poses poses;
    GeometryCorrection geometry;

    Vec sample(int i, Vec local) const { return poses[i].linear(geometry.apply(local)); }
};

QString modelName(Model m)
{
    if (m==Axial) return "axial";
    if (m==Rigid) return "rigid-3d";
    if (m==Detector) return "detector-geometry";
    return "similarity-3d";
}

Mat exponential(Vec v)
{
    const double angle=cv::norm(v);
    if (angle<1.e-14) return Mat::eye();
    const Vec a=v/angle;
    Mat K(0.,-a[2],a[1],a[2],0.,-a[0],-a[1],a[0],0.);
    return Mat::eye()+K*std::sin(angle)+(K*K)*(1.-std::cos(angle));
}

Jacobian derivatives(Vec p,Model model,double radius)
{
    const auto v=p/radius;
    const bool tilt=model!=Axial, zoom=model==Similarity;
    return Jacobian{1.,0.,0., 0.,tilt?v[2]:0.,-v[1],zoom?v[0]:0.,
                    0.,1.,0., tilt?-v[2]:0.,0.,v[0],zoom?v[1]:0.,
                    0.,0.,1., tilt?v[1]:0.,tilt?-v[0]:0.,0.,zoom?v[2]:0.};
}

Vec offset(const Edge &e,const Tiles &tiles,const Poses &poses)
{
    return tiles[e.i].origin-tiles[e.j].origin+poses[e.i].t-poses[e.j].t;
}

Fit solve(const Tiles &tiles, const Edges &edges, int width, Model model, Components &components,
          const std::atomic_bool &stop, int holdout = -1)
{
    const int n=int(tiles.size());
    const double radius=.5*width;
    const bool detector = model == Detector;
    Fit fit;
    fit.poses.resize(n);
    fit.geometry.xyRadius = radius;
    fit.geometry.zRadius = .5 * tiles.front().files.size();
    auto &poses = fit.poses;
    for (int iter=0;iter<40;++iter) {
        checkStop(stop);
        const int size = n + int(detector);
        std::vector<Block> normal(size, Block::eye()*1.e-8);
        std::vector<GraphLink<7>> links;
        std::vector<Param> rhs(size);
        std::vector<Block> geometryLinks(detector ? n : 0, Block::zeros());
        for (const auto &e : edges) {
            if (!e.rejected.isEmpty()) continue;
            const int i=e.i, j=e.j;
            const bool freeA=components.find(i)!=i, freeB=components.find(j)!=j;
            Block cross=Block::zeros();
            const auto delta=offset(e,tiles,poses);
            for (const auto &pt : e.points) {
                if (pt.sample == holdout) continue;
                const auto a = fit.sample(i, pt.a), b = fit.sample(j, pt.b);
                const Vec error=delta+a-b;
                const double weight=pt.score*std::min(1.,huber/std::max(1.e-9,cv::norm(error)));
                const auto A=derivatives(a,model,radius),B=derivatives(b,model,radius);
                if (freeA) {
                    normal[i]+=(A.t()*A)*weight;
                    rhs[i]-=(A.t()*error)*weight;
                }
                if (freeB) {
                    normal[j]+=(B.t()*B)*weight;
                    rhs[j]+=(B.t()*error)*weight;
                }
                if (freeA && freeB) cross-=(A.t()*B)*weight;
                if (detector) {
                    const auto basis = poses[i].R * fit.geometry.jacobian(pt.a)
                        - poses[j].R * fit.geometry.jacobian(pt.b);
                    Jacobian G = Jacobian::zeros();
                    for (int row = 0; row < 3; ++row)
                        for (int col = 0; col < 6; ++col)
                            G(row, col) = basis(row, col);
                    normal[n] += (G.t() * G) * weight;
                    rhs[n] -= (G.t() * error) * weight;
                    if (freeA) geometryLinks[i] += (A.t() * G) * weight;
                    if (freeB) geometryLinks[j] -= (B.t() * G) * weight;
                }
            }
            if (freeA && freeB) links.push_back({i,j,cross});
        }
        // Weak mechanical prior limits drift down a long chain. Each linked
        // component has one exact anchor at its first spatial grid position.
        for (int i=0;i<n;++i) {
            if (components.find(i)==i) continue;
            const auto &p=poses[i];
            const auto &r=p.R;
            const Param estimate(p.t[0],p.t[1],p.t[2],
                radius*.5*(r(2,1)-r(1,2)),radius*.5*(r(0,2)-r(2,0)),
                radius*.5*(r(1,0)-r(0,1)),radius*std::log(p.scale));
            for (int k=0;k<7;++k) {
                const double strength=k<3 ? .0002 : k==6 ? .1 : .005;
                normal[i](k,k)+=strength;
                rhs[i][k]-=strength*estimate[k];
            }
        }
        if (detector) {
            for (int i = 0; i < n; ++i)
                if (components.find(i) != i)
                    links.push_back({i, n, geometryLinks[i]});
            for (int k = 0; k < 6; ++k) {
                constexpr double strength = .05;
                normal[n](k, k) += strength;
                rhs[n][k] -= strength * fit.geometry.coefficients[k];
            }
        }
        const auto steps=solveNormal(normal,links,rhs,stop);
        double maximum=0;
        for (int i=0;i<n;++i) {
            const auto &x=steps[i];
            if (!std::isfinite(cv::norm(x))) throw std::runtime_error("Mosaic volume pose is not finite.");
            auto &p=poses[i];
            p.t+=Vec(x[0],x[1],x[2]);
            p.R=exponential(Vec(x[3],x[4],x[5])/radius)*p.R;
            if (model==Similarity) p.scale*=std::exp(x[6]/radius);
            maximum=std::max(maximum,cv::norm(x));
        }
        if (detector) {
            const auto &step = steps[n];
            if (!std::isfinite(cv::norm(step)))
                throw std::runtime_error("Mosaic detector correction is not finite.");
            for (int k = 0; k < 6; ++k) fit.geometry.coefficients[k] += step[k];
            maximum = std::max(maximum, cv::norm(step));
        }
        if (maximum < 1.e-5) return fit;
    }
    throw std::runtime_error("3D Mosaic registration did not converge. Inspect overlap and motion.");
}

enum class Direction { Volume, XY, Z };

double distance(Vec residual, Direction direction)
{
    if (direction == Direction::Z) return std::abs(residual[2]);
    if (direction == Direction::XY) return std::hypot(residual[0], residual[1]);
    return cv::norm(residual);
}

std::vector<double> errors(const Edge &e, const Tiles &tiles, const Fit &fit,
                           Direction direction = Direction::Volume)
{
    const Vec delta = offset(e, tiles, fit.poses);
    std::vector<double> out;
    for (const auto &m : e.points) {
        const Vec v = delta + fit.sample(e.i, m.a) - fit.sample(e.j, m.b);
        out.push_back(distance(v, direction));
    }
    return out;
}

struct Score
{
    int n=0;
    double median=0, p90=0;
    QJsonObject toJson() const
    {
        return {{"COUNT",n},{"MEDIAN_PX",median},{"P90_PX",p90}};
    }
};

Score summarize(const std::vector<double> &distances)
{
    return {int(distances.size()), percentile(distances), percentile(distances, .90)};
}

struct Validation
{
    std::array<Score, 5> folds;
    Score overall, axial, heightSeams;
    bool plausible = false;

    QJsonObject toJson() const
    {
        auto result = overall.toJson();
        QJsonArray byHeight;
        for (const auto &fold : folds) byHeight.append(fold.toJson());
        result["FOLDS"] = byHeight;
        result["AXIAL"] = axial.toJson();
        result["HEIGHT_SEAMS"] = heightSeams.toJson();
        result["PLAUSIBLE"] = plausible;
        return result;
    }
};

bool plausible(const Fit &fit, int width)
{
    if (!fit.geometry.plausible()) return false;
    for (const auto &p : fit.poses)
        if (!std::isfinite(cv::norm(p.t)) || !std::isfinite(p.scale) ||
            cv::norm(p.t)>std::max(30.,.08*width) || std::abs(p.scale-1.)>.008 ||
            cv::trace(p.R)<1+2*std::cos(2.*CV_PI/180.) || p.R(2,2)<std::cos(.5*CV_PI/180.))
            return false;
    return true;
}

Validation validate(const Tiles &tiles, const Edges &edges, int width, Model model,
                    Components &components, const std::atomic_bool &stop)
{
    Validation result;
    std::vector<double> all, z, heightSeams;
    result.plausible = true;
    for (int fold = 0; fold < int(result.folds.size()); ++fold) {
        const auto fit = solve(tiles, edges, width, model, components, stop, fold);
        result.plausible = result.plausible && plausible(fit, width);
        std::vector<double> current;
        for (const auto &edge : edges) {
            if (!edge.rejected.isEmpty()) continue;
            const auto displacement = offset(edge, tiles, fit.poses);
            for (const auto &tie : edge.points) {
                if (tie.sample != fold) continue;
                const auto residual = displacement + fit.sample(edge.i, tie.a) - fit.sample(edge.j, tie.b);
                const double norm = cv::norm(residual);
                current.push_back(norm);
                z.push_back(std::abs(residual[2]));
                if (edge.axis == "Z") heightSeams.push_back(norm);
            }
        }
        result.folds[fold] = summarize(current);
        all.insert(all.end(), current.begin(), current.end());
    }
    result.overall = summarize(all);
    result.axial = summarize(z);
    result.heightSeams = summarize(heightSeams);
    return result;
}

bool improves(const Validation &candidate, const Validation &reference, Model model)
{
    if (!candidate.plausible || candidate.overall.n < 24) return false;
    const bool detector = model == Detector;
    if (candidate.overall.median >= (detector ? .8 : .95) * reference.overall.median ||
        candidate.overall.p90 > 1.03 * reference.overall.p90 ||
        candidate.axial.p90 > reference.axial.p90 * (detector ? 1.10 : 1.03) + .02)
        return false;
    if (candidate.heightSeams.n && candidate.heightSeams.p90 > 1.05 * reference.heightSeams.p90)
        return false;
    // A correction must generalize beyond the middle of the stack.
    int supported = 0;
    for (size_t i = 0; i < candidate.folds.size(); ++i) {
        const auto &fold = candidate.folds[i];
        if (fold.n < 8) continue;
        if (fold.median > 1.10 * reference.folds[i].median + .005) return false;
        ++supported;
    }
    return supported >= 3;
}

Model choose(const Tiles &tiles, const Edges &edges, int width, const QString &mode,
             Components &components, const std::atomic_bool &stop, QJsonObject &report)
{
    if (mode=="axial") return Axial;
    if (mode=="rigid-3d") return Rigid;
    if (mode=="similarity-3d") return Similarity;
    if (mode=="detector-geometry") return Detector;
    // Leave each sampled height out in turn so a flexible model has to
    // improve structure at heights that did not enter the fit.
    for (const auto &e : edges) if (e.rejected.isEmpty()) {
        std::array<bool,5> heights{};
        int train=0, test=0;
        for (const auto &p : e.points) {
            heights[p.sample]=true;
            (p.sample%2?test:train)++;
        }
        if (std::count(heights.begin(),heights.end(),true)<3 || train<6 || test<3) {
            report["SELECTION"]="axial: limited independent heights";
            return Axial;
        }
    }
    const auto axial = validate(tiles, edges, width, Axial, components, stop);
    QJsonObject validation{{"AXIAL", axial.toJson()}};
    auto selected = Axial;
    auto reference = axial;
    bool connected = true;
    for (int i = 0; i < tiles.size(); ++i) connected = connected && components.find(i) == 0;
    for (auto model : {Rigid, Similarity, Detector}) {
        if (model == Detector && (!connected || axial.heightSeams.n < 24)) continue;
        const auto name = model == Rigid ? "RIGID_3D" :
            model == Similarity ? "SIMILARITY_3D" : "DETECTOR_GEOMETRY";
        try {
            const auto candidate = validate(tiles, edges, width, model, components, stop);
            validation[name] = candidate.toJson();
            if (improves(candidate, reference, model)) {
                selected = model;
                reference = candidate;
            }
        } catch (const std::runtime_error &e) {
            checkStop(stop);
            validation[name] = QJsonObject{{"ERROR", QString::fromUtf8(e.what())}};
        }
    }
    report["VALIDATION"] = validation;
    report["SELECTION"] = selected == Axial ? "axial: no reliable improvement at withheld heights" :
        modelName(selected) + ": improved at withheld heights";
    return selected;
}

QString label(const DiskTile &t) {return QFileInfo(t.directory).dir().dirName();}
} // namespace

Registration registerVolumes(const QVector<DiskTile> &input,int width,double radius,const QString &mode,
                             const std::atomic_bool &stop,const MosaicLog &log,const Matching &opts)
{
    checkStop(stop);
    const int n=int(input.size());
    if (n<2 || width<128) return registerTiles(input,width,radius,stop,log,opts);
    QElapsedTimer timer;
    timer.start();
    std::map<Cell,int> order,index;
    for (int k=0;k<n;++k) order[{input[k].iz,input[k].iy,input[k].ix}]=k;
    if (int(order.size())!=n) throw std::runtime_error("Duplicate volume indices.");
    Tiles tiles;
    std::vector<int> original;
    for (const auto &[key,k] : order) {
        index[key]=int(tiles.size());
        tiles.push_back(input[k]);
        original.push_back(k);
    }
    Edges edges;
    for (const auto &[key,i] : index)
        for (int a : {2,1,0}) {
            auto neighbour=key;
            ++neighbour[a];
            auto it=index.find(neighbour);
            if (it==index.end()) continue;
            Edge e;
            e.i=i; e.j=it->second;
            e.axis=a==2?"X0":a==1?"X90":"Z";
            edges.push_back(std::move(e));
        }
    log(QString("Mosaic 3D registration: %1 tiles, %2 neighbours.").arg(n).arg(edges.size()));
    const auto stats=matchPairs(tiles,edges,opts,radius,true,stop,[&](Edge &e,const DiskTile &a,const DiskTile &b) {
        volume::match(e,a,b,width,radius,stop,opts);
    },[&](const Edge &e,int done) {
        if (edges.size()<=20 || done%10==0 || done==int(edges.size()) || !e.rejected.isEmpty())
            log(QString("Mosaic 3D matching %1/%2: %3 - %4, %5 accepted patches. %6")
                .arg(done).arg(edges.size()).arg(label(tiles[e.i]),label(tiles[e.j]))
                .arg(e.points.size()).arg(e.rejected));
    });
    checkStop(stop);
    Registration result;
    result.volumetric=true;
    result.corrections.resize(n);
    auto &r=result.report;
    r={{"METHOD","motor-seeded-volume-ncc"},{"MIN_NCC",volume::minNcc},{"HUBER_PX",huber},
       {"REQUESTED_MODEL",mode},{"MAX_TILT_DEG",.5},{"MAX_ROTATION_DEG",2.}};
    for (const auto &key:stats.keys()) r[key]=stats.value(key);
    r["NCC_SEARCH"]="full";
    if (opts.prepareOnly) return result;
    Components components(n);
    Fit fit;
    Model selected=Axial;
    for (int pass=0;;++pass) {
        components=Components(n);
        for (const auto &e : edges) if (e.rejected.isEmpty()) components.join(e.i,e.j);
        selected=choose(tiles,edges,width,mode,components,stop,r);
        try {
            fit = solve(tiles, edges, width, selected, components, stop);
            if (!plausible(fit, width))
                throw std::runtime_error("3D correction exceeds safe bounds. Check pixel size, overlap and slice order.");
        } catch (const std::runtime_error &error) {
            checkStop(stop);
            if (mode != "auto" || selected == Axial) throw;
            r["SELECTION"] = QString("axial: full %1 fit rejected. %2")
                .arg(modelName(selected), QString::fromUtf8(error.what()));
            selected = Axial;
            fit = solve(tiles, edges, width, selected, components, stop);
        }
        Edge *bad=nullptr;
        double limit=std::clamp(.0015*width,2.,5.);
        for (auto &e : edges) {
            if (!e.rejected.isEmpty()) continue;
            const double residual=percentile(errors(e,tiles,fit));
            if (residual>limit) {limit=residual; bad=&e;}
        }
        if (!bad) break;
        if (pass>=7) throw std::runtime_error("Mosaic 3D loop constraints are inconsistent.");
        bad->rejected="inconsistent 3D loop";
    }
    if (!plausible(fit,width))
        throw std::runtime_error("3D correction exceeds safe bounds. Check pixel size, overlap and slice order.");
    result.geometry = fit.geometry;
    int used=0,acrossZ=0;
    QJsonArray anchors,details;
    for (int i=0;i<n;++i) {
        if (components.find(i)==i) anchors.append(label(tiles[i]));
        const auto &pose=fit.poses[i];
        auto &c=result.corrections[original[i]];
        c.translation={pose.t[0],pose.t[1]};
        c.zShift=pose.t[2];
        c.radians=std::atan2(pose.R(1,0),pose.R(0,0));
        c.linear=pose.R*pose.scale;
    }
    const Fit initial{Poses(n), {}};
    double worst=0;
    for (const auto &e : edges) {
        QJsonObject info{{"A",label(tiles[e.i])},{"B",label(tiles[e.j])},{"AXIS",e.axis},
                         {"SLICE_PAIRS_ZERO_BASED",e.planes},{"CANDIDATES",e.candidates},
                         {"ACCEPTED",e.rejected.isEmpty()},{"INLIERS",int(e.points.size())}};
        if (!e.rejected.isEmpty()) info["REASON"]=e.rejected;
        else {
            ++used;
            if (e.axis=="Z") ++acrossZ;
            std::vector<Registration::CheckPoint> check;
            for (const auto &p:e.points)
                check.push_back({original[e.i],original[e.j],p.sample,p.a,p.b});
            result.checks.push_back(std::move(check));
            std::vector<double> scores;
            for (const auto &p : e.points) scores.push_back(p.score);
            const auto residuals=errors(e,tiles,fit);
            info["MEDIAN_NCC"]=percentile(scores);
            info["MOTOR_MEDIAN_PX"]=percentile(errors(e,tiles,initial));
            info["MOTOR_Z_MEDIAN_PX"]=percentile(errors(e, tiles, initial, Direction::Z));
            info["RESIDUAL_MEDIAN_PX"]=percentile(residuals);
            info["RESIDUAL_XY_MEDIAN_PX"]=percentile(errors(e, tiles, fit, Direction::XY));
            const auto zResiduals = errors(e, tiles, fit, Direction::Z);
            info["RESIDUAL_Z_MEDIAN_PX"]=percentile(zResiduals);
            info["RESIDUAL_Z_P90_PX"]=percentile(zResiduals, .9);
            info["RESIDUAL_P90_PX"]=percentile(residuals,.9);
            worst=std::max(worst,percentile(residuals,.9));
        }
        details.append(info);
    }
    r["STATUS"]=!used?"motor-only":(anchors.size()>1 || used<int(edges.size()))?"partial":"registered";
    r["Z_MODE"] = acrossZ ? "refined" : used ? "within-height-only" : "measured";
    r["MODEL"]=modelName(selected);
    r["EDGES"]=details;
    r["ACCEPTED_PAIRS"]=used;
    r["ACCEPTED_Z_PAIRS"]=acrossZ;
    r["ANCHORS"]=anchors;
    r["SECONDS"]=timer.elapsed()/1000.;
    if (!used) result.warning="No reliable 3D matches. Using measured positions only. Check seams.";
    else if (anchors.size()>1 || used<int(edges.size()))
        result.warning=QString("Only %1/%2 volume pairs matched. %3 independent groups. Inspect missing seams.")
            .arg(used).arg(edges.size()).arg(anchors.size());
    if (worst>3.)
        result.warning+=QString(" High residual on at least one seam (P90 %1 px).").arg(worst,0,'f',2);
    log(QString("Mosaic %1 fit: %2/%3 edges, %4 Z neighbours, %5 s.")
        .arg(modelName(selected)).arg(used).arg(edges.size()).arg(acrossZ).arg(timer.elapsed()/1000.,0,'f',2));
    return result;
}
} // namespace ct::mosaic
