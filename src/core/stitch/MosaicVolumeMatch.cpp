#include "core/stitch/MosaicVolumeMatch.h"

#include <array>
#include <opencv2/imgproc.hpp>

namespace ct::mosaic::volume
{
namespace
{
struct Window
{
    int half, search, searchZ, stride, margin;
    double sigmaSmall, sigmaLarge, support;
};

struct Patch
{
    cv::Point a, b;
    std::array<cv::Mat,3> ref;
    std::vector<cv::Mat> target;
    Tie tie{};
};

cv::Mat bandpass(const cv::Mat &area, int half, const Window &w)
{
    cv::Mat a,b;
    const int border=cv::BORDER_REFLECT_101|cv::BORDER_ISOLATED;
    cv::GaussianBlur(area,a,{},w.sigmaSmall,0,border);
    cv::GaussianBlur(area,b,{},w.sigmaLarge,0,border);
    a-=b;
    return a(cv::Rect(w.margin,w.margin,half*2,half*2));
}

double peak(float a, float b, float c)
{
    const double curvature=double(a)-2.*b+c;
    return curvature< -1.e-7 ? std::clamp(.5*(a-c)/curvature,-.5,.5) : 0.;
}

// Pool NCC at the same displacement in three distinct slices. This keeps
// through-plane structure in the score while tolerating per-slice DC shifts.
void locate(Patch &p, const Window &w, Vec center, int za, int zb, int sample,
            const std::atomic_bool &stop)
{
    for (const auto &a : p.ref) {
        cv::Scalar mean,sd;
        cv::meanStdDev(a,mean,sd);
        if (!(sd[0]>1.e-9)) return;
    }
    const int count=2*w.searchZ+1;
    std::vector<cv::Mat> surfaces(count);
    cv::Point best;
    int z=0;
    double maximum=-1.;
    for (int k=0;k<count;++k) {
        if (stop.load()) return;
        auto &s=surfaces[k];
        for (int j=0;j<3;++j) {
            cv::Mat score;
            cv::matchTemplate(p.target[k+j*w.stride],p.ref[j],score,cv::TM_CCOEFF_NORMED);
            if (j==0) s=score;
            else s+=score;
        }
        s*=1./3.;
        cv::Point pt;
        double high;
        cv::minMaxLoc(s,nullptr,&high,nullptr,&pt);
        if (high>maximum) { maximum=high; z=k; best=pt; }
    }
    const int x=best.x,y=best.y;
    if (maximum<minNcc || z==0 || z==count-1 || x==0 || y==0 ||
        x==w.search*2 || y==w.search*2) return;
    const auto val=[&](int zz,int yy,int xx){return surfaces[zz].at<float>(yy,xx);};
    const double fx=peak(val(z,y,x-1),val(z,y,x),val(z,y,x+1));
    const double fy=peak(val(z,y-1,x),val(z,y,x),val(z,y+1,x));
    const double fz=peak(val(z-1,y,x),val(z,y,x),val(z+1,y,x));
    // Reject structures constant along Z, periodic peaks and clipped maxima.
    if (2*maximum-val(z-1,y,x)-val(z+1,y,x)<.001) return;
    for (int k=0;k<count;++k) {
        auto &s=surfaces[k];
        if (std::abs(z-k)<=2)
            s(cv::Rect(x-2,y-2,5,5)&cv::Rect(0,0,s.cols,s.rows)).setTo(-1);
        double second;
        cv::minMaxLoc(s,nullptr,&second);
        if (second>maximum-.008) return;
    }
    p.tie={Vec(p.a.x,p.a.y,za)-center,
           Vec(p.b.x+x+fx-w.search,p.b.y+y+fy-w.search,zb+z+fz-w.searchZ)-center,
           maximum,sample};
}

std::vector<Patch> locations(Vec delta, int width, const Window &w, bool vertical)
{
    std::vector<Patch> patches;
    const double c=.5*(width-1);
    const bool alongX=std::abs(delta[0])>=std::abs(delta[1]);
    const auto inside=[&](cv::Point p) {
        const int k=w.half+w.margin+w.search;
        return p.x>=k && p.y>=k && p.x<=width-k && p.y<=width-k &&
               std::hypot(p.x-c,p.y-c)<=w.support;
    };
    for (int j=vertical?-2:-4;j<=(vertical?2:4);++j)
        for (int i=vertical?-2:-1;i<=(vertical?2:1);++i) {
            const double u=width*i*(vertical?.15625:.0484375);
            const double v=width*j*(vertical?.15625:.061);
            const double x=c+(alongX?u:v), y=c+(alongX?v:u);
            Patch p;
            p.a={int(std::floor(x+.5+delta[0]*.5)),int(std::floor(y+.5+delta[1]*.5))};
            p.b={int(std::floor(x+.5-delta[0]*.5)),int(std::floor(y+.5-delta[1]*.5))};
            if (inside(p.a) && inside(p.b)) {
                p.target.resize(2*(w.searchZ+w.stride)+1);
                patches.push_back(std::move(p));
            }
        }
    return patches;
}

Mat frame(Vec u, Vec v)
{
    u=cv::normalize(u);
    const Vec n=cv::normalize(u.cross(v));
    v=n.cross(u);
    return {u[0],v[0],n[0],u[1],v[1],n[1],u[2],v[2],n[2]};
}

// A spatially extended consensus is required. Independent patches near the
// same defect, repeated slices or rings must not move the entire volume.
void consensus(Edge &edge,int width)
{
    auto &points=edge.points;
    edge.candidates=int(points.size());
    const double tolerance=std::clamp(width*.00165,1.35,6.);
    std::vector<Tie> best;
    double quality=0;
    if (points.size()>=8) {
        auto test=[&](Mat R,Vec t) {
            double score=0;
            std::vector<Tie> group;
            for (const auto &p : points) {
                const double d=cv::norm(p.a-R*p.b-t);
                if (d>tolerance) continue;
                group.push_back(p);
                score+=p.score*(1.-.5*d/tolerance);
            }
            if (score>quality) {
                quality=score;
                best=std::move(group);
            }
        };
        for (const auto &p : points) test(Mat::eye(),p.a-p.b);
        cv::RNG rng(0x315a2f07);
        for (int trial=0;trial<350;++trial) {
            const auto draw=[&]() -> const Tie& {return points[rng.uniform(0,int(points.size()))];};
            const auto &p=draw(), &q=draw(), &r=draw();
            const auto x=q.a-p.a, y=r.a-p.a;
            const auto u=q.b-p.b, v=r.b-p.b;
            if (cv::norm(x)<.08*width || cv::norm(x.cross(y))<.004*width*width ||
                cv::norm(u.cross(v))<.004*width*width) continue;
            const Mat R=frame(x,y)*frame(u,v).t();
            if (cv::trace(R)<1.+2.*std::cos(2.*CV_PI/180.)) continue;
            test(R,p.a-R*p.b);
        }
    }
    std::array<bool,5> seen{};
    double span=0;
    for (const auto &p : best) {
        seen[p.sample]=true;
        const auto d=p.a-best.front().a;
        span=std::max(span,std::hypot(d[0],d[1]));
    }
    if (best.size()<8 || best.size()*2<points.size() || span<.12*width ||
        std::count(seen.begin(),seen.end(),true)<2) {
        edge.rejected="too few consistent 3D patches across independent heights";
        points.clear();
    } else points=std::move(best);
}
} // namespace

void match(Edge &edge,const DiskTile &a,const DiskTile &b,int width,double radius,
           const std::atomic_bool &stop,const Matching &opts)
{
    const int height=int(a.files.size());
    const auto d=b.origin-a.origin;
    const double shared=height-std::abs(d[2]);
    if (shared<10) {
        edge.rejected="insufficient common Z support";
        return;
    }
    const double scale=width/3200.;
    Window w{};
    w.half=std::clamp(cvRound(100*scale),12,144);
    w.search=std::clamp(cvRound(30*scale),7,64);
    w.searchZ=std::clamp(int((shared-3)/3),2,12);
    w.stride=shared>=20?2:1;
    w.sigmaSmall=std::clamp(1.35*scale,.65,1.6);
    w.sigmaLarge=std::clamp(8.*scale,2.4,10.);
    w.margin=cvRound(3*w.sigmaLarge);
    w.support=std::min(.44*width,radius-std::sqrt(2.)*(w.half+w.search));
    const Vec center((width-1)*.5,(width-1)*.5,(height-1)*.5);
    auto patches=locations(d,width,w,edge.axis=="Z");
    if (patches.size()<3) {
        edge.rejected="insufficient shared circular area";
        return;
    }
    const int dz=cvRound(d[2]);
    const int start=std::max(w.stride,dz+w.stride+w.searchZ);
    const int end=std::min(height-1-w.stride,dz+height-1-w.stride-w.searchZ);
    std::vector<cv::Rect> refAreas, targetAreas;
    const auto area=[](cv::Point p,int r){return cv::Rect(p.x-r,p.y-r,2*r,2*r);};
    for (const auto &p : patches) {
        refAreas.push_back(area(p.a,w.half+w.margin));
        targetAreas.push_back(area(p.b,w.half+w.search+w.margin));
    }
    const auto read=[&](const QString &path,const std::vector<cv::Rect> &regions) {
        auto images=readFloatImageRegions(path,cv::Size(width,width),regions);
        if (images.size()!=regions.size())
            throw std::runtime_error(("Invalid float32 registration slice: "+path).toStdString());
        return images;
    };
    const auto filtered=[&](const cv::Mat &m,int half) {
        if (!cv::checkRange(m)) throw std::runtime_error("Non-finite float32 patch in 3D Mosaic.");
        return bandpass(m,half,w);
    };
    int last=-1;
    const auto eachPatch=[&](auto body) {
        const cv::Range range(0,int(patches.size()));
        if (opts.prepareOnly) body(range); // Keep the background worker at one CPU thread.
        else cv::parallel_for_(range,body);
    };
    for (double fraction : {.12,.30,.50,.70,.88}) {
        checkStop(stop);
        if (end<start) break;
        const int za=cvRound(start+fraction*(end-start));
        const int zb=za-dz;
        if (za==last) continue;
        last=za;
        const int sample=int(edge.planes.size());
        edge.planes.append(QJsonArray{za,zb});
        // Extract only the windows while each TIFF is resident. The live
        // working set is bounded by the search width, independent of depth.
        for (int slot=0;slot<3;++slot) {
            checkStop(stop);
            const auto crops=read(a.files[za+(slot-1)*w.stride],refAreas);
            eachPatch([&](cv::Range range){
                for (int k=range.start;k<range.end;++k) {
                    auto &p=patches[k];
                    p.ref[slot]=filtered(crops[k],w.half);
                }
            });
        }
        const int half=w.stride+w.searchZ;
        for (int z=-half;z<=half;++z) {
            checkStop(stop);
            const auto crops=read(b.files[zb+z],targetAreas);
            eachPatch([&](cv::Range range){
                for (int k=range.start;k<range.end;++k) {
                    auto &p=patches[k];
                    p.target[z+half]=filtered(crops[k],w.half+w.search);
                }
            });
        }
        eachPatch([&](cv::Range range){
            for (int k=range.start;k<range.end;++k) {
                auto &p=patches[k];
                p.tie={};
                locate(p,w,center,za,zb,sample,stop);
            }
        });
        checkStop(stop);
        for (const auto &p : patches) if (p.tie.score>=minNcc) edge.points.push_back(p.tie);
    }
    consensus(edge,width);
}
} // namespace ct::mosaic::volume
