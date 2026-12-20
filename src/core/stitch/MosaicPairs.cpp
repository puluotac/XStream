#include "core/stitch/MosaicPairs.h"
#include <opencv2/imgproc.hpp>
#include <set>
#include <QDir>
#include <QFile>
#include <QSaveFile>
#include <QJsonDocument>

namespace ct::mosaic
{
static QByteArray digest(const QByteArray &value)
{
    return QCryptographicHash::hash(value,QCryptographicHash::Sha256).toHex();
}

// Separate atomic records let concurrent matches publish independently.
// Bump the schema key whenever sampling or filtering semantics change.
static QString observationFile(const QString &dir,const QByteArray &key)
{
    return QDir(dir).filePath(QString::fromLatin1(digest("ncc-ties-v1:"+key))+".json");
}

QJsonObject loadObservation(const QString &dir,const QByteArray &key)
{
    QFile f(observationFile(dir,key));
    if (!f.open(QIODevice::ReadOnly) || f.size()>16*1024*1024) return {};
    auto o=QJsonDocument::fromJson(f.readAll()).object();
    const auto checksum=o.take("SHA256").toString().toLatin1();
    if (o["VERSION"]!=1 || o["PAIR"]!=QString::fromLatin1(key) ||
        digest(QJsonDocument(o).toJson(QJsonDocument::Compact))!=checksum) return {};
    return o;
}

bool saveObservation(const QString &dir,const QByteArray &key,const QJsonObject &observation)
{
    if (!QDir().mkpath(dir)) return false;
    auto o=observation;
    o["VERSION"]=1;
    o["PAIR"]=QString::fromLatin1(key);
    const auto checksum=digest(QJsonDocument(o).toJson(QJsonDocument::Compact));
    o["SHA256"]=QString::fromLatin1(checksum);
    const auto data=QJsonDocument(o).toJson(QJsonDocument::Compact);
    QSaveFile f(observationFile(dir,key));
    return f.open(QIODevice::WriteOnly) && f.write(data)==data.size() && f.commit();
}

namespace
{
bool checkPoint(const QVector<DiskTile> &tiles,const Registration::CheckPoint &pt,
                int w,int h,double radius,bool volume,const std::atomic_bool &stop)
{
    constexpr int pad=5;
    const int half=std::clamp(w/32,12,96);
    const cv::Vec3d center((w-1)*.5,(w-1)*.5,(h-1)*.5);
    const auto a=pt.first+center,b=pt.second+center;
    const int ax=cvRound(a[0]),ay=cvRound(a[1]),az=cvRound(a[2]);
    const int bx=cvRound(b[0]),by=cvRound(b[1]),bz=cvRound(b[2]);
    const int dz=volume ? 2 : 0;
    const auto inside=[&](int x,int y,int z) {
        const int r=half+pad;
        return x>=r && y>=r && x+r<=w && y+r<=w && z>=dz && z+dz<h &&
               std::hypot(x-center[0],y-center[1])+1.415*r<radius;
    };
    if (!inside(ax,ay,az) || !inside(bx,by,bz)) return false;
    const auto patch=[&](int tile,int x,int y,int z,int radius) {
        checkStop(stop);
        auto regions=readFloatImageRegions(tiles[tile].files[z],{w,w},
                                           {{x-radius,y-radius,2*radius,2*radius}});
        if (regions.empty() || !cv::checkRange(regions[0])) return cv::Mat{};
        cv::Mat high,low;
        cv::GaussianBlur(regions[0],high,{},1.);
        cv::GaussianBlur(regions[0],low,{},4.);
        high-=low;
        return high;
    };
    auto ref=patch(pt.a,ax,ay,az,half);
    if (ref.empty()) return false;
    cv::Scalar mean,sd;
    cv::meanStdDev(ref,mean,sd);
    if (sd[0]<1.e-9) return false;
    std::vector<cv::Mat> scores;
    double maximum=-1.;
    int z=0;
    cv::Point p;
    for (int k=-dz;k<=dz;++k) {
        auto target=patch(pt.b,bx,by,bz+k,half+pad);
        if (target.empty()) return false;
        scores.emplace_back();
        cv::matchTemplate(target,ref,scores.back(),cv::TM_CCOEFF_NORMED);
        cv::Point q;
        double high;
        cv::minMaxLoc(scores.back(),nullptr,&high,nullptr,&q);
        if (high>maximum) {maximum=high; p=q; z=k;}
    }
    if (maximum<.30 || std::abs(p.x-pad)>1 || std::abs(p.y-pad)>1 || std::abs(z)>1) return false;
    const auto peak=[](float a,float b,float c){
        const double d=double(a)-2.*b+c;
        return d< -1.e-6 ? std::clamp(.5*(a-c)/d,-.5,.5) : 0.;
    };
    const auto &s=scores[z+dz];
    const float m=s.at<float>(p);
    const double dx=peak(s.at<float>(p.y,p.x-1),m,s.at<float>(p.y,p.x+1));
    const double dy=peak(s.at<float>(p.y-1,p.x),m,s.at<float>(p.y+1,p.x));
    const double oz=dz ? peak(scores[z+dz-1].at<float>(p),m,scores[z+dz+1].at<float>(p)) : 0.;
    const double shift=cv::norm(cv::Vec3d(bx+p.x-pad+dx,by+p.y-pad+dy,bz+z+oz)-b);
    if (shift>.60) return false;
    for (int k=-dz;k<=dz;++k) {
        auto &score=scores[k+dz];
        if (std::abs(k-z)<=1) score(cv::Rect(p.x-1,p.y-1,3,3)).setTo(-1);
        double second;
        cv::minMaxLoc(score,nullptr,&second);
        if (second>maximum-.008) return false;
    }
    return true;
}
} // namespace

bool validatePrevious(const QVector<DiskTile> &tiles,const Registration &previous,
                      int width,int height,double radius,const std::atomic_bool &stop)
{
    if (previous.checks.empty() || previous.corrections.size()!=tiles.size()) return false;
    for (const auto &edge:previous.checks) {
        if (edge.size()<6) return false;
        std::set<int> groups;
        int valid=0;
        for (int i=0;i<6;++i) {
            const auto &pt=edge[(2*i+1)*edge.size()/12];
            if (checkPoint(tiles,pt,width,height,radius,previous.volumetric,stop)) {
                ++valid;
                groups.insert(pt.group);
            }
            if (valid>=4 && groups.size()>=2) break;
        }
        if (valid<4 || groups.size()<2) return false;
    }
    return true;
}
} // namespace ct::mosaic
