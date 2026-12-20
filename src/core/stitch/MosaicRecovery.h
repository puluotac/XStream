#pragma once
#include "core/config/AppConfig.h"
#include <QJsonArray>
#include <QSet>
#include <atomic>
#include <functional>

namespace ct::recovery
{
// The ordinal determines direction of rotation. The spatial ID determines
// the tile directory. Neither changes when only a subset is reacquired.
struct Tile {
    int ordinal=0;
    MosaicGridCell cell{};
    QJsonObject record,quality;
    QString inputId,scanError,reconError;
    bool acquired=false,reconstructed=false;
    bool reverse() const { return (ordinal&1)!=0; }
    QString name() const {return record.value("DIRECTORY").toString();}
};
struct Inspection {
    QString root;
    QJsonObject manifest;
    QVector<Tile> tiles;
    bool canMove=false;
    int good=0,done=0;
    QString description() const;
};
enum class Check { Acquisition, Compute, AuditBeam };
using Progress=std::function<void(const QString &)>;

QJsonObject readJson(const QString &path);
void writeJson(const QString &path,const QJsonObject &o);
QString digest(const QJsonObject &o);
QString tileName(int spatialId);
QString newTake(const QString &root,int spatialId);
QVector<Tile> snake(int nx,int ny,int nz);

// Only immutable fields participate in the plan digest. Runtime UI controls
// and motor speeds/limits are never loaded from another machine's session.
void freeze(QJsonObject &manifest,const AppConfig &config,const QJsonObject &job,
            double sampleY,double rawPeriodMs,int rawStride);
void verifyPlan(const QJsonObject &manifest);
void verifyTile(const QJsonObject &manifest,const QJsonObject &tile,
                const QJsonObject &scan,int ordinal);
QString inputIdentity(const QString &directory,const QJsonObject &scan,
                      const std::atomic_bool *cancel=nullptr,bool inspectHeaders=true);
Inspection inspect(const QString &path,Check check,const std::atomic_bool &cancel,
                   const Progress &progress={});
QJsonObject reconcile(const Inspection &inspection,const QSet<int> &requested={});
void commitReconciled(const Inspection &inspection,const QJsonObject &record);

// Archive only the application's incomplete or invalid Recon for this tile.
// Never overwrite a projection or a manually selected output directory.
QJsonObject jobRecord(const QString &root,const QJsonObject &manifest,const QJsonObject &tile,
                      const QString &version);
QString queueMissing(const Inspection &inspection,const Tile &tile,const QString &version);
QString outputFolder(const QString &root,int radius,bool newVersion=false);
} // namespace ct::recovery
