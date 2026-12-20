#include "core/stitch/MosaicRecovery.h"
#include "core/acq/BeamQuality.h"
#include "core/common/SliceGeometry.h"
#include "core/io/ImageFileIo.h"
#include <QCryptographicHash>
#include <QDateTime>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonDocument>
#include <QLockFile>
#include <QRegularExpression>
#include <QSaveFile>
#include <QUuid>
#include <algorithm>
#include <stdexcept>

namespace ct::recovery
{
namespace {
void require(bool ok,const QString &why)
{
    if (!ok) throw std::runtime_error(why.toStdString());
}
void checkStop(const std::atomic_bool *cancel)
{
    if (cancel && cancel->load()) throw std::runtime_error("Mosaic inspection cancelled.");
}
QString planDigest(const QJsonObject &m)
{
    QJsonObject immutable;
    for (auto k:{"TYPE","VERSION","EXPERIMENT_ID","SOFTWARE_VERSION","CONFIG","SNAPSHOT","RECON_SETTINGS",
                 "IMAGE_WIDTH","IMAGE_HEIGHT","BEGINNING_ANGLE_DEG","PROJECTION_COUNT","SCAN_MODE",
                 "ORIGIN_CONTROLLER_UM","FLAT_MOVE_UM","FLAT_GAP","FLAT_COUNT","SAMPLE_Y_UM",
                 "RAW_PERIOD_MS","RAW_STRIDE","X0_COUNT","X90_COUNT","Z_COUNT","X0_START_UM",
                 "X90_START_UM","Z_START_UM","X0_STEP_UM","X90_STEP_UM","Z_STEP_UM","ORDER"})
        immutable[k]=m.value(k);
    return digest(immutable);
}
QJsonArray order(const QJsonObject &m)
{
    QJsonArray seq;
    for (const auto &t:snake(m["X0_COUNT"].toInt(),m["X90_COUNT"].toInt(),m["Z_COUNT"].toInt()))
        seq.append(QJsonObject{{"INDEX",t.cell.number},{"IX",t.cell.ix},{"IY",t.cell.iy},{"IZ",t.cell.iz},
                               {"R_DIRECTION",t.reverse() ? "reverse" : "forward"}});
    return seq;
}
bool child(const QString &path)
{
    const QFileInfo f(path);
    return !f.isSymLink() && !f.isJunction();
}
bool close(double a,double b) {return std::isfinite(a) && std::isfinite(b) && std::abs(a-b)<1.e-5;}
constexpr auto pipeline="mosaic-fbp-extend256-v1";
}

QString Inspection::description() const
{
    return QString("CT %1/%2   ·   Recon %3/%2").arg(good).arg(tiles.size()).arg(done);
}
QJsonObject readJson(const QString &path)
{
    QFile f(path);
    require(f.open(QIODevice::ReadOnly),"Cannot read "+path);
    const auto doc=QJsonDocument::fromJson(f.readAll());
    require(doc.isObject(),"Invalid JSON "+path);
    return doc.object();
}
void writeJson(const QString &path,const QJsonObject &o)
{
    QSaveFile f(path);
    const auto data=QJsonDocument(o).toJson();
    require(f.open(QIODevice::WriteOnly) && f.write(data)==data.size() && f.commit(),"Cannot save "+path);
}
QString digest(const QJsonObject &o)
{
    return QString::fromLatin1(QCryptographicHash::hash(QJsonDocument(o).toJson(QJsonDocument::Compact),
                                                      QCryptographicHash::Sha256).toHex());
}

QString tileName(int spatialId) {return QString("Tile_%1").arg(spatialId,4,10,QLatin1Char('0'));}
QString newTake(const QString &root,int id)
{
    const QDir dir(root);
    for (int n=1;n<100000;++n) {
        const auto candidate=tileName(id)+(n==1 ? QString() : QString("_Take_%1").arg(n,2,10,QLatin1Char('0')));
        if (dir.mkdir(candidate)) return dir.filePath(candidate);
        require(dir.exists(candidate),"Cannot create "+dir.filePath(candidate));
    }
    throw std::runtime_error("Too many retakes.");
}

QVector<Tile> snake(int nx,int ny,int nz)
{
    require(nx>0 && ny>0 && nz>0 && nx<=1000 && ny<=1000 && nz<=1000 && qint64(nx)*ny*nz<=10000,
            "Invalid Mosaic grid.");
    QVector<Tile> tiles;
    for (int z=0;z<nz;++z) for (int row=0;row<ny;++row) for (int col=0;col<nx;++col)
        tiles.append(Tile{int(tiles.size()),mosaicSnakeCell(col,row,z,nx,ny)});
    return tiles;
}

void freeze(QJsonObject &m,const AppConfig &config,const QJsonObject &job,
            double sampleY,double rawPeriodMs,int rawStride)
{
    m["VERSION"]=2;
    m["EXPERIMENT_ID"]=QUuid::createUuid().toString(QUuid::Id128);
    auto snapshot=config.toJsonObject();
    for (auto k:snapshot.keys())
        if (!QStringList{"CAMERA","CT_FLY","MOSAIC","GEOMETRY","PHASE","PREPROCESS","COMPUTE","IO","STRIPE"}.contains(k))
            snapshot.remove(k);
    m["SNAPSHOT"]=snapshot;
    m["RECON_SETTINGS"]=job;
    m["SAMPLE_Y_UM"]=sampleY;
    m["RAW_PERIOD_MS"]=rawPeriodMs;
    m["RAW_STRIDE"]=rawStride;
    m["ORDER"]=order(m);
    m["PLAN_SHA256"]=planDigest(m);
    verifyPlan(m);
}

void verifyPlan(const QJsonObject &m)
{
    require(m["TYPE"]=="CT_STREAM_MOSAIC" && m["VERSION"]==2 &&
            !m["EXPERIMENT_ID"].toString().isEmpty() && m["PLAN_SHA256"]==planDigest(m),
            "Missing or changed acquisition plan. Automatic motor recovery is unavailable.");
    require(m["ORDER"]==order(m) && m["SAMPLE_Y_UM"].isDouble() && m["BEGINNING_ANGLE_DEG"].isDouble() &&
            m["PROJECTION_COUNT"].toInt()>0 && m["PROJECTION_COUNT"].toInt()<=20000 &&
            (m["SCAN_MODE"]=="StepAndShoot" || m["SCAN_MODE"]=="FlyScan") &&
            m["FLAT_COUNT"].toInt(-1)>=0 && m["FLAT_GAP"].toInt(-1)>=0 &&
            m["FLAT_MOVE_UM"].isDouble() && m["CONFIG"].toObject()["PIXEL_UM"].toDouble()>0,
            "Incomplete acquisition geometry or exposure schedule.");
    const auto origin=m["ORIGIN_CONTROLLER_UM"].toArray();
    const QStringList axes{"X0","X90","Z"};
    for (int i=0;i<3;++i)
        require(origin.size()==3 && origin[i].isDouble() && origin[i]==m[axes[i]+"_START_UM"] &&
                m[axes[i]+"_STEP_UM"].isDouble(),"Invalid motor origin or step.");
    const auto cam=m["SNAPSHOT"].toObject()["CAMERA"].toObject();
    const auto job=m["RECON_SETTINGS"].toObject();
    require(m["IMAGE_WIDTH"].toInt()>=4 && m["IMAGE_HEIGHT"].toInt()>=4 &&
            cam["ROI_WIDTH"]==m["IMAGE_WIDTH"] && cam["ROI_HEIGHT"]==m["IMAGE_HEIGHT"] &&
            cam["EXPOSURE_VALUE"].toDouble()>0 && cam["ROI_X"].isDouble() && cam["ROI_Y"].isDouble() &&
            job["IO"].toObject()["SAVE_DEPTH"]=="32bit" && job["RECON_METHOD"]=="OfflineFBP" &&
            job["PREPROCESS"].toObject()["EDGE_EXTEND_PX"]==256 && job["PREPROCESS"].toObject()["TAPER_WIDTH"]==0 &&
            job["GEOMETRY"].toObject()["COR_AUTO"].toBool(),"Missing or inconsistent camera or FBP snapshot.");
    if (m["SCAN_MODE"]=="FlyScan")
        require(m["RAW_PERIOD_MS"].toDouble()>0 && m["RAW_STRIDE"].toInt()>0 && m["FLAT_GAP"]==0,
                "Missing fly timing or incompatible flat schedule.");
}

void verifyTile(const QJsonObject &m,const QJsonObject &r,const QJsonObject &scan,int ordinal)
{
    const auto plan=m["ORDER"].toArray();
    require(ordinal>=0 && ordinal<plan.size(),"Tile ordinal outside the experiment.");
    const auto expectedCell=plan[ordinal].toObject();
    const auto saved=scan["MOSAIC_FORMAL_TILE"].toObject();
    require(scan["MOSAIC_EXPERIMENT_ID"]==m["EXPERIMENT_ID"] && !r["TAKE_ID"].toString().isEmpty() &&
            r["ACQUISITION_ORDER"]==ordinal+1,"Tile provenance mismatch.");
    for (auto k:{"INDEX","IX","IY","IZ","R_DIRECTION"})
        require(r[k]==expectedCell[k],"Wrong cell or rotation direction.");
    for (auto k:{"INDEX","IX","IY","IZ","R_DIRECTION","ACQUISITION_ORDER","DIRECTORY","TAKE_ID",
                 "ACTUAL_CONTROLLER_UM","Y_SAMPLE_UM","MOTOR_START_ANGLE_DEG","LOGICAL_BEGINNING_ANGLE_DEG"})
        require(saved[k]==r[k],"Tile metadata differs from scan: "+QString(k));
    const double start=m["BEGINNING_ANGLE_DEG"].toDouble();
    require(close(start,r["LOGICAL_BEGINNING_ANGLE_DEG"].toDouble(NAN)) &&
            close(start+((ordinal&1)?180.:0.),r["MOTOR_START_ANGLE_DEG"].toDouble(NAN)),
            "Tile start angle differs from plan.");
    // Same units as the BL16U2 axis definitions. 1/2 pulse for rounding
    // plus the one-pulse tolerance accepted by verifyAxisPosition().
    const auto actual=r["ACTUAL_CONTROLLER_UM"].toObject();
    auto axis=[&](QString axis,const char *index,double pulses) {
        const double target=m[axis+"_START_UM"].toDouble()+m[axis+"_STEP_UM"].toDouble()*r[index].toInt();
        require(std::abs(actual[axis].toDouble(NAN)-target)*pulses<=1.50001,
                "Recorded position exceeds tolerance: "+axis);
    };
    axis("X0","IX",2.);
    axis("X90","IY",2.);
    axis("Z","IZ",10.);
    require(std::abs(r["Y_SAMPLE_UM"].toDouble(NAN)-m["SAMPLE_Y_UM"].toDouble())*.2<=1.50001,
            "Recorded Y is not at the sample position.");
    const auto cam=scan["CAMERA"].toObject(),a=scan["ACQUISITION"].toObject();
    const auto expected=m["SNAPSHOT"].toObject()["CAMERA"].toObject();
    for (auto k:{"ROI_X","ROI_Y","ROI_WIDTH","ROI_HEIGHT","EXPOSURE_VALUE","EXPOSURE_UNIT"})
        require(cam[k]==expected[k],"Camera configuration changed: "+QString(k));
    require(a["MODE"]==m["SCAN_MODE"] && a["FLAT_GAP"]==m["FLAT_GAP"] && a["FLAT_NUM"]==m["FLAT_COUNT"] &&
            close(a["FLAT_MOVE_DISTANCE_UM"].toDouble(NAN),m["FLAT_MOVE_UM"].toDouble()),
            "Scan mode or flat schedule changed.");
    require(a["IMAGE_WIDTH"]==m["IMAGE_WIDTH"] && a["IMAGE_HEIGHT"]==m["IMAGE_HEIGHT"] &&
            a["PROJECTION_COUNT"]==m["PROJECTION_COUNT"] && a["SCAN_DIRECTION"]==r["R_DIRECTION"] &&
            close(a["BEGINNING_ANGLE_DEG"].toDouble(NAN),start),"Projection geometry differs from experiment.");
    const auto q=scan["BEAM_QUALITY"].toObject();
    const int n=m["PROJECTION_COUNT"].toInt(),gap=m["FLAT_GAP"].toInt();
    const int flats=m["FLAT_COUNT"].toInt()*(2+(gap?(n-1)/gap:0));
    require(q["STATUS"]=="OK" && q["PROJECTIONS"]==n && q["REFERENCES"]==1 && q["FLATS"]==flats &&
            q["CHECKED"]==n+flats+1 && q["REVERSE"]==bool(ordinal&1),
            "Missing or incomplete beam check.");
    if (m["SCAN_MODE"]=="FlyScan")
        require(cam["RAW_FRAME_STRIDE"]==m["RAW_STRIDE"] &&
                std::abs(cam["BASELINE_RAW_FRAME_PERIOD_MS"].toDouble()/m["RAW_PERIOD_MS"].toDouble()-1.)<.005,
                "Fly timing is incompatible with the experiment.");
    mosaicVoxelOrigin(m,r,MosaicConfig::fromJson(m["CONFIG"].toObject()));
}

QString inputIdentity(const QString &directory,const QJsonObject &scan,
                      const std::atomic_bool *cancel,bool inspectHeaders)
{
    const auto a=scan["ACQUISITION"].toObject();
    const int n=a["PROJECTION_COUNT"].toInt(),gap=a["FLAT_GAP"].toInt(),count=a["FLAT_NUM"].toInt();
    const cv::Size size(a["IMAGE_WIDTH"].toInt(),a["IMAGE_HEIGHT"].toInt());
    require(n>0 && n<=20000 && gap>=0 && count>=0 && count<=10000 && size.width>0 && size.height>0,
            "Invalid tile frame plan.");
    require(scan["COMPLETED"].toBool() && scan["TIMING"].toObject()["TOMO_COUNT_SAVED"]==n,
            "Tile did not finish writing projections.");
    const qint64 flats=qint64(count)*(2+(gap ? (n-1)/gap : 0));
    const QDir dir(directory);
    const auto files=dir.entryInfoList({"Tomo_*.tif","Flat_*.tif","alignment180.tif"},QDir::Files,QDir::Name);
    require(files.size()==n+flats+1,"Unexpected number of projections, flats or references.");
    QCryptographicHash sha(QCryptographicHash::Sha256);
    sha.addData(digest(scan).toLatin1());
    QSet<QString> inventory;
    for (const auto &f:files) {
        checkStop(cancel);
        const auto key=f.fileName();
        require(!f.isSymLink() && f.size()>=2LL*size.width*size.height &&
                (!inspectHeaders || validNativeTiff(f.filePath(),size,CV_16UC1)),"Invalid 16-bit TIFF: "+key);
        inventory.insert(key);
        sha.addData(key.toUtf8()+":"+QByteArray::number(f.size())+":"+
                    QByteArray::number(f.lastModified().toMSecsSinceEpoch())+"\n");
    }
    const auto checkName=[&](const QString &name){require(inventory.contains(name),"Missing "+name);};
    for (int i=1;i<=n;++i) checkName(QString("Tomo_%1.tif").arg(i,7,10,QLatin1Char('0')));
    for (int i=1;i<=flats;++i) checkName(QString("Flat_%1.tif").arg(i,7,10,QLatin1Char('0')));
    checkName("alignment180.tif");
    return QString::fromLatin1(sha.result().toHex());
}

namespace {
void validateScan(Tile &t,const Inspection &plan,Check check,const std::atomic_bool &cancel)
{
    const auto &m=plan.manifest;
    const auto &r=t.record;
    const auto name=t.name();
    require(!name.isEmpty(),"Not acquired");
    const auto dir=QDir(plan.root).filePath(name);
    require(QRegularExpression("^"+tileName(t.cell.number)+"(?:_Take_[0-9]+)?$").match(name).hasMatch() &&
            child(dir),"Unexpected tile directory.");
    require(r["IX"]==t.cell.ix && r["IY"]==t.cell.iy && r["IZ"]==t.cell.iz &&
            r["R_DIRECTION"]==(t.reverse()?"reverse":"forward"),"Wrong cell or rotation direction.");
    const auto scanFile=QDir(dir).filePath("scan_manifest.json");
    const auto qualityFile=QDir(dir).filePath("beam_quality.json");
    t.quality=r["BEAM_QUALITY"].toObject();
    if (QFileInfo::exists(qualityFile)) t.quality=readJson(qualityFile);
    const auto scan=readJson(scanFile);
    const auto a=scan["ACQUISITION"].toObject();
    if (!scan["BEAM_QUALITY"].toObject().isEmpty()) t.quality=scan["BEAM_QUALITY"].toObject();
    if (check==Check::AuditBeam && scan["COMPLETED"].toBool())
        t.quality=inspectSavedBeam(dir,scan,cancel);
    if (t.quality["STATUS"]!="EMPTY" || scan["COMPLETED"].toBool())
        require(t.quality.isEmpty() || t.quality["STATUS"]=="OK",BeamQuality::describe(t.quality));
    require(scan["COMPLETED"].toBool(),"Interrupted scan: "+scan["ERROR"].toString());
    require(a["IMAGE_WIDTH"]==m["IMAGE_WIDTH"] && a["IMAGE_HEIGHT"]==m["IMAGE_HEIGHT"] &&
            a["PROJECTION_COUNT"]==m["PROJECTION_COUNT"] && a["SCAN_DIRECTION"]==r["R_DIRECTION"] &&
            close(a["BEGINNING_ANGLE_DEG"].toDouble(NAN),m["BEGINNING_ANGLE_DEG"].toDouble(NAN)),
            "Projection geometry differs from experiment.");
    if (plan.canMove) verifyTile(m,r,scan,t.ordinal);
    t.inputId=inputIdentity(dir,scan,&cancel);
    if (!r["INPUT_SHA256"].toString().isEmpty())
        require(t.inputId==r["INPUT_SHA256"],"Projection inventory changed. Inspect or retake.");
    t.record["INPUT_SHA256"]=t.inputId;
    t.record["COMPLETED"]=true;
    if (!t.quality.isEmpty() && check!=Check::AuditBeam) t.record["BEAM_QUALITY"]=t.quality;
    t.acquired=true;
}

void validateRecon(const Inspection &plan,Tile &t,const std::atomic_bool &cancel)
{
    const auto &m=plan.manifest;
    const QDir dir(QDir(plan.root).filePath(t.name()+"/Recon"));
    require(child(dir.path()),"Linked Recon is not an owned tile output.");
    const auto job=readJson(dir.filePath("reconstruction.json"));
    require(job["STATUS"]=="done","Recon "+job["STATUS"].toString());
    const auto p=job["ACTUAL_PARAMETERS"].toObject();
    const auto g=p["GEOMETRY"].toObject(),io=p["IO"].toObject(),prep=p["PREPROCESS"].toObject();
    const int w=m["IMAGE_WIDTH"].toInt(),h=m["IMAGE_HEIGHT"].toInt();
    require(job["SLICE_COORDINATE_SYSTEM"]==sliceGeometry::coordinateSystem && g["VOL_W"]==w && g["VOL_H"]==h &&
            g["TOTAL_ANGLES"]==m["PROJECTION_COUNT"] && io["SAVE_DEPTH"]=="32bit" &&
            io["RECON_METHOD"]=="OfflineFBP" && prep["EDGE_EXTEND_PX"]==256 && prep["TAPER_WIDTH"]==0 &&
            std::abs(g["ANGLE_OFFSET_DEG"].toDouble(NAN)-m["BEGINNING_ANGLE_DEG"].toDouble())<.0001,
            "Incompatible tile reconstruction.");
    if (plan.canMove) {
        auto requested=m["RECON_SETTINGS"].toObject();
        require(job["MOSAIC_INPUT_SHA256"]==t.inputId && job["MOSAIC_PIPELINE"]==pipeline &&
                job["MOSAIC_EXPERIMENT_ID"]==m["EXPERIMENT_ID"] && job["SETTINGS"]==requested &&
                p["PHASE"]==requested["PHASE"] && p["STRIPE"]==requested["STRIPE"] &&
                prep["FILTER_TYPE"]==requested["PREPROCESS"].toObject()["FILTER_TYPE"] &&
                io["CORRECTION_MODE"]==requested["IO"].toObject()["CORRECTION_MODE"],
                "Different source, processing version or reconstruction parameters.");
    }
    const auto prefix=io["FILE_PREFIX"].toString("Slice");
    require(QFileInfo(prefix).fileName()==prefix && !prefix.isEmpty(),"Invalid slice prefix.");
    const auto files=dir.entryInfoList({prefix+"_*.tif",prefix+"_*.tiff"},QDir::Files);
    require(files.size()==h,"Incomplete slice count.");
    QSet<QString> names;
    for (const auto &f:files) {
        checkStop(&cancel);
        require(!f.isSymLink() && validNativeTiff(f.filePath(),{w,w},CV_32F),"Damaged slice "+f.fileName());
        names.insert(f.completeBaseName());
    }
    for (int i=0;i<h;++i)
        require(names.contains(QString("%1_%2").arg(prefix).arg(i,4,10,QLatin1Char('0'))),"Missing numbered slice.");
    t.reconstructed=true;
}
} // namespace

Inspection inspect(const QString &path,Check check,const std::atomic_bool &cancel,const Progress &progress)
{
    Inspection plan;
    plan.root=QFileInfo(path).absolutePath();
    plan.manifest=readJson(path);
    const auto &m=plan.manifest;
    require(QFileInfo(path).fileName()=="mosaic_manifest.json" && m["TYPE"]=="CT_STREAM_MOSAIC",
            "Select the formal experiment's mosaic_manifest.json.");
    plan.tiles=snake(m["X0_COUNT"].toInt(),m["X90_COUNT"].toInt(),m["Z_COUNT"].toInt());
    plan.canMove=m["VERSION"]==2 && !m["PLAN_SHA256"].toString().isEmpty();
    if (plan.canMove) verifyPlan(m);
    else require(m["VERSION"]==1 && !m.contains("EXPERIMENT_ID") && check!=Check::Acquisition,
                 "This experiment has no complete camera and Y snapshot. Audit available, automatic motion disabled.");
    QHash<int,QJsonObject> active;
    for (auto v:m["TILES"].toArray()) {
        auto r=v.toObject();
        int id=r["INDEX"].toInt();
        require(id>0 && id<=plan.tiles.size() && !active.contains(id),"Invalid or duplicate tile ID.");
        active[id]=r;
    }
    const auto attempt=m["ATTEMPT"].toObject();
    const auto requested=m["PENDING_RETAKES"].toArray();
    for (auto &t:plan.tiles) {
        checkStop(&cancel);
        const int id=t.cell.number;
        const bool current=attempt["INDEX"]==id;
        t.record=current ? attempt : active.value(id);
        if (progress) progress(QString("Checking %1/%2  %3").arg(t.ordinal+1).arg(plan.tiles.size()).arg(t.name()));
        try {
            validateScan(t,plan,check,cancel);
            if (!current && requested.contains(id)) {
                t.acquired=false;
                t.scanError="Scheduled for retake";
            }
        } catch (const std::exception &e) {
            checkStop(&cancel);
            t.scanError=QString::fromUtf8(e.what());
        }
        if (!t.acquired) continue;
        ++plan.good;
        if (check==Check::AuditBeam) continue;
        try {validateRecon(plan,t,cancel);}
        catch (const std::exception &e) {
            checkStop(&cancel);
            t.reconError=QString::fromUtf8(e.what());
        }
        if (t.reconstructed) ++plan.done;
    }
    return plan;
}

QJsonObject reconcile(const Inspection &plan,const QSet<int> &requested)
{
    verifyPlan(plan.manifest);
    auto m=plan.manifest;
    QHash<int,QJsonObject> active;
    for (auto v:m["TILES"].toArray()) {
        const auto r=v.toObject();
        if (r["COMPLETED"].toBool()) active[r["INDEX"].toInt()]=r;
    }
    QJsonArray records,pending;
    for (const auto &t:plan.tiles) {
        const int id=t.cell.number;
        if (t.acquired) active[id]=t.record;
        if (!t.acquired || requested.contains(id)) pending.append(id);
        if (active.contains(id)) records.append(active.value(id));
    }
    m["TILES"]=records;
    m.remove("ATTEMPT");
    if (pending.isEmpty()) {
        m.remove("PENDING_RETAKES");
        m["COMPLETED"]=true;
        if (m.contains("ERROR")) m["ERROR"]="";
    } else {
        m["PENDING_RETAKES"]=pending;
        m["COMPLETED"]=false;
    }
    return m;
}

void commitReconciled(const Inspection &plan,const QJsonObject &record)
{
    verifyPlan(record);
    const auto path=QDir(plan.root).filePath("mosaic_manifest.json");
    require(readJson(path)==plan.manifest,"Experiment changed during inspection. Check again.");
    if (record!=plan.manifest) writeJson(path,record);
}

QJsonObject jobRecord(const QString &root,const QJsonObject &m,const QJsonObject &tile,const QString &version)
{
    const auto dir=QDir(root).filePath(tile["DIRECTORY"].toString());
    require(!tile["INPUT_SHA256"].toString().isEmpty() && tile["COMPLETED"].toBool(),"Missing validated scan identity.");
    return {{"TYPE","CT_STREAM_RECON_JOB"},{"VERSION",2},{"STATUS","queued"},{"JOB_SOURCE","CT_ACQUISITION"},
            {"CREATED_AT",QDateTime::currentDateTime().toString(Qt::ISODateWithMs)},{"PROJECTION_DIR",dir},
            {"OUTPUT_DIR",QDir(dir).filePath("Recon")},{"SCAN_MANIFEST",QDir(dir).filePath("scan_manifest.json")},
            {"SOFTWARE_VERSION",version},{"SETTINGS",m["RECON_SETTINGS"]},
            {"MOSAIC_EXPERIMENT_ID",m["EXPERIMENT_ID"]},{"MOSAIC_INPUT_SHA256",tile["INPUT_SHA256"]},
            {"MOSAIC_PIPELINE",pipeline}};
}

QString queueMissing(const Inspection &plan,const Tile &t,const QString &version)
{
    if (!t.acquired || t.reconstructed) return {};
    require(plan.canMove,"Legacy reconstruction settings are missing. Rebuild the tile manually.");
    const auto job=jobRecord(plan.root,plan.manifest,t.record,version);
    const QDir tile(job["PROJECTION_DIR"].toString());
    const auto dir=job["OUTPUT_DIR"].toString(),path=QDir(dir).filePath("reconstruction.json");
    require(child(tile.path()) && child(dir) && child(path),"Refusing linked reconstruction path.");
    QLockFile lock(tile.filePath(".mosaic-recon.lock"));
    lock.setStaleLockTime(0);
    require(lock.tryLock(0),"Tile is being reconstructed or is not writable: "+tile.path());
    if (QDir(dir).exists() && !QDir(dir).isEmpty(QDir::AllEntries|QDir::NoDotAndDotDot|QDir::Hidden)) {
        const auto old=readJson(path);
        require(old["TYPE"]=="CT_STREAM_RECON_JOB" && old["MOSAIC_EXPERIMENT_ID"]==plan.manifest["EXPERIMENT_ID"] &&
                old["JOB_SOURCE"]=="CT_ACQUISITION","Unrecognized Recon folder preserved: "+dir);
        const auto files=QDir(dir).entryList(QDir::AllEntries|QDir::NoDotAndDotDot|QDir::Hidden|QDir::System);
        if (old["STATUS"]=="queued" && files==QStringList{"reconstruction.json"} &&
            old["MOSAIC_INPUT_SHA256"]==t.inputId && old["SETTINGS"]==job["SETTINGS"]) {
            // The queue is in memory. An untouched job only needs enqueueing
            // again; rewrite paths atomically if the whole dataset was moved.
            if (old["PROJECTION_DIR"]!=job["PROJECTION_DIR"] || old["OUTPUT_DIR"]!=job["OUTPUT_DIR"] ||
                old["SCAN_MANIFEST"]!=job["SCAN_MANIFEST"] || old["MOSAIC_PIPELINE"]!=job["MOSAIC_PIPELINE"])
                writeJson(path,job);
            return path;
        }
        const QString history="Recon_previous_"+QUuid::createUuid().toString(QUuid::Id128);
        require(QDir(tile).rename("Recon",history),"Cannot preserve earlier reconstruction "+dir);
        // A killed FBP leaves its private projection scratch file open until
        // process exit. Never glob or remove TIFFs or unrecorded work files.
        const auto tmp=old["MOSAIC_TEMP_STORE"].toObject();
        const auto name=tmp["NAME"].toString();
        const auto &m=plan.manifest;
        const auto bytes=qint64(m["PROJECTION_COUNT"].toInt())*m["IMAGE_HEIGHT"].toInt()*
                         m["IMAGE_WIDTH"].toInt()*qint64(sizeof(float));
        if (old["STATUS"]=="running" && old["MOSAIC_INPUT_SHA256"]==t.inputId &&
            old["MOSAIC_PIPELINE"]==job["MOSAIC_PIPELINE"] && tmp["BYTES"].toInteger()==bytes &&
            tmp["CREATED_MS"].toInteger()>0 &&
            QRegularExpression(R"(^\.ct_projection_store_[a-zA-Z0-9]{6}\.bin$)").match(name).hasMatch()) {
            const QFileInfo f(QDir(tile.filePath(history)),name);
            if (f.isFile() && !f.isSymLink() && f.size()==bytes &&
                f.birthTime().toMSecsSinceEpoch()==tmp["CREATED_MS"].toInteger())
                QFile::remove(f.filePath());
        }
    }
    require(QDir().mkpath(dir),"Cannot create "+dir);
    writeJson(path,job);
    return path;
}

QString outputFolder(const QString &root,int radius,bool newVersion)
{
    const QDir parent(root);
    const QString base=QString("MosaicRecon_R%1").arg(radius);
    int current=0;
    const QRegularExpression revision("^"+base+"_v([0-9]+)$");
    for (const auto &name:parent.entryList({base,base+"_v*"},QDir::Dirs|QDir::NoDotAndDotDot)) {
        const int number=name==base ? 1 : revision.match(name).captured(1).toInt();
        current=std::max(number,current);
    }
    if (newVersion) ++current;
    return parent.filePath(current>1 ? base+QString("_v%1").arg(current,2,10,QLatin1Char('0')) : base);
}
} // namespace ct::recovery
