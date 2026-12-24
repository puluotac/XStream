#include "core/acq/GratingLink.h"
#include "core/io/ImageFileIo.h"
#include <QDateTime>
#include <QDir>
#include <QJsonArray>
#include <QJsonDocument>
#include <QRegularExpression>
#include <QStorageInfo>
#include <QTemporaryFile>
#include <cmath>

namespace ct
{
namespace {
constexpr int protocolVersion = 2; // Step 0 is the first exposure of each pass.
int framesPerPass(const QJsonObject& plan)
{
    return plan["stationary"].toBool() ? 1 : plan["count"].toInt() + 1;
}
QByteArray line(const QJsonObject& o) { return QJsonDocument(o).toJson(QJsonDocument::Compact) + '\n'; }
bool within(qint64 p) { return p >= 10 && p <= 76229; }
}

GratingLink::GratingLink(QObject* parent) : QObject(parent)
{
    timeout_.setSingleShot(true);
    connect(&timeout_, &QTimer::timeout, this, [this]{ cancel("Link timeout"); });
    connect(&server_, &QTcpServer::newConnection, this, &GratingLink::accept);
}

bool GratingLink::listen(const Options& o, QString* error, quint16 listenPort)
{
    if (phase_ != Phase::Off || !QDir::isAbsolutePath(o.directory)
        || o.prefix.contains(QRegularExpression(R"([\\/:*?"<>|\x00-\x1f])"))
        || o.width <= 0 || o.height <= 0 || o.padding < 1 || o.padding > 12
        || !std::isfinite(o.exposureMs) || o.exposureMs <= 0 || o.firstIndex < 0) {
        *error = "Check Snap path, prefix, ROI and exposure.";
        return false;
    }
    if (!server_.listen(QHostAddress::LocalHost, listenPort)) {
        *error = server_.errorString();
        return false;
    }
    options_ = o;
    if (options_.prefix.isEmpty()) options_.prefix = "orca_frame_";
    run_.clear();
    completed_ = total_ = 0;
    previous_ = pending_ = lastDone_ = QJsonObject();
    phase_ = Phase::Listening;
    emit status("等待光栅尺 · 请在光栅尺窗口启动");
    return true;
}

void GratingLink::accept()
{
    while (server_.hasPendingConnections()) {
        auto* socket = server_.nextPendingConnection();
        if (phase_ != Phase::Listening || !socket->peerAddress().isLoopback()) {
            socket->abort();
            socket->deleteLater();
            continue;
        }
        peer_ = socket;
        peer_->setReadBufferSize(16384);
        phase_ = Phase::Connected;
        connect(peer_, &QTcpSocket::readyRead, this, &GratingLink::readLines);
        connect(peer_, &QTcpSocket::disconnected, this, [this]{ cancel("Client disconnected"); });
        timeout_.start(10000);
        readLines();
    }
}

void GratingLink::readLines()
{
    while (peer_ && peer_->canReadLine()) {
        const auto data = peer_->readLine(8193);
        if (!data.endsWith('\n') || data.size() > 8192) return cancel("Invalid record length");
        const auto doc = QJsonDocument::fromJson(data);
        if (!doc.isObject()) return cancel("Invalid JSON");
        process(doc.object());
    }
    if (peer_ && peer_->bytesAvailable() >= 8192) cancel("Unterminated record");
}

bool GratingLink::record(QJsonObject message)
{
    message["utc"] = QDateTime::currentDateTimeUtc().toString(Qt::ISODateWithMs);
    message["run"] = run_;
    const auto data = line(message);
    return journal_.isOpen() && journal_.write(data) == data.size() && journal_.flush();
}

bool GratingLink::send(QJsonObject message)
{
    message["v"] = protocolVersion;
    message["run"] = run_;
    const auto data = line(message);
    return peer_ && peer_->state() == QAbstractSocket::ConnectedState
        && peer_->bytesToWrite() < 65536 && peer_->write(data) == data.size();
}

QString GratingLink::nextPath() const
{
    const auto suffix = QString::number(options_.firstIndex + completed_).rightJustified(options_.padding,'0');
    return QDir(directory_).filePath(options_.prefix + suffix + ".tiff");
}

void GratingLink::process(const QJsonObject& m)
{
    const auto kind = m["type"].toString();
    if (m["v"].toInt() != protocolVersion) return cancel("Protocol mismatch");
    if (phase_ == Phase::Connected) {
        run_ = m["run"].toString();
        const int count = m["count"].toInt(), passes = m["passes"].toInt();
        const int start = m["start"].toInt(-1), delta = m["delta"].toInt(-100000);
        if (kind != "BEGIN" || !QRegularExpression("^[a-f0-9]{32}$").match(run_).hasMatch()
            || count < 1 || count > 100000 || (passes != 1 && passes != 2)
            || !within(start) || !within(start + qint64(count)*delta)
            || !m["stationary"].isBool()
            || (delta == 0 && (count != 1 || passes != 1 || !m["stationary"].toBool()))
            || (delta != 0 && m["stationary"].toBool()))
            return cancel("Invalid plan");
        total_ = framesPerPass(m) * passes;
        if (qint64(options_.firstIndex) + total_ > 999999999)
            return cancel("Snap index limit");
        plan_ = m;
        QDir base(options_.directory);
        const auto name = "grating_" + run_;
        if (!QDir().mkpath(base.absolutePath()) || !base.mkdir(name))
            return cancel("Run already exists or Save Dir is not writable");
        directory_ = base.filePath(name);
        journal_.setFileName(QDir(directory_).filePath("frames.jsonl"));
        if (!journal_.open(QIODevice::NewOnly | QIODevice::WriteOnly)) return cancel("Cannot create frame log");
        const QStorageInfo disk(directory_);
        if (disk.isValid() && disk.bytesAvailable() >= 0
            && disk.bytesAvailable() < (qint64(options_.width)*options_.height*2 + 4096)*total_)
            return cancel("Not enough disk space");
        QFile probe(nextPath());
        if (!probe.open(QIODevice::WriteOnly | QIODevice::NewOnly) || !probe.remove())
            return cancel("Check Snap Prefix and output permissions");
        if (!record({{"type","BEGIN"},{"plan",m},{"prefix",options_.prefix},{"padding",options_.padding},
            {"firstIndex",options_.firstIndex},{"exposureMs",options_.exposureMs},
            {"roi",QJsonArray{options_.x,options_.y,options_.width,options_.height}}}))
            return cancel("Cannot write run settings");
        phase_ = Phase::Preparing;
        timeout_.start(45000);
        emit status("相机准备中");
        emit prepareCamera();
        return;
    }
    if (m["run"].toString() != run_) return cancel("Run mismatch");
    if (kind == "ABORT") return cancel("Mover stopped: " + m["reason"].toString().left(300));
    if (kind == "END" && phase_ == Phase::Waiting && completed_ == total_) {
        closeRun(true, QString("已保存 %1 张").arg(completed_));
        return;
    }
    if (kind != "READY") return cancel("Expected READY");
    if (phase_ == Phase::Capturing && m == pending_) return; // still processing this sequence
    if (phase_ != Phase::Waiting) return cancel("Unexpected trigger while busy");
    if (completed_ && m == previous_) {
        if (!send(lastDone_)) cancel("Cannot replay acknowledgement");
        return;
    }
    const int count = framesPerPass(plan_);
    const int step = completed_ % count;
    const int target = plan_["start"].toInt() + step * plan_["delta"].toInt();
    const bool unmoved = plan_["stationary"].toBool()
        || (completed_ == 0 && plan_["initialRdp"].toInt(-1) == target);
    const int rde = m["rde"].toInt(-1), lo = m["min"].toInt(-1), hi = m["max"].toInt(-1);
    const auto st = m["str"].toArray();
    if (m["seq"].toInt() != completed_ + 1 || completed_ >= total_
        || m["pass"].toInt() != completed_/count + 1 || m["step"].toInt(-1) != step
        || m["target"].toInt() != target || m["rdp"].toInt() != target
        || m["samples"].toInt() != 6 || lo < 0 || lo > rde || hi < rde || hi - lo > 1
        || st.size() != 6 || st[0].toInt(-1) || st[1].toInt(-1) || st[3].toInt(-1) || st[4].toInt(-1)
        || st[2].toInt(-1)<0 || st[2].toInt(-1)>3
        || (st[5].toInt(-1) != 1 && !(unmoved && st[5].toInt(-1) == 0)))
        return cancel("Sequence, feedback or position mismatch");
    // The encoder offset is diagnostic. A stable offset must not veto a frame.
    pendingPath_ = nextPath();
    if (QFileInfo::exists(pendingPath_) || !record(m)) return cancel("Cannot reserve image or record position");
    pending_ = m;
    phase_ = Phase::Capturing;
    timeout_.start(int(std::min(options_.exposureMs,600000.0)) + 30000);
    emit status(QString("曝光 %1/%2").arg(completed_+1).arg(total_));
    emit expose(pendingPath_);
}

void GratingLink::prepared(bool ok, const QString& description)
{
    if (phase_ != Phase::Preparing) return;
    if (!ok) return cancel(description);
    phase_ = Phase::Waiting;
    timeout_.start(300000);
    const QJsonObject a{{"type","ARMED"},{"camera",description},{"dir",directory_},
        {"exposureMs",options_.exposureMs},{"total",total_}};
    if (!record(a) || !send(a)) return cancel("Cannot arm");
    emit status("等待到位");
}

QString GratingLink::publish(const QString& path, const cv::Mat& image)
{
    if (image.empty() || image.type() != CV_16UC1 || QFileInfo::exists(path))
        return "Invalid MONO16 image or path already exists";
    QTemporaryFile temp(QFileInfo(path).absolutePath()+"/.incomplete-XXXXXX.tiff");
    if (!temp.open()) return temp.errorString();
    const auto tmp = temp.fileName();
    temp.close();
    QString error;
    if (!writeImageFile(tmp, image, &error)) return error.isEmpty() ? "TIFF write failed" : error;
    if (!validNativeTiff(tmp, image.size(), CV_16UC1)) return "Incomplete TIFF";
    if (!temp.rename(path)) return temp.errorString();
    temp.setAutoRemove(false);
    return {};
}

void GratingLink::captured(const CameraFrame& frame, const QString& error)
{
    if (phase_ != Phase::Capturing) return;
    if (!error.isEmpty()) return cancel(error);
    if (frame.frameIndex != completed_ || frame.width != options_.width || frame.height != options_.height
        || frame.bitDepth != 16 || !validNativeTiff(pendingPath_, {frame.width,frame.height}, CV_16UC1))
        return cancel("Frame or saved TIFF does not match request");
    const int index = options_.firstIndex + completed_;
    auto ack = pending_;
    ack["offsetUm"] = (qint64(ack["rde"].toInt()) - ack["rdp"].toInt()*20) / 20.0;
    ack["type"] = "DONE";
    ack["file"] = pendingPath_;
    ack["index"] = index;
    ack["deviceFrame"] = frame.deviceFrameNumber;
    ack["bofNs"] = QString::number(frame.bofTimestampNs);
    ack["timestampSource"] = frame.timingSource;
    if (!record(ack)) return cancel("Cannot commit image record");
    previous_ = pending_;
    lastDone_ = ack;
    ++completed_;
    phase_ = Phase::Waiting;
    timeout_.start(300000);
    emit saved(index, pendingPath_);
    if (!send(ack)) return cancel("DONE delivery failed");
    emit status(QString("已存 %1/%2").arg(completed_).arg(total_));
}

void GratingLink::cancel(const QString& why) { closeRun(false, why); }

void GratingLink::closeRun(bool ok, const QString& text)
{
    if (phase_ == Phase::Off) return;
    phase_ = Phase::Off;
    server_.close();
    timeout_.stop();
    QJsonObject result{{"type",ok ? "COMPLETE" : "ERROR"},{"saved",completed_},{"detail",text}};
    if (journal_.isOpen()) {
        if (!record(result)) {
            ok = false;
            result["type"] = "ERROR";
            result["detail"] = "Cannot close frame log";
        }
        journal_.close();
    }
    if (peer_) {
        peer_->disconnect(this);
        send(result);
        auto* socket = peer_;
        peer_ = nullptr;
        socket->disconnectFromHost();
        if (socket->state() == QAbstractSocket::UnconnectedState) socket->deleteLater();
        else connect(socket, &QTcpSocket::disconnected, socket, &QObject::deleteLater);
    }
    emit finished(ok, result["detail"].toString());
}
}
