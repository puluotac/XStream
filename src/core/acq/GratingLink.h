#pragma once

#include "hardware/camera/CameraFrame.h"
#include <QFile>
#include <QJsonObject>
#include <QTcpServer>
#include <QTcpSocket>
#include <QTimer>

namespace ct
{
// A single armed run, with exactly one outstanding exposure at any time.
// The peer supplies positions only. All imaging and output options are local.
class GratingLink final : public QObject
{
    Q_OBJECT
public:
    struct Options {
        QString directory, prefix;
        int padding = 6, firstIndex = 0;
        int x = 0, y = 0, width = 0, height = 0;
        double exposureMs = 0;
    };

    static constexpr quint16 port = 42321;
    explicit GratingLink(QObject* parent = nullptr);
    bool listen(const Options& options, QString* error, quint16 listenPort = port);
    quint16 serverPort() const { return server_.serverPort(); }
    void cancel(const QString& why);
    void prepared(bool ok, const QString& description);
    void captured(const CameraFrame& frame, const QString& error);
    static QString publish(const QString& path, const cv::Mat& image);

signals:
    void prepareCamera();
    void expose(const QString& path);
    void status(const QString& text);
    void saved(int index, const QString& file);
    void finished(bool ok, const QString& detail);

private:
    enum class Phase { Off, Listening, Connected, Preparing, Waiting, Capturing };
    void accept();
    void readLines();
    void process(const QJsonObject& message);
    bool record(QJsonObject message);
    bool send(QJsonObject message);
    void closeRun(bool ok, const QString& text);
    QString nextPath() const;

    QTcpServer server_;
    QTcpSocket* peer_ = nullptr;
    QTimer timeout_;
    Phase phase_ = Phase::Off;
    Options options_;
    QString run_, directory_, pendingPath_;
    QFile journal_;
    QJsonObject plan_, pending_, previous_, lastDone_;
    int total_ = 0, completed_ = 0;
};
}
