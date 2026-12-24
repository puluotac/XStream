#include "core/acq/GratingLink.h"
#include "core/io/ImageFileIo.h"
#include <QCoreApplication>
#include <QElapsedTimer>
#include <QJsonArray>
#include <QJsonDocument>
#include <QTemporaryDir>
#include <QThread>
#include <QUuid>
#include <stdexcept>
#include <iostream>

static void check(bool condition, const char *message)
{
    if (!condition) throw std::runtime_error(message);
}

static void until(const std::function<bool()>& done)
{
    QElapsedTimer t;
    t.start();
    while (!done()) {
        check(t.elapsed() < 4000, "timeout");
        QCoreApplication::processEvents();
        QThread::msleep(1);
    }
}

int main(int argc, char** argv)
{
    QCoreApplication app(argc,argv);
    try {
        QTemporaryDir root;
        check(root.isValid(),"temporary directory");
        ct::GratingLink link;
        ct::GratingLink::Options options{root.path(),"联动_",4,7,0,0,32,16,10.0};
        QString path;
        int calls=0, saves=0;
        bool ended=false, completed=false;
        QObject::connect(&link,&ct::GratingLink::prepareCamera,[&]{ link.prepared(true,"mock"); });
        QObject::connect(&link,&ct::GratingLink::expose,[&](const QString& p){path=p; ++calls;});
        QObject::connect(&link,&ct::GratingLink::saved,[&](int, const QString&){++saves;});
        QObject::connect(&link,&ct::GratingLink::finished,[&](bool ok, const QString&){ended=true; completed=ok;});
        const auto run = []{return QUuid::createUuid().toString(QUuid::Id128);};
        QString firstRun;
        for (auto test: {"save","duplicateRun","feedback","limit","unstable","wrongStep","missingStep","busy",
                         "repeat","offset50","skipStart","feedbackAfterStart",
                         "disconnect","writeFailure","missing","staleRun","malformed","outOfBounds","stationary"}) {
            const QString mode(test);
            ended=completed=false;
            calls=saves=0;
            QString reason;
            check(link.listen(options,&reason,0),"listen");
            QTcpSocket client;
            client.connectToHost(QHostAddress::LocalHost,link.serverPort());
            until([&]{return client.state()==QAbstractSocket::ConnectedState;});
            const QString id = mode=="duplicateRun" ? firstRun : run();
            if (mode=="save") firstRun=id;
            auto send = [&](QJsonObject m){
                m["v"]=2;
                m["run"]=mode=="staleRun" && m["type"]=="READY" ? firstRun : id;
                auto line=QJsonDocument(m).toJson(QJsonDocument::Compact)+'\n';
                client.write(line.left(3));
                client.flush();
                QCoreApplication::processEvents();
                client.write(line.mid(3));
                client.flush();
            };
            auto read = [&](QString kind) {
                until([&]{return client.canReadLine();});
                auto o=QJsonDocument::fromJson(client.readLine()).object();
                check(o["type"]==kind && o["run"]==id,"unexpected response");
                return o;
            };
            const bool spot=mode=="stationary";
            const int steps=mode=="offset50"?50:1, passes=mode=="repeat"?2:1;
            const int delta=spot?0:(mode=="outOfBounds"?-1000:mode=="offset50"?26:5);
            const int perPass=spot?1:steps+1;
            send({{"type","BEGIN"},{"count",steps},{"passes",passes},{"start",1000},{"stationary",spot},
                {"initialRdp",mode=="feedback"?999:1000},{"delta",delta}});
            if (mode=="duplicateRun" || mode=="outOfBounds") {
                read("ERROR");
                check(!calls && !saves,"invalid BEGIN");
                continue;
            }
            check(read("ARMED")["total"].toInt()==perPass*passes,"wrong frame count");
            int pos=mode=="skipStart"?1005:1000;
            QJsonObject ready{{"type","READY"},{"seq",1},{"pass",1},{"step",mode=="wrongStep"?1:0},
                {"target",pos},{"rdp",pos},{"rde",pos*20-43},{"min",pos*20-43},{"max",pos*20-43+(mode=="unstable"?2:1)},
                {"samples",6},{"str",QJsonArray{0,0,0,mode=="limit"?1:0,0,0}}};
            if (mode=="missingStep") ready.remove("step");
            if (mode=="malformed") client.write("bad json\n");
            else send(ready);
            until([&]{return ended || calls;});
            if (mode=="limit" || mode=="feedback" || mode=="unstable" || mode=="wrongStep"
                || mode=="staleRun" || mode=="malformed" || mode=="skipStart" || mode=="missingStep") {
                read("ERROR");
                check(!calls && !saves,"invalid trigger caused exposure");
                continue;
            }
            check(calls==1 && !saves && !client.canReadLine(),"exposure not pending");
            if (mode=="disconnect") {
                client.abort();
                until([&]{return ended;});
                check(!completed && !saves,"disconnected");
                continue;
            }
            if (mode=="busy") {
                ready["seq"]=2;
                send(ready);
                read("ERROR");
                check(calls==1 && !saves,"accepted second command during exposure");
                continue;
            }
            ct::CameraFrame f;
            f.width=32;f.height=16;f.bitDepth=16;
            f.image=cv::Mat(16,32,CV_16UC1,cv::Scalar(1234));
            if (mode=="missing" || mode=="writeFailure") {
                link.captured(f,mode=="missing"?"":"disk full");
                read("ERROR");
                check(!saves && !completed,"reported missing frame as saved");
                continue;
            }
            send(ready);
            QElapsedTimer wait;
            wait.start();
            while (wait.elapsed()<40) QCoreApplication::processEvents();
            check(calls==1 && !client.canReadLine(),"duplicate while busy");
            check(path.endsWith("联动_0007.tiff"),"wrong Snap prefix/padding");
            check(ct::GratingLink::publish(path,f.image).isEmpty(),"publish");
            check(!ct::GratingLink::publish(path,f.image).isEmpty(),"must not overwrite");
            check(ct::readImageFile(path).at<quint16>(0,0)==1234,"TIFF changed");
            link.captured(f,{});
            auto ack=read("DONE");
            check(ack["offsetUm"].toDouble()==-2.15,"start offset not recorded");
            send(ready);
            check(read("DONE")==ack && saves==1 && calls==1,"replay caused duplicate capture");
            for (int n=1; n<perPass*passes; ++n) {
                const int step=n%perPass, target=1000+step*delta;
                ready["step"]=step;
                ready["pass"]=n/perPass+1;
                ready["seq"]=n+1;
                ready["target"]=target;
                ready["rdp"]=target;
                ready["rde"]=ready["min"]=ready["max"]=target*20-43;
                ready["str"]=QJsonArray{0,0,0,0,0,mode=="feedbackAfterStart"?0:1};
                send(ready);
                if (mode=="feedbackAfterStart") {
                    read("ERROR");
                    check(calls==1 && saves==1,"accepted motion without feedback");
                    break;
                }
                until([&]{return ended || calls==n+1;});
                check(!ended && ct::GratingLink::publish(path,f.image).isEmpty(),"missing next exposure");
                f.frameIndex=n;
                link.captured(f,{});
                auto reply=read("DONE");
                check(reply["offsetUm"].toDouble()==-2.15 && reply["index"].toInt()==7+n,"wrong frame");
            }
            if (mode=="feedbackAfterStart") continue;
            check(calls==perPass*passes && saves==calls,"incorrect total");
            send({{"type","END"}});
            read("COMPLETE");
            check(ended && completed,"failed to finalize");
        }
        std::cout << "Grating protocol and MONO16 file tests passed\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        return 1;
    }
}
