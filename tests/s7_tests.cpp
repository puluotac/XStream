#include "hardware/kohzu/KohzuController.h"
#include "hardware/kohzu/S7Axes.h"
#include "hardware/kohzu/S5Axes.h"
#include <QCoreApplication>
#include <QTcpServer>
#include <QThread>
#include <atomic>
#include <array>
#include <future>
#include <iostream>
#include <thread>

// Do not resolve or access the station in this test. The controller under
// test only accepts loopback in the ct_s7_tests process.
int main(int argc, char** argv)
{
    QCoreApplication app(argc, argv);
    std::atomic_bool done{false}, mismatch{false}, limit{false}, malformed{false};
    std::atomic_int writes{0}, unexpected{0}, stops{0};
    std::array<std::atomic<qint64>,33> positionPulses{};
    std::promise<quint16> port;
    auto listening = port.get_future();
    std::thread simulator([&] {
        QTcpServer server;
        if (!server.listen(QHostAddress::LocalHost, 0)) { port.set_value(0); return; }
        port.set_value(server.serverPort());
        while (!done && !server.hasPendingConnections()) server.waitForNewConnection(50);
        if (done) return;
        auto* client = server.nextPendingConnection();
        while (!done && client->state() == QAbstractSocket::ConnectedState)
        {
            if (!client->canReadLine()) client->waitForReadyRead(50);
            if (!client->canReadLine()) continue;
            QString cmd = QString::fromLatin1(client->readLine().trimmed());
            const auto token = cmd.section('/',0,0);
            QString reply = "C " + token;
            const int id = token.mid(3).toInt();
            const auto* axis = ct::s7::find(id);
            const auto* s5axis = ct::s5::find(id);
            const int startPps = axis ? axis->startPps : (s5axis ? s5axis->startPps : 0);
            const int topPps = axis ? axis->topPps : (s5axis ? s5axis->topPps : 0);
            const int rampTicks = axis ? axis->rampTicks : (s5axis ? s5axis->rampTicks : 0);
            const bool calibrated = axis ? axis->calibrated : (s5axis && s5axis->calibrated);
            if (cmd == "IDN") reply += " ARIES 1 4 4";
            else if (!axis && !s5axis) ++unexpected;
            else if (token.startsWith("RTB") && cmd.endsWith("/0"))
                reply += QString(" 0 %1 %2 %3 %3 2 100 100").arg(startPps)
                    .arg(topPps).arg(mismatch ? 90 : rampTicks);
            else if (token.startsWith("RSY")) reply += " " + cmd.section('/',1,1) + " 0";
            else if (token.startsWith("STR")) reply += limit ? " 0 0 0 1 0 0" : " 0 0 3 0 0 0";
            else if (token.startsWith("RDP"))
                reply += malformed ? " invalid" : " " + QString::number(positionPulses.at(id).load());
            else if (token.startsWith("APS") && calibrated)
            {
                ++writes;
                positionPulses.at(id) = cmd.section('/',2,2).toLongLong();
            }
            else if (token.startsWith("RPS") && calibrated)
            {
                ++writes;
                positionPulses.at(id) += cmd.section('/',2,2).toLongLong();
            }
            else if (token.startsWith("STP") && calibrated) ++stops;
            else ++unexpected; // Includes WTB, broadcast stops and any other move.
            client->write(reply.replace(' ','\t').toLatin1() + "\r\n");
            client->waitForBytesWritten(1000);
        }
    });
    int rc = 0;
    try
    {
        auto require = [](bool ok, const char* why) { if (!ok) throw std::runtime_error(why); };
        ct::KohzuController motor;
        QHash<int,QString> expected{{4,"S5_U"},{5,"S5_V"},{6,"S5_Y"},{17,"S5_Z"},{18,"S5_R"},
            {7,"U"},{8,"V"},{9,"R"},{19,"Z"},{20,"Y"},{21,"X0"},{22,"X90"}};
        for (const auto& a : ct::s7::axes)
        {
            require(expected.take(a.axis) == a.name, "wrong or repeated mapping");
            motor.addAxis(a.axis);
        }
        for (const auto& a : ct::s5::axes)
        {
            require(expected.take(a.axis) == QString("S5_") + a.name, "wrong or repeated S5 mapping");
            motor.addAxis(a.axis);
        }
        require(expected.isEmpty(), "missing bank axis");
        require(ct::s7::find(9)->pulsePerUnit==400 && ct::s7::find(7)->pulsePerUnit==1250 && ct::s7::find(8)->pulsePerUnit==1/.0007 && ct::s7::find(7)->calibrated && ct::s7::find(8)->calibrated && ct::s7::find(20)->pulsePerUnit==.2 &&
            ct::s7::find(19)->pulsePerUnit==10 && ct::s7::find(21)->pulsePerUnit==2 &&
            ct::s7::find(22)->pulsePerUnit==2,"incorrect conversion");
        require(std::llround(ct::s5::find(18)->pulsePerUnit) == 12500
            && std::llround(10.0 * ct::s5::find(18)->pulsePerUnit) == 125000,
            "S5 R exact MRES conversion");
        bool connected=false, accepted=false, fault=false;
        QObject::connect(&motor,&ct::KohzuController::motionFault,[&](int,const QString&){ fault=true; });
        QSet<int> profiles, positions;
        QObject::connect(&motor,&ct::KohzuController::connectionChanged,[&](bool b){connected=b;});
        QObject::connect(&motor,&ct::KohzuController::profileChecked,[&](int n,bool ok,const QString&){
            if (ok) profiles.insert(n); else profiles.remove(n);
        });
        QObject::connect(&motor,&ct::KohzuController::axisUpdated,[&](int n,qint64,const QString&){positions.insert(n);});
        QObject::connect(&motor,&ct::KohzuController::commandFinished,[&](const QString& label,bool ok,const QString&){
            if (label=="move") accepted=ok;
        });
        motor.setIdlePollingEnabled(false);
        const int tcpPort = listening.get();
        require(tcpPort!=0, "listen failed");
        motor.connectToController("127.0.0.1",tcpPort);
        require(connected && profiles.size()==12 && positions.size()==12,"both-bank handshake");
        auto move = [&](int id,int dest,int slot=0) {
            accepted=true;
            motor.moveAbsolutePulse(id,dest,slot,"move");
            return accepted;
        };
        require(!move(9,400) && writes==0,"read-only connection");
        motor.setMotionEnabled(true);
        require(!move(9,400,8),"BL16U2 table");
        for (auto [n,lim] : {std::pair{7,1250},{8,1428},{9,144400},{19,250000},{20,30000},{21,10000},{22,10000}})
            require(!move(n,lim+1) && !move(n,-lim-1),"raw soft limits");
        require(!move(8,1429) && !move(8,-1429),"rounded V limit pulse");
        limit=true;
        require(!move(9,400),"hardware limit");
        limit=false; malformed=true;
        require(!move(9,400),"invalid readback");
        malformed=false;
        motor.configureSpeedTableAndMoveAbsolute(7,1250,0,476,952,10,10,2,"speed","move");
        require(accepted && writes==1,"U stored profile and entered MRES");
        QMetaObject::invokeMethod(&motor,"pollActiveAxes",Qt::DirectConnection);
        motor.configureSpeedTableAndMoveAbsolute(8,0,0,597,1194,10,10,2,"speed","move");
        require(accepted && writes==2,"V stored profile at software zero");
        QMetaObject::invokeMethod(&motor,"pollActiveAxes",Qt::DirectConnection);
        motor.jogRelativePulse(8,1429,0,"move");
        require(!accepted,"V relative rounding limit");
        motor.jogRelativePulse(8,1428,0,"move");
        require(accepted && writes==3,"V representable relative limit pulse");
        QMetaObject::invokeMethod(&motor,"pollActiveAxes",Qt::DirectConnection);
        motor.jogRelativePulse(8,1,0,"move");
        require(!accepted,"V relative one-pulse over limit");
        motor.configureSpeedTableAndMoveAbsolute(9,400,0,800,4000,50,50,2,"speed","move");
        require(accepted && writes==4 && positionPulses.at(9)==400,"stored R profile");
        QMetaObject::invokeMethod(&motor,"pollActiveAxes",Qt::DirectConnection);
        motor.jogRelativePulse(9,144001,0,"move");
        require(!accepted,"relative R limit");
        motor.jogRelativePulse(9,-400,0,"move");
        require(accepted && writes==5 && positionPulses.at(9)==0,"R relative");
        QMetaObject::invokeMethod(&motor,"pollActiveAxes",Qt::DirectConnection);
        mismatch=true;
        require(!move(9,400) && !profiles.contains(9),"changed speed table");
        motor.stopAllAxes();
        require(stops==12 && unexpected==0 && writes==5,"unexpected controller write");
        mismatch=false;
        motor.configureSpeedTableAndMoveAbsolute(9,400,0,800,4000,50,50,2,"speed","move");
        require(!accepted,"unverified profile must stay locked until reconnect");
        motor.configureSpeedTableAndMoveAbsolute(20,1,0,40,200,10,10,2,"speed","move");
        require(accepted && writes==6,"unaffected Y axis");
        QMetaObject::invokeMethod(&motor,"pollActiveAxes",Qt::DirectConnection);
        require(!move(6,30001),"S5 Y upper soft limit");
        require(!move(6,-30001),"S5 Y lower soft limit");
        motor.configureSpeedTableAndMoveAbsolute(6,231,0,100,600,100,100,2,"speed","move");
        require(accepted && writes==7 && positionPulses.at(6)==231,"S5 Y stored profile and 5 um resolution");
        QMetaObject::invokeMethod(&motor,"pollActiveAxes",Qt::DirectConnection);
        require(!move(18,4512501),"S5 R upper soft limit");
        require(!move(18,-4512501),"S5 R lower soft limit");
        motor.configureSpeedTableAndMoveAbsolute(18,125000,0,25000,125000,50,50,2,"speed","move");
        require(accepted && writes==8 && positionPulses.at(18)==125000,"S5 R 10 degree exact MRES conversion");
        QMetaObject::invokeMethod(&motor,"pollActiveAxes",Qt::DirectConnection);
        motor.configureSpeedTableAndMoveAbsolute(18,250000,0,25000,125000,50,50,2,"speed","move");
        require(accepted && writes==9 && positionPulses.at(18)==250000,"S5 R second move before readback fault test");
        malformed=true;
        QThread::msleep(400);
        QMetaObject::invokeMethod(&motor,"pollActiveAxes",Qt::DirectConnection);
        if (!(fault && !connected && stops==13 && unexpected==0))
            std::cerr << "fault=" << fault << " connected=" << connected << " stops=" << stops << " unexpected=" << unexpected << '\n';
        require(fault && !connected && stops==13 && unexpected==0,"lost readback during motion");
        motor.shutdown();
        require(!connected, "shutdown");
        std::cout << "S7 mapping, explicit U/V resolution, quantized limits and simulated motion passed\n";
    }
    catch (const std::exception& e) { std::cerr<<e.what()<<'\n'; rc=1; }
    done=true;
    simulator.join();
    return rc;
}
