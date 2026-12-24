#include "ui/MainWindow.h"
#include "ui/InputWheelGuard.h"

#include <QApplication>
#include <QDateTime>
#include <QDir>
#include <QFile>
#include <QMetaType>
#include <QTextStream>
#include <QTimer>
#include <QTabWidget>
#include <QPushButton>
#include <QLabel>
#include <QLineEdit>
#include "core/acq/GratingLink.h"

#include <opencv2/core.hpp>

#include <memory>

Q_DECLARE_METATYPE(cv::Mat)

namespace
{

void writeStartupTrace(const QString& text)
{
    QFile file(QDir(qEnvironmentVariable("CT_UI_SMOKE",QCoreApplication::applicationDirPath()))
                   .filePath(QStringLiteral("ct_startup_trace.log")));
    if (file.open(QIODevice::WriteOnly | QIODevice::Append | QIODevice::Text))
    {
        QTextStream stream(&file);
        stream << QDateTime::currentDateTime().toString(Qt::ISODateWithMs) << " " << text << '\n';
    }
}

} // namespace

int main(int argc, char* argv[])
{
    QApplication app(argc, argv);
#ifdef CT_HAS_DCAM
    // Only an explicit test invocation with a fresh output directory may
    // open the camera automatically. Normal launch and CTest stay passive.
    const bool longTest = argc == 3 && app.arguments().at(1) == "--dcam-ui-test-1080";
    const bool dcamTest = longTest || (argc == 3 && app.arguments().at(1) == "--dcam-ui-test");
    const bool gratingTest = argc == 3 && app.arguments().at(1) == "--grating-check";
    if (dcamTest || gratingTest) {
        const auto dest = app.arguments().at(2);
        if (!QDir::isAbsolutePath(dest) || QFile::exists(dest) || !QDir().mkpath(dest)) return 20;
        qputenv("CT_UI_SMOKE", dest.toUtf8());
    }
#endif
    ct::InputWheelGuard inputWheelGuard;
    app.installEventFilter(&inputWheelGuard);
    writeStartupTrace(QStringLiteral("main enter; QApplication constructed"));
    qRegisterMetaType<cv::Mat>("cv::Mat");
    writeStartupTrace(QStringLiteral("metatypes registered; constructing MainWindow"));
    auto window = std::make_unique<ct::MainWindow>();
    writeStartupTrace(QStringLiteral("MainWindow constructed; showing"));
    window->show();
#ifdef CT_HAS_DCAM
    if (argc == 3 && app.arguments().at(1) == "--s5-ui-check")
    {
        const auto out = app.arguments().at(2);
        if (!QDir::isAbsolutePath(out) || QFile::exists(out) || !QDir().mkpath(out)) return 24;
        QTimer::singleShot(8000, window.get(), [&,out] {
            auto* bank = window->findChild<QPushButton*>("motorBankS5");
            auto* status = window->findChild<QLabel*>("s7Status");
            auto* panel = window->findChild<QWidget*>("s5Axes");
            if (!bank || !status || !panel) { app.exit(25); return; }
            bank->click();
            const bool selected = panel->isVisible() && status->text().startsWith("Motion enabled")
                && status->text().contains("5/5") && status->text().contains("S5");
            const bool labels = window->findChild<QLabel*>("S5_R") && window->findChild<QLabel*>("S5_U")
                && window->findChild<QLabel*>("S5_V") && window->findChild<QLabel*>("S5_Z")
                && window->findChild<QLabel*>("S5_Y");
            const bool saved = panel->grab().save(out + "/s5-motors.png");
            app.exit(selected && labels && saved ? 0 : 26);
        });
    }
    // Explicit commissioning check. Read only, no camera startup.
    else if (argc == 3 && app.arguments().at(1) == "--s7-check")
    {
        const auto out = app.arguments().at(2);
        if (!QDir::isAbsolutePath(out) || QFile::exists(out) || !QDir().mkpath(out)) return 21;
        auto* connect = window->findChild<QPushButton*>("s7Connect");
        auto* status = window->findChild<QLabel*>("s7Status");
        auto* panel = window->findChild<QWidget*>("s7Axes");
        auto* speed = window->findChild<QPushButton*>("s7Speed");
        if (!connect || !status || !panel || !speed) return 22;
        QTimer::singleShot(8000, window.get(), [&,out,panel,status,speed] {
            const bool motionEnabled = status->text().startsWith("Motion enabled") && status->text().contains("7/7");
            bool pass = motionEnabled && panel->grab().save(out + "/motion.png")
                && window->findChild<QWidget*>("s7Connection")->grab().save(out + "/connection.png");
            for (const auto* button : panel->findChildren<QPushButton*>())
                if (button != speed && !button->isEnabled()) pass = false;
            speed->click();
            pass = panel->grab().save(out + "/speed.png") && pass;
            app.exit(pass ? 0 : 23);
        });
    }
    else if (gratingTest) {
        const auto dest = app.arguments().at(2);
        auto* link = window->findChild<ct::GratingLink*>();
        auto* button = window->findChild<QPushButton*>("gratingLink");
        auto* dir = window->findChild<QLineEdit*>("snapDirectory");
        if (!link || !button || !dir) return 31;
        QObject::connect(link, &ct::GratingLink::finished, window.get(), [&,dest](bool ok,const QString&) {
            QTimer::singleShot(500, window.get(), [&,ok,dest] {
                window->grab().save(dest + "/result.png");
                app.exit(ok ? 0 : 32);
            });
        });
        dir->setText(dest);
        button->click();
        if (!link->serverPort()) return 33;
        QTimer::singleShot(180000, window.get(), [link] { link->cancel("Check timeout"); });
    }
    else if (dcamTest)
        window->runDcamUiSmoke(app.arguments().at(2), longTest);
    else
#endif
    if (qEnvironmentVariableIsSet("CT_UI_SMOKE"))
    {
        QTimer::singleShot(300, window.get(), [&]() {
            auto* page = window->findChild<QWidget*>("mosaicPage");
            if (!page) { app.exit(3); return; }
            auto* tabs = page->parentWidget()->parentWidget();
            if (auto* tab = qobject_cast<QTabWidget*>(tabs)) tab->setCurrentWidget(page);
            window->grab().save(qEnvironmentVariable("CT_UI_SMOKE") + "/mosaic_ui.png");
            auto* reconTabs = window->findChild<QTabWidget*>("reconstructionTabs");
            auto* reconPage = window->findChild<QWidget*>("mosaicReconstructionPage");
            if (!reconTabs || !reconPage || reconTabs->count() != 2 || page->isAncestorOf(reconPage)
                || window->findChild<QWidget*>("projectionPreviewPage")) {
                app.exit(7); return;
            }
            reconTabs->setCurrentWidget(reconPage);
            window->grab().save(qEnvironmentVariable("CT_UI_SMOKE") + "/mosaic_reconstruction_ui.png");
            if (qEnvironmentVariableIsSet("CT_MOSAIC_RECOVERY_TEST")) window->runMosaicRecoverySmoke();
            else if (qEnvironmentVariableIsSet("CT_MOSAIC_ACQUISITION_TEST")) window->runMosaicAcquisitionSmoke();
            else if (qEnvironmentVariableIsSet("CT_MOSAIC_STITCH_TEST")) window->runMosaicStitchSmoke();
            else if (qEnvironmentVariableIsSet("CT_MANUAL_OUTPUT_TEST")) window->runManualOutputSmoke();
            else if (qEnvironmentVariableIsSet("CT_VALIDATE_RECON_INPUTS")) window->runLegacyInputValidation();
            else if (qEnvironmentVariableIsSet("CT_PROJECTION_PREVIEW_TEST")) window->runProjectionPreviewSmoke();
            else QTimer::singleShot(300, window.get(), &QWidget::close);
        });
    }
    const int rc = app.exec();
    writeStartupTrace(QStringLiteral("app exec returned %1").arg(rc));
    window.reset();
    writeStartupTrace(QStringLiteral("MainWindow destroyed"));
    return rc;
}
