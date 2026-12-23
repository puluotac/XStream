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
    if (dcamTest) {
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
    if (dcamTest)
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
