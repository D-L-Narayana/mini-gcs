// mini-gcs: a multi-vehicle MAVLink ground control station.
//
//   mini-gcs                         start with the built-in three-vehicle simulator
//   mini-gcs --link udp:14550        listen for a vehicle or SITL on UDP
//   mini-gcs --link tcp:127.0.0.1:5760
//   mini-gcs --link replay           replay the bundled ArduPilot SITL flight log
//   mini-gcs --link replay:FILE.tlog
//   mini-gcs --demo                  simulator plus a scripted survey flight
//
// For automated captures: --size WxH, --screenshot FILE@SECONDS[:TAB[:MAPSTYLE]][,...], --tab NAME,
// --map STYLE, --quit-after SECONDS.

#include <QCommandLineParser>
#include <QFont>
#include <QFontDatabase>
#include <QGuiApplication>
#include <QImage>
#include <QQmlApplicationEngine>
#include <QQmlContext>
#include <QQuickWindow>
#include <QSurfaceFormat>
#include <QTimer>

#include "GcsController.h"

int main(int argc, char* argv[]) {
    // Map lines and charts are raw scene-graph geometry; multisampling gives them smooth edges.
    QSurfaceFormat format = QSurfaceFormat::defaultFormat();
    format.setSamples(4);
    QSurfaceFormat::setDefaultFormat(format);

    QGuiApplication app(argc, argv);
    QGuiApplication::setApplicationName(QStringLiteral("mini-gcs"));
    QGuiApplication::setOrganizationName(QStringLiteral("mini-gcs"));
    QGuiApplication::setApplicationVersion(QStringLiteral(MINI_GCS_VERSION));

    for (const char* face : {"Regular", "Medium", "SemiBold"}) {
        QFontDatabase::addApplicationFont(QStringLiteral(":/qt/qml/MiniGcs/assets/fonts/Inter-%1.otf").arg(QLatin1String(face)));
    }
    QFont font(QStringLiteral("Inter"));
    font.setPixelSize(13);
    QGuiApplication::setFont(font);

    QCommandLineParser cli;
    cli.setApplicationDescription(QStringLiteral("Multi-vehicle MAVLink ground control station"));
    cli.addHelpOption();
    cli.addVersionOption();
    cli.addOption({QStringLiteral("link"), QStringLiteral("sim | replay[:FILE] | udp:PORT | tcp:HOST:PORT | none"), QStringLiteral("spec"),
                   QStringLiteral("sim")});
    cli.addOption({QStringLiteral("demo"), QStringLiteral("Fly the scripted demo scenario on the simulator.")});
    cli.addOption({QStringLiteral("size"), QStringLiteral("Initial window size."), QStringLiteral("WxH")});
    cli.addOption({QStringLiteral("tab"), QStringLiteral("Side panel tab to open."), QStringLiteral("name")});
    cli.addOption({QStringLiteral("map"), QStringLiteral("Map style: dark | streets | satellite."), QStringLiteral("style")});
    cli.addOption({QStringLiteral("screenshot"), QStringLiteral("Save window captures: FILE@SECONDS[:TAB[:MAPSTYLE]][,...]"), QStringLiteral("list")});
    cli.addOption({QStringLiteral("quit-after"), QStringLiteral("Exit after this many seconds."), QStringLiteral("seconds")});
    cli.process(app);

    GcsController controller(nullptr);

    int w = 1440, h = 900;
    if (cli.isSet(QStringLiteral("size"))) {
        const QStringList parts = cli.value(QStringLiteral("size")).split(QLatin1Char('x'));
        if (parts.size() == 2) {
            w = qMax(320, parts.at(0).toInt());
            h = qMax(480, parts.at(1).toInt());
        }
    }

    QQmlApplicationEngine engine;
    engine.setInitialProperties({{QStringLiteral("width"), w},
                                 {QStringLiteral("height"), h},
                                 {QStringLiteral("startTab"), cli.value(QStringLiteral("tab"))},
                                 {QStringLiteral("startMap"), cli.value(QStringLiteral("map"))}});
    QObject::connect(&engine, &QQmlApplicationEngine::objectCreationFailed, &app, [] { QCoreApplication::exit(1); }, Qt::QueuedConnection);
    engine.loadFromModule("MiniGcs", "Main");
    if (engine.rootObjects().isEmpty()) return 1;
    auto* window = qobject_cast<QQuickWindow*>(engine.rootObjects().constFirst());

    // ---- what to connect to ----------------------------------------------------------------------
    bool demo = cli.isSet(QStringLiteral("demo"));
    QString link = cli.value(QStringLiteral("link"));
#ifdef Q_OS_WASM
    demo = true;  // in a browser the page should be alive the moment it loads
    link = QStringLiteral("sim");
#endif
    if (link == QLatin1String("sim")) {
        controller.connectSim();
        if (demo) QTimer::singleShot(1200, &controller, &GcsController::runDemo);
    } else if (link == QLatin1String("replay")) {
        controller.connectReplay();
    } else if (link.startsWith(QLatin1String("replay:"))) {
        controller.connectReplay(link.mid(7));
    } else if (link.startsWith(QLatin1String("udp:"))) {
        controller.connectUdp(link.mid(4).toInt());
    } else if (link.startsWith(QLatin1String("tcp:"))) {
        const QString rest = link.mid(4);
        const qsizetype colon = rest.lastIndexOf(QLatin1Char(':'));
        if (colon > 0) controller.connectTcp(rest.left(colon), rest.mid(colon + 1).toInt());
    }

    // ---- automated captures ----------------------------------------------------------------------
    // FILE@SECONDS[:TAB[:MAPSTYLE]] - optionally switch the side tab and map style just before.
    if (cli.isSet(QStringLiteral("screenshot")) && window != nullptr) {
        const QStringList shots = cli.value(QStringLiteral("screenshot")).split(QLatin1Char(','), Qt::SkipEmptyParts);
        for (const QString& shot : shots) {
            const qsizetype at = shot.lastIndexOf(QLatin1Char('@'));
            const QString file = at > 0 ? shot.left(at) : shot;
            const QStringList args = at > 0 ? shot.mid(at + 1).split(QLatin1Char(':')) : QStringList{QStringLiteral("5")};
            const int ms = static_cast<int>(args.value(0).toDouble() * 1000.0);
            const QString tab = args.value(1), style = args.value(2);
            QTimer::singleShot(qMax(0, ms - 1500), window, [window, tab, style] {
                if (!tab.isEmpty()) window->setProperty("tab", tab);
                if (!style.isEmpty()) window->setProperty("mapStyle", style);
            });
            QTimer::singleShot(ms, window, [window, file] {
                const QImage image = window->grabWindow();
                if (!image.save(file)) qWarning("could not save %s", qPrintable(file));
            });
        }
    }
    if (cli.isSet(QStringLiteral("quit-after"))) {
        QTimer::singleShot(static_cast<int>(cli.value(QStringLiteral("quit-after")).toDouble() * 1000.0), &app, &QCoreApplication::quit);
    }
    return app.exec();
}
