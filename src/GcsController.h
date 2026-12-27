#pragma once
// GcsController: the application core, exposed to QML as the `Gcs` singleton.
//
// Thread map (desktop):
//   link thread        QThread running the active Link (socket or timer driven); writes bytes
//                      straight into the engine's ingress ring
//   parser thread      inside te::Pipeline
//   dispatcher thread  inside te::Pipeline; the frame subscriber below runs here and forwards the
//                      few message types the UI reacts to through a wait-free SPSC ring
//   GUI thread         this object. A 30 Hz timer takes lock-free snapshots of every vehicle,
//                      drains the event ring and drives the protocol state machines
//
// Nothing on the GUI thread ever waits for telemetry, and telemetry never waits for the GUI.
// The WebAssembly build has one thread: the pipeline runs inline and links live on the GUI thread.

#include <QElapsedTimer>
#include <QObject>
#include <QPointer>
#include <QString>
#include <QThread>
#include <QTimer>
#include <QtQml/qqmlregistration.h>

#include <atomic>
#include <functional>
#include <memory>
#include <vector>

#include "Links.h"
#include "MissionModel.h"
#include "Models.h"
#include "Vehicle.h"
#include "te/gcs/command_encoder.hpp"
#include "te/gcs/mission_transfer.hpp"
#include "te/pipeline.hpp"
#include "te/spsc_ring.hpp"

class QQmlEngine;
class QJSEngine;

class GcsController : public QObject {
    Q_OBJECT
    QML_NAMED_ELEMENT(Gcs)
    QML_SINGLETON

    Q_PROPERTY(FleetModel* fleet READ fleet CONSTANT)
    Q_PROPERTY(MissionModel* mission READ mission CONSTANT)
    Q_PROPERTY(EventLogModel* log READ log CONSTANT)
    Q_PROPERTY(InspectorModel* inspector READ inspector CONSTANT)
    Q_PROPERTY(Vehicle* active READ active NOTIFY activeChanged)

    // link
    Q_PROPERTY(QString linkKind READ linkKind NOTIFY linkChanged)        ///< "sim", "udp", "tcp", "replay" or ""
    Q_PROPERTY(QString linkState READ linkState NOTIFY linkChanged)      ///< "offline", "connecting", "online", "error"
    Q_PROPERTY(QString linkDetail READ linkDetail NOTIFY linkChanged)
    Q_PROPERTY(bool canCommand READ canCommand NOTIFY linkChanged)
    Q_PROPERTY(QString recordingPath READ recordingPath NOTIFY linkChanged)
    Q_PROPERTY(bool networkLinks READ networkLinks CONSTANT)             ///< false in the browser build
    Q_PROPERTY(bool threaded READ threaded CONSTANT)

    // pipeline statistics (refreshed once a second)
    Q_PROPERTY(double frameRate READ frameRate NOTIFY statsChanged)
    Q_PROPERTY(double byteRate READ byteRate NOTIFY statsChanged)
    Q_PROPERTY(double totalFrames READ totalFrames NOTIFY statsChanged)
    Q_PROPERTY(double crcErrors READ crcErrors NOTIFY statsChanged)
    Q_PROPERTY(double droppedChunks READ droppedChunks NOTIFY statsChanged)
    Q_PROPERTY(double logRecords READ logRecords NOTIFY statsChanged)
    Q_PROPERTY(double latencyP50 READ latencyP50 NOTIFY statsChanged)    ///< microseconds; -1 when not measured
    Q_PROPERTY(double latencyP99 READ latencyP99 NOTIFY statsChanged)
    Q_PROPERTY(double latencyMax READ latencyMax NOTIFY statsChanged)
    Q_PROPERTY(double uiFrameMs READ uiFrameMs NOTIFY statsChanged)      ///< mean cost of one 30 Hz UI poll

    // mission transfer
    Q_PROPERTY(bool transferBusy READ transferBusy NOTIFY transferChanged)
    Q_PROPERTY(double transferProgress READ transferProgress NOTIFY transferChanged)
    Q_PROPERTY(QString transferText READ transferText NOTIFY transferChanged)

    // replay
    Q_PROPERTY(double replayPosition READ replayPosition NOTIFY replayChanged)
    Q_PROPERTY(double replaySeconds READ replaySeconds NOTIFY replayChanged)
    Q_PROPERTY(double replayDuration READ replayDuration NOTIFY replayChanged)
    Q_PROPERTY(double replaySpeed READ replaySpeed NOTIFY replayChanged)
    Q_PROPERTY(bool replayPaused READ replayPaused NOTIFY replayChanged)

    Q_PROPERTY(QString version READ version CONSTANT)
    Q_PROPERTY(QString qtVersion READ qtVersion CONSTANT)

public:
    // No default constructor on purpose: QML_SINGLETON prefers a default constructor over the
    // create() factory, and would then build a second controller instead of using this one.
    explicit GcsController(QObject* parent);
    ~GcsController() override;

    /// QML singleton factory: hands the instance created in main() to the engine.
    static GcsController* create(QQmlEngine*, QJSEngine*);
    static GcsController* instance() { return s_instance; }

    FleetModel* fleet() { return &fleet_; }
    MissionModel* mission() { return &mission_; }
    EventLogModel* log() { return &log_; }
    InspectorModel* inspector() { return &inspector_; }
    Vehicle* active() const { return active_; }

    QString linkKind() const { return linkKind_; }
    QString linkState() const { return linkState_; }
    QString linkDetail() const { return linkDetail_; }
    bool canCommand() const { return canSend_ && linkState_ == QLatin1String("online"); }
    QString recordingPath() const { return recordingPath_; }
    bool networkLinks() const;
    bool threaded() const;

    double frameRate() const { return frameRate_; }
    double byteRate() const { return byteRate_; }
    double totalFrames() const { return totalFrames_; }
    double crcErrors() const { return crcErrors_; }
    double droppedChunks() const { return droppedChunks_; }
    double logRecords() const { return logRecords_; }
    double latencyP50() const { return latP50_; }
    double latencyP99() const { return latP99_; }
    double latencyMax() const { return latMax_; }
    double uiFrameMs() const { return uiFrameMs_; }

    bool transferBusy() const { return transferBusy_; }
    double transferProgress() const { return transferProgress_; }
    QString transferText() const { return transferText_; }

    double replayPosition() const { return replayPosition_; }
    double replaySeconds() const { return replaySeconds_; }
    double replayDuration() const { return replayDuration_; }
    double replaySpeed() const { return replaySpeed_; }
    bool replayPaused() const { return replayPaused_; }

    QString version() const { return QStringLiteral(MINI_GCS_VERSION); }
    QString qtVersion() const { return QString::fromLatin1(qVersion()); }

    // ---- links ---------------------------------------------------------------------------------
    Q_INVOKABLE void connectSim();
    Q_INVOKABLE void connectUdp(int port);
    Q_INVOKABLE void connectTcp(const QString& host, int port);
    Q_INVOKABLE void connectReplay(const QString& path = QString());
    Q_INVOKABLE void disconnectLink();
    Q_INVOKABLE void setReplaySpeed(double speed);
    Q_INVOKABLE void toggleReplayPause();
    Q_INVOKABLE void restartReplay();

    // ---- fleet ---------------------------------------------------------------------------------
    Q_INVOKABLE void select(int sysid);

    // ---- commands: act on the active vehicle, or on `sysid` when given -------------------------
    Q_INVOKABLE void arm(int sysid = 0);
    Q_INVOKABLE void disarm(int sysid = 0);
    Q_INVOKABLE void takeoff(double altitude, int sysid = 0);
    Q_INVOKABLE void land(int sysid = 0);
    Q_INVOKABLE void returnToLaunch(int sysid = 0);
    Q_INVOKABLE void hold(int sysid = 0);
    Q_INVOKABLE void setMode(const QString& name, int sysid = 0);
    Q_INVOKABLE void flyTo(double lat, double lon, int sysid = 0);

    // ---- mission -------------------------------------------------------------------------------
    Q_INVOKABLE void uploadMission(int sysid = 0);
    Q_INVOKABLE void downloadMission(int sysid = 0);
    Q_INVOKABLE void startMission(int sysid = 0);
    Q_INVOKABLE void cancelTransfer();

    /// Scripted scenario used by the web demo and for screenshots: plans, uploads and flies a
    /// survey with one vehicle and sends another to a point, through the normal command paths.
    Q_INVOKABLE void runDemo();

signals:
    void activeChanged();
    void linkChanged();
    void statsChanged();
    void transferChanged();
    void replayChanged();
    /// Short operator feedback (command results, warnings). severity as in MAV_SEVERITY.
    void toast(int severity, const QString& text);

private:
    struct Pending {  // a command waiting for its COMMAND_ACK
        int sysid = 0;
        quint16 command = 0;
        QString label;
        std::function<te::gcs::Bytes()> make;  // re-encodes the command for a retransmission
        double sentAt = 0.0;
        int tries = 0;
    };
    struct Step {  // one step of a multi-command action such as "take off"
        QString label;
        quint16 command = 0;
        std::function<te::gcs::Bytes()> make;
        std::function<bool()> skipIf;  // optional: step is unnecessary
    };

    void startLink(const QString& kind, std::function<Link*(te::Pipeline*)> factory, bool record);
    void onLinkState(const QString& state, const QString& detail);
    void poll();
    void slowTick();
    void onDispatcherFrame(const te::mavlink::Frame& f);  // dispatcher thread
    void handleEvent(const te::mavlink::Frame& f, double t);
    void send(const te::gcs::Bytes& bytes);
    void command(Vehicle* v, const QString& label, quint16 ackCommand, std::function<te::gcs::Bytes()> make);
    void runSequence(Vehicle* v, std::vector<Step> steps);
    void advanceSequence();
    void commandResult(const Pending& p, int result);
    void updateTransfer(double t);
    void say(int severity, const QString& text, Vehicle* v = nullptr);
    Vehicle* commandable(const char* what, int sysid = 0);
    double now() const { return static_cast<double>(clock_.nsecsElapsed()) * 1e-9; }

    static GcsController* s_instance;

    FleetModel fleet_;
    MissionModel mission_;
    EventLogModel log_;
    InspectorModel inspector_;
    QPointer<Vehicle> active_;

    std::unique_ptr<te::Pipeline> pipeline_;
    QThread linkThread_;
    QPointer<Link> link_;
    ReplayLink* replay_ = nullptr;  // same object as link_ when replaying
    te::gcs::CommandEncoder enc_;
    std::unique_ptr<te::gcs::MissionTransfer> transfer_;
    te::SpscRing<te::mavlink::Frame> events_{1024};  // dispatcher thread -> GUI thread
    std::atomic<quint64> eventsDropped_{0};

    QTimer uiTimer_;
    QTimer slowTimer_;
    QElapsedTimer clock_;

    QString linkKind_, linkState_ = QStringLiteral("offline"), linkDetail_, recordingPath_;
    bool canSend_ = false;
    int streamsRequested_ = 0;

    // statistics
    double frameRate_ = 0, byteRate_ = 0, totalFrames_ = 0, crcErrors_ = 0, droppedChunks_ = 0, logRecords_ = 0;
    double latP50_ = -1, latP99_ = -1, latMax_ = -1, uiFrameMs_ = 0;
    quint64 lastFrames_ = 0, lastBytes_ = 0;
    double lastStatsT_ = 0;
    double pollCostNs_ = 0;
    int pollCount_ = 0;

    // commands
    QList<Pending> pending_;
    std::vector<Step> sequence_;
    std::size_t sequenceIndex_ = 0;
    int sequenceSysid_ = 0;
    bool sequenceWaiting_ = false;

    // mission transfer
    bool transferBusy_ = false;
    bool transferIsUpload_ = false;
    double transferProgress_ = 0;
    QString transferText_;
    std::function<void()> afterUpload_;

    // replay
    double replayPosition_ = 0, replaySeconds_ = 0, replayDuration_ = 0, replaySpeed_ = 1.0;
    bool replayPaused_ = false;
};
