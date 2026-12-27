#include "GcsController.h"

#include <QDateTime>
#include <QDir>
#include <QJSEngine>
#include <QQmlEngine>
#include <QStandardPaths>

#include <cmath>

#include "te/geo.hpp"
#include "te/mavlink/mavlink.hpp"

using namespace te::mavlink;

namespace {

const char* resultName(int r) {
    switch (r) {
        case MAV_RESULT_ACCEPTED: return "accepted";
        case MAV_RESULT_TEMPORARILY_REJECTED: return "temporarily rejected";
        case MAV_RESULT_DENIED: return "denied";
        case MAV_RESULT_UNSUPPORTED: return "not supported";
        case MAV_RESULT_FAILED: return "failed";
        case MAV_RESULT_IN_PROGRESS: return "in progress";
        case MAV_RESULT_CANCELLED: return "cancelled";
        default: return "rejected";
    }
}

constexpr double kCommandTimeoutS = 1.0;  // MAVLink command protocol: retransmit until acknowledged
constexpr int kCommandTries = 4;

}  // namespace

GcsController* GcsController::s_instance = nullptr;

GcsController* GcsController::create(QQmlEngine*, QJSEngine*) {
    Q_ASSERT(s_instance);
    QJSEngine::setObjectOwnership(s_instance, QJSEngine::CppOwnership);
    return s_instance;
}

bool GcsController::networkLinks() const {
#ifdef Q_OS_WASM
    return false;  // browsers have no raw UDP/TCP sockets
#else
    return true;
#endif
}

bool GcsController::threaded() const {
#ifdef Q_OS_WASM
    return false;
#else
    return true;
#endif
}

GcsController::GcsController(QObject* parent) : QObject(parent) {
    s_instance = this;
    clock_.start();
#ifndef Q_OS_WASM
    linkThread_.setObjectName(QStringLiteral("link"));
    linkThread_.start();
#endif
    connect(&uiTimer_, &QTimer::timeout, this, &GcsController::poll);
    uiTimer_.setTimerType(Qt::PreciseTimer);
    uiTimer_.start(33);
    connect(&slowTimer_, &QTimer::timeout, this, &GcsController::slowTick);
    slowTimer_.start(1000);
    connect(&log_, &EventLogModel::alert, this, &GcsController::toast);
}

GcsController::~GcsController() {
    disconnectLink();
#ifndef Q_OS_WASM
    linkThread_.quit();
    linkThread_.wait();
#endif
    s_instance = nullptr;
}

// ---- links -----------------------------------------------------------------------------------------

void GcsController::startLink(const QString& kind, std::function<Link*(te::Pipeline*)> factory, bool record) {
    disconnectLink();

    te::PipelineConfig cfg;
    cfg.threaded = threaded();
    recordingPath_.clear();
#ifndef Q_OS_WASM
    if (record) {
        const QString dir = QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation) + QStringLiteral("/mini-gcs");
        if (QDir().mkpath(dir)) {
            recordingPath_ = dir + QStringLiteral("/flight-") + QDateTime::currentDateTime().toString(QStringLiteral("yyyyMMdd-HHmmss")) +
                             QStringLiteral(".tlog");
            cfg.tlog_path = recordingPath_.toStdString();
        }
    }
#else
    Q_UNUSED(record);
#endif
    pipeline_ = std::make_unique<te::Pipeline>(cfg);
    pipeline_->subscribe([this](const Frame& f) { onDispatcherFrame(f); });
    pipeline_->start();
    transfer_ = std::make_unique<te::gcs::MissionTransfer>(enc_, [this](const te::gcs::Bytes& b) { send(b); });

    Link* link = factory(pipeline_.get());
    link_ = link;
    replay_ = qobject_cast<ReplayLink*>(link);
    canSend_ = link->canSend();
    linkKind_ = kind;
    linkState_ = QStringLiteral("connecting");
    linkDetail_.clear();
    streamsRequested_ = 0;
    lastFrames_ = lastBytes_ = 0;
    lastStatsT_ = now();
#ifndef Q_OS_WASM
    link->moveToThread(&linkThread_);
#endif
    connect(link, &Link::stateChanged, this, &GcsController::onLinkState);  // queued across threads
    QMetaObject::invokeMethod(link, &Link::open, Qt::QueuedConnection);
    emit linkChanged();
    emit replayChanged();
}

void GcsController::connectSim() {
    startLink(QStringLiteral("sim"), [](te::Pipeline* p) { return new SimLink(p); }, false);
}

void GcsController::connectReplay(const QString& path) {
    const QString file = path.isEmpty() ? QStringLiteral(":/qt/qml/MiniGcs/assets/logs/sitl-survey.tlog") : path;
    replaySpeed_ = 1.0;
    replayPaused_ = false;
    startLink(QStringLiteral("replay"), [file](te::Pipeline* p) { return new ReplayLink(p, file); }, false);
}

void GcsController::connectUdp(int port) {
#ifndef Q_OS_WASM
    startLink(QStringLiteral("udp"), [port](te::Pipeline* p) { return new UdpLink(p, static_cast<quint16>(port)); }, true);
#else
    Q_UNUSED(port);
    say(4, QStringLiteral("Network links are not available in the browser build"));
#endif
}

void GcsController::connectTcp(const QString& host, int port) {
#ifndef Q_OS_WASM
    startLink(QStringLiteral("tcp"), [host, port](te::Pipeline* p) { return new TcpLink(p, host, static_cast<quint16>(port)); }, true);
#else
    Q_UNUSED(host);
    Q_UNUSED(port);
    say(4, QStringLiteral("Network links are not available in the browser build"));
#endif
}

void GcsController::disconnectLink() {
    if (link_) {
        Link* link = link_;
        link_ = nullptr;
        replay_ = nullptr;
        disconnect(link, nullptr, this, nullptr);
        // Stop the link inside its own thread and wait for that, so that nothing is writing into
        // the pipeline when it is destroyed below.
#ifndef Q_OS_WASM
        QMetaObject::invokeMethod(link, &Link::close, Qt::BlockingQueuedConnection);
#else
        link->close();
#endif
        link->deleteLater();
    }
    if (pipeline_) {
        pipeline_->stop();  // drains and joins the worker threads
        while (events_.front() != nullptr) events_.pop();
        transfer_.reset();
        pipeline_.reset();
    }
    pending_.clear();
    sequence_.clear();
    afterUpload_ = nullptr;
    if (active_) {
        active_ = nullptr;
        emit activeChanged();
    }
    fleet_.clear();
    inspector_.clear();
    canSend_ = false;
    linkKind_.clear();
    linkState_ = QStringLiteral("offline");
    linkDetail_.clear();
    recordingPath_.clear();
    frameRate_ = byteRate_ = 0;
    latP50_ = latP99_ = latMax_ = -1;
    if (transferBusy_) {
        transferBusy_ = false;
        transferText_.clear();
        emit transferChanged();
    }
    emit linkChanged();
    emit statsChanged();
}

void GcsController::onLinkState(const QString& state, const QString& detail) {
    if (sender() != link_) return;  // a late signal from a link that has been replaced
    linkState_ = state;
    if (!detail.isEmpty()) linkDetail_ = detail;
    if (state == QLatin1String("error")) {
        say(3, detail);
    } else if (state == QLatin1String("online")) {
        say(6, detail);
    }
    emit linkChanged();
}

void GcsController::setReplaySpeed(double speed) {
    replaySpeed_ = std::fmin(std::fmax(speed, 0.25), 32.0);
    if (replay_) replay_->speed.store(replaySpeed_);
    emit replayChanged();
}

void GcsController::toggleReplayPause() {
    replayPaused_ = !replayPaused_;
    if (replay_) replay_->paused.store(replayPaused_);
    emit replayChanged();
}

void GcsController::restartReplay() {
    if (!replay_) return;
    replay_->restartRequested.store(true);
    for (Vehicle* v : fleet_.vehicles()) v->clearTrail();
}

// ---- the 30 Hz UI poll -----------------------------------------------------------------------------

void GcsController::onDispatcherFrame(const Frame& f) {
    // Runs on the engine's dispatcher thread for every frame. Only the handful of message types
    // the UI reacts to are forwarded, by value, through a wait-free ring: no allocation, no
    // queued signal per frame, no lock shared with the GUI.
    switch (f.msgid) {
        case Statustext::kId:
        case CommandAck::kId:
        case MissionItemReached::kId:
        case MissionRequestInt::kId:
        case MissionRequest::kId:
        case MissionAck::kId:
        case MissionCount::kId:
        case MissionItemInt::kId:
            if (Frame* slot = events_.try_begin_push()) {
                *slot = f;
                events_.commit_push();
            } else {
                eventsDropped_.fetch_add(1, std::memory_order_relaxed);
            }
            break;
        default:
            break;
    }
}

void GcsController::poll() {
    if (!pipeline_) return;
    QElapsedTimer cost;
    cost.start();
    const double t = now();

    // 1. Events forwarded by the dispatcher thread.
    while (Frame* f = events_.front()) {
        handleEvent(*f, t);
        events_.pop();
    }

    // 2. Fleet: one consistent snapshot per vehicle, taken without a lock.
    const te::VehicleRegistry& registry = pipeline_->vehicles();
    const std::uint64_t now_ns = te::Pipeline::now_ns();
    const std::size_t n = registry.count();
    for (std::size_t i = 0; i < n; ++i) {
        const te::VehicleState s = registry.snapshot(i);
        Vehicle* v = fleet_.find(s.sysid);
        if (v == nullptr) {
            v = fleet_.add(s.sysid);
            connect(v, &Vehicle::event, this, [this, v](int severity, const QString& text) { say(severity, text, v); });
            say(6, QStringLiteral("Vehicle %1 discovered").arg(s.sysid), v);
        }
        v->apply(s, now_ns, t);
        if (!active_) {
            active_ = v;
            emit activeChanged();
        }
    }

    // 3. Protocol state machines.
    updateTransfer(t);
    for (qsizetype i = pending_.size() - 1; i >= 0; --i) {
        Pending& p = pending_[i];
        if (t - p.sentAt < kCommandTimeoutS) continue;
        if (p.tries >= kCommandTries) {
            const Pending lost = p;
            pending_.removeAt(i);
            commandResult(lost, -1);
        } else {
            ++p.tries;
            p.sentAt = t;
            send(p.make());
        }
    }

    // 4. Replay position.
    if (replay_) {
        const double pos = replay_->position.load();
        if (pos != replayPosition_) {
            replayPosition_ = pos;
            replaySeconds_ = replay_->seconds.load();
            replayDuration_ = replay_->duration.load();
            emit replayChanged();
        }
    }

    pollCostNs_ += static_cast<double>(cost.nsecsElapsed());
    ++pollCount_;
}

void GcsController::slowTick() {
    if (!pipeline_) return;
    const double t = now();
    const te::PipelineStats s = pipeline_->stats();
    const double dt = t - lastStatsT_;
    if (dt > 0.2) {
        frameRate_ = static_cast<double>(s.frames_dispatched - lastFrames_) / dt;
        byteRate_ = static_cast<double>(s.bytes_in - lastBytes_) / dt;
        lastFrames_ = s.frames_dispatched;
        lastBytes_ = s.bytes_in;
        lastStatsT_ = t;
    }
    totalFrames_ = static_cast<double>(s.frames_dispatched);
    crcErrors_ = static_cast<double>(s.crc_errors);
    droppedChunks_ = static_cast<double>(s.chunks_dropped);
    logRecords_ = static_cast<double>(s.log_records);
    const te::LatencyHistogram& h = pipeline_->latency();
    if (h.count() != 0) {
        latP50_ = static_cast<double>(h.percentile(0.50)) / 1e3;
        latP99_ = static_cast<double>(h.percentile(0.99)) / 1e3;
        latMax_ = static_cast<double>(h.max()) / 1e3;
    }
    if (pollCount_ > 0) {
        uiFrameMs_ = pollCostNs_ / pollCount_ / 1e6;
        pollCostNs_ = 0;
        pollCount_ = 0;
    }
    emit statsChanged();
    inspector_.refresh(pipeline_->msg_stats(), t);

    if (canCommand()) {
        send(enc_.heartbeat());  // a ground station announces itself once a second
        // Ask each newly discovered vehicle for its telemetry streams (ArduPilot convention).
        const QList<Vehicle*>& vehicles = fleet_.vehicles();
        for (; streamsRequested_ < vehicles.size(); ++streamsRequested_) {
            const auto id = static_cast<std::uint8_t>(vehicles.at(streamsRequested_)->sysid());
            send(enc_.request_data_stream(id, MAV_DATA_STREAM_ALL, 4));
            send(enc_.request_data_stream(id, MAV_DATA_STREAM_EXTRA1, 15));   // attitude
            send(enc_.request_data_stream(id, MAV_DATA_STREAM_POSITION, 8));
            send(enc_.request_message(id, HomePosition::kId));
        }
    }
}

void GcsController::handleEvent(const Frame& f, double t) {
    Vehicle* v = fleet_.find(f.sysid);
    switch (f.msgid) {
        case Statustext::kId: {
            Statustext m;
            if (decode(f, m)) say(m.severity, QString::fromStdString(m.text_str()), v);
            break;
        }
        case CommandAck::kId: {
            CommandAck m;
            if (!decode(f, m)) break;
            if (m.result == MAV_RESULT_IN_PROGRESS) break;
            for (qsizetype i = 0; i < pending_.size(); ++i) {
                if (pending_[i].sysid == f.sysid && pending_[i].command == m.command) {
                    const Pending done = pending_[i];
                    pending_.removeAt(i);
                    commandResult(done, m.result);
                    break;
                }
            }
            break;
        }
        case MissionItemReached::kId: {
            MissionItemReached m;
            if (decode(f, m)) say(6, QStringLiteral("Reached mission item %1").arg(m.seq), v);
            break;
        }
        default:  // mission protocol
            if (transfer_) transfer_->on_frame(f, t);
            break;
    }
}

void GcsController::send(const te::gcs::Bytes& bytes) {
    if (!link_ || !canSend_) return;
    const QByteArray data(reinterpret_cast<const char*>(bytes.data()), static_cast<qsizetype>(bytes.size()));
    Link* link = link_;
    QMetaObject::invokeMethod(link, [link, data] { link->write(data); }, Qt::QueuedConnection);
}

void GcsController::say(int severity, const QString& text, Vehicle* v) {
    if (text.isEmpty()) return;
    log_.add(severity, v ? v->callsign() : QStringLiteral("GCS"), text, v ? v->color().name() : QString());
}

// ---- commands --------------------------------------------------------------------------------------

Vehicle* GcsController::commandable(const char* what, int sysid) {
    Vehicle* v = sysid > 0 ? fleet_.find(sysid) : active_.data();
    if (!v) {
        say(4, QStringLiteral("%1: no vehicle selected").arg(QLatin1String(what)));
        return nullptr;
    }
    if (!canCommand()) {
        say(4, linkKind_ == QLatin1String("replay") ? QStringLiteral("%1: commands are disabled during log replay").arg(QLatin1String(what))
                                                    : QStringLiteral("%1: link is not connected").arg(QLatin1String(what)));
        return nullptr;
    }
    return v;
}

void GcsController::command(Vehicle* v, const QString& label, quint16 ackCommand, std::function<te::gcs::Bytes()> make) {
    Pending p;
    p.sysid = v->sysid();
    p.command = ackCommand;
    p.label = label;
    p.make = std::move(make);
    p.sentAt = now();
    p.tries = 1;
    send(p.make());
    // A newer command of the same kind replaces an unacknowledged older one.
    for (qsizetype i = 0; i < pending_.size(); ++i) {
        if (pending_[i].sysid == p.sysid && pending_[i].command == p.command) {
            pending_.removeAt(i);
            break;
        }
    }
    pending_.append(p);
}

void GcsController::commandResult(const Pending& p, int result) {
    Vehicle* v = fleet_.find(p.sysid);
    const bool partOfSequence = sequenceWaiting_ && p.sysid == sequenceSysid_ && sequenceIndex_ < sequence_.size() &&
                                sequence_[sequenceIndex_].command == p.command;
    if (result == MAV_RESULT_ACCEPTED) {
        say(6, QStringLiteral("%1: accepted").arg(p.label), v);
        emit toast(6, QStringLiteral("%1 %2: accepted").arg(v ? v->callsign() : QString(), p.label));
        if (partOfSequence) {
            ++sequenceIndex_;
            sequenceWaiting_ = false;
            advanceSequence();
        }
    } else {
        const QString why = result < 0 ? QStringLiteral("no acknowledgement after %1 attempts").arg(kCommandTries) : QLatin1String(resultName(result));
        say(3, QStringLiteral("%1: %2").arg(p.label, why), v);
        if (partOfSequence) {
            sequence_.clear();
            sequenceWaiting_ = false;
        }
    }
}

void GcsController::runSequence(Vehicle* v, std::vector<Step> steps) {
    sequence_ = std::move(steps);
    sequenceIndex_ = 0;
    sequenceSysid_ = v->sysid();
    sequenceWaiting_ = false;
    advanceSequence();
}

void GcsController::advanceSequence() {
    Vehicle* v = fleet_.find(sequenceSysid_);
    while (v && sequenceIndex_ < sequence_.size()) {
        const Step& step = sequence_[sequenceIndex_];
        if (step.skipIf && step.skipIf()) {
            ++sequenceIndex_;
            continue;
        }
        sequenceWaiting_ = true;
        command(v, step.label, step.command, step.make);
        return;
    }
    sequence_.clear();
    sequenceWaiting_ = false;
}

void GcsController::select(int sysid) {
    Vehicle* v = fleet_.find(sysid);
    if (v == nullptr || v == active_) return;
    active_ = v;
    emit activeChanged();
}

void GcsController::arm(int sysid) {
    Vehicle* v = commandable("Arm", sysid);
    if (!v) return;
    const auto id = static_cast<std::uint8_t>(v->sysid());
    std::vector<Step> steps;
    if (v->isCopter()) {
        // ArduCopter only arms in a mode that does not need pilot throttle input from here.
        steps.push_back({QStringLiteral("Mode GUIDED"), MAV_CMD_DO_SET_MODE, [this, id] { return enc_.set_mode(id, COPTER_MODE_GUIDED); },
                         [v] { return v->modeName() == QLatin1String("GUIDED"); }});
    }
    steps.push_back({QStringLiteral("Arm"), MAV_CMD_COMPONENT_ARM_DISARM, [this, id] { return enc_.arm(id, true); }, nullptr});
    runSequence(v, std::move(steps));
}

void GcsController::disarm(int sysid) {
    Vehicle* v = commandable("Disarm", sysid);
    if (!v) return;
    const auto id = static_cast<std::uint8_t>(v->sysid());
    command(v, QStringLiteral("Disarm"), MAV_CMD_COMPONENT_ARM_DISARM, [this, id] { return enc_.arm(id, false); });
}

void GcsController::takeoff(double altitude, int sysid) {
    Vehicle* v = commandable("Take-off", sysid);
    if (!v) return;
    if (!v->isCopter()) {
        say(4, QStringLiteral("Take-off: only available for multirotors"), v);
        return;
    }
    const auto id = static_cast<std::uint8_t>(v->sysid());
    const auto alt = static_cast<float>(std::fmin(std::fmax(altitude, 2.0), 120.0));
    runSequence(v, {
        {QStringLiteral("Mode GUIDED"), MAV_CMD_DO_SET_MODE, [this, id] { return enc_.set_mode(id, COPTER_MODE_GUIDED); },
         [v] { return v->modeName() == QLatin1String("GUIDED"); }},
        {QStringLiteral("Arm"), MAV_CMD_COMPONENT_ARM_DISARM, [this, id] { return enc_.arm(id, true); }, [v] { return v->armed(); }},
        {QStringLiteral("Take-off to %1 m").arg(alt, 0, 'f', 0), MAV_CMD_NAV_TAKEOFF, [this, id, alt] { return enc_.takeoff(id, alt); }, nullptr},
    });
}

void GcsController::setMode(const QString& name, int sysid) {
    Vehicle* v = commandable("Mode", sysid);
    if (!v) return;
    const std::uint32_t number = v->modeNumber(name);
    if (number == 0xFFFFFFFFu) return;
    const auto id = static_cast<std::uint8_t>(v->sysid());
    command(v, QStringLiteral("Mode %1").arg(name), MAV_CMD_DO_SET_MODE, [this, id, number] { return enc_.set_mode(id, number); });
}

void GcsController::land(int sysid) {
    Vehicle* v = sysid > 0 ? fleet_.find(sysid) : active_.data();
    if (v && !v->isCopter()) {
        say(4, QStringLiteral("Land: use RTL for fixed-wing vehicles"), v);
        return;
    }
    setMode(QStringLiteral("LAND"), sysid);
}

void GcsController::returnToLaunch(int sysid) { setMode(QStringLiteral("RTL"), sysid); }

void GcsController::hold(int sysid) {
    Vehicle* v = sysid > 0 ? fleet_.find(sysid) : active_.data();
    if (!v) return;
    setMode(v->isCopter() ? QStringLiteral("BRAKE") : QStringLiteral("LOITER"), sysid);
}

void GcsController::flyTo(double lat, double lon, int sysid) {
    Vehicle* v = commandable("Fly here", sysid);
    if (!v) return;
    if (!v->flying()) {
        say(4, QStringLiteral("Fly here: the vehicle is not flying"), v);
        return;
    }
    const auto id = static_cast<std::uint8_t>(v->sysid());
    const auto alt = static_cast<float>(v->altRel());
    v->setTarget(lat, lon);
    // DO_REPOSITION works for copters and planes and switches the vehicle to GUIDED itself.
    command(v, QStringLiteral("Fly here"), MAV_CMD_DO_REPOSITION, [this, id, lat, lon, alt] { return enc_.reposition(id, lat, lon, alt); });
}

// ---- mission ---------------------------------------------------------------------------------------

void GcsController::uploadMission(int sysid) {
    Vehicle* v = commandable("Upload", sysid);
    if (!v || !transfer_) return;
    if (transfer_->busy()) return;
    if (mission_.count() == 0) {
        say(4, QStringLiteral("Upload: the plan is empty"));
        return;
    }
    if (!v->hasHome()) {
        say(4, QStringLiteral("Upload: the vehicle has no home position yet"), v);
        return;
    }
    if (v->isCopter() && !mission_.startsWithTakeoff()) {
        mission_.prependTakeoff();
        say(5, QStringLiteral("Take-off added as the first mission item"), v);
    }
    transferIsUpload_ = true;
    transfer_->start_upload(static_cast<std::uint8_t>(v->sysid()), mission_.toItems(v->homeLat(), v->homeLon()), now());
    updateTransfer(now());
}

void GcsController::downloadMission(int sysid) {
    Vehicle* v = commandable("Download", sysid);
    if (!v || !transfer_ || transfer_->busy()) return;
    transferIsUpload_ = false;
    transfer_->start_download(static_cast<std::uint8_t>(v->sysid()), now());
    updateTransfer(now());
}

void GcsController::cancelTransfer() {
    if (transfer_) transfer_->cancel();
}

void GcsController::startMission(int sysid) {
    Vehicle* v = commandable("Start mission", sysid);
    if (!v) return;
    const auto id = static_cast<std::uint8_t>(v->sysid());
    if (!v->isCopter() || v->flying()) {
        setMode(QStringLiteral("AUTO"), v->sysid());
        return;
    }
    runSequence(v, {
        {QStringLiteral("Mode GUIDED"), MAV_CMD_DO_SET_MODE, [this, id] { return enc_.set_mode(id, COPTER_MODE_GUIDED); },
         [v] { return v->modeName() == QLatin1String("GUIDED"); }},
        {QStringLiteral("Arm"), MAV_CMD_COMPONENT_ARM_DISARM, [this, id] { return enc_.arm(id, true); }, [v] { return v->armed(); }},
        {QStringLiteral("Start mission"), MAV_CMD_MISSION_START, [this, id] { return enc_.mission_start(id); }, nullptr},
    });
}

void GcsController::updateTransfer(double t) {
    if (!transfer_) return;
    const bool wasBusy = transfer_->busy();
    if (wasBusy) transfer_->tick(t);
    using State = te::gcs::MissionTransfer::State;
    const State state = transfer_->state();
    const bool busy = transfer_->busy();
    const double progress = transfer_->progress();
    QString text;
    if (busy) {
        text = transfer_->verifying() ? QStringLiteral("Verifying upload by read-back")
                                      : (transferIsUpload_ ? QStringLiteral("Uploading mission") : QStringLiteral("Downloading mission"));
    }
    if (busy != transferBusy_ || progress != transferProgress_ || text != transferText_) {
        const bool finished = transferBusy_ && !busy;
        transferBusy_ = busy;
        transferProgress_ = progress;
        transferText_ = text;
        emit transferChanged();
        if (finished) {
            Vehicle* v = fleet_.find(transfer_->target());
            if (state == State::Done) {
                if (transferIsUpload_) {
                    mission_.setClean();
                    say(6, QStringLiteral("Mission uploaded: %1 items").arg(transfer_->items().size() - 1), v);
                    emit toast(6, QStringLiteral("Mission uploaded"));
                    if (afterUpload_) {
                        auto next = std::move(afterUpload_);
                        afterUpload_ = nullptr;
                        next();
                    }
                } else {
                    mission_.fromItems(transfer_->items());
                    say(6, QStringLiteral("Mission downloaded: %1 items").arg(mission_.count()), v);
                    emit toast(6, QStringLiteral("Mission downloaded"));
                }
            } else {
                afterUpload_ = nullptr;
                say(3, QStringLiteral("Mission transfer failed: %1").arg(QLatin1String(transfer_->error())), v);
            }
        }
    }
}

// ---- demo scenario ---------------------------------------------------------------------------------

void GcsController::runDemo() {
    if (linkKind_ != QLatin1String("sim")) return;
    Vehicle* alpha = fleet_.find(1);
    Vehicle* charlie = fleet_.find(3);
    if (!alpha || !alpha->hasHome() || !charlie || !charlie->hasHome()) {
        QTimer::singleShot(300, this, &GcsController::runDemo);  // wait until the fleet has reported in
        return;
    }
    // ALPHA: survey a field north-east of its home, planned with the same model the UI edits.
    const te::geo::LatLon home{alpha->homeLat(), alpha->homeLon()};
    mission_.clear();
    mission_.clearSurvey();
    mission_.setDefaultAltitude(30.0);
    const te::geo::Vec2 corners[] = {{70.0, 40.0}, {330.0, 70.0}, {350.0, 250.0}, {60.0, 230.0}};
    for (const te::geo::Vec2& c : corners) {
        const te::geo::LatLon p = te::geo::from_local(home, c);
        mission_.addSurveyVertex(p.lat, p.lon);
    }
    mission_.generateSurvey(40.0, 90.0, true);
    select(1);
    afterUpload_ = [this] {
        startMission(1);
        // CHARLIE: take off, then go and hold a point west of the field.
        QTimer::singleShot(1500, this, [this] { takeoff(25.0, 3); });
        QTimer::singleShot(15500, this, [this] {
            Vehicle* c = fleet_.find(3);
            if (!c || !c->flying()) return;
            const te::geo::LatLon target = te::geo::from_local({c->homeLat(), c->homeLon()}, {280.0, 170.0});  // east, north
            flyTo(target.lat, target.lon, 3);
        });
    };
    uploadMission(1);
}
