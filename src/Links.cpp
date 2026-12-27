#include "Links.h"

#include <QFile>

#include <algorithm>
#include <cstring>

// ---- SimLink ---------------------------------------------------------------------------------------

SimLink::SimLink(te::Pipeline* pipeline) : Link(pipeline) {
    te::sim::SimConfig copter;
    copter.sysid = 1;
    world_.add_vehicle(copter);

    te::sim::SimConfig plane;
    plane.sysid = 2;
    plane.airframe = te::sim::Airframe::Plane;
    plane.start_north_m = 420.0f;
    plane.start_east_m = -260.0f;
    plane.loiter_radius_m = 110.0f;
    plane.seed = 7;
    world_.add_vehicle(plane);

    te::sim::SimConfig copter2;
    copter2.sysid = 3;
    copter2.home = te::geo::from_local(copter.home, {-240.0, 130.0});
    copter2.heading_deg = 140.0f;
    copter2.seed = 11;
    world_.add_vehicle(copter2);
}

void SimLink::open() {
    timer_ = new QTimer(this);
    timer_->setTimerType(Qt::PreciseTimer);
    connect(timer_, &QTimer::timeout, this, &SimLink::step);
    clock_.start();
    timer_->start(10);
    emit stateChanged(QStringLiteral("online"), QStringLiteral("Built-in simulator: 2 copters, 1 fixed-wing"));
}

void SimLink::close() {
    if (timer_) timer_->stop();
    emit stateChanged(QStringLiteral("offline"), QString());
}

void SimLink::write(const QByteArray& bytes) {
    world_.feed(reinterpret_cast<const std::uint8_t*>(bytes.constData()), static_cast<std::size_t>(bytes.size()));
}

void SimLink::step() {
    // Step from the clock, not from the timer count: the model stays in real time even when a
    // timer tick is late (a busy main thread in the browser build, a coarse OS timer).
    const double dt = 0.02;
    const double target = static_cast<double>(clock_.nsecsElapsed()) * 1e-9;
    if (target - simTime_ > 1.0) simTime_ = target - 1.0;  // after a long stall, do not replay it all
    while (simTime_ + dt <= target) {
        world_.step(dt);
        simTime_ += dt;
        world_.drain(out_);
        if (!out_.empty()) pipeline_->push(out_.data(), out_.size());
    }
}

// ---- ReplayLink ------------------------------------------------------------------------------------

ReplayLink::ReplayLink(te::Pipeline* pipeline, const QString& path) : Link(pipeline), path_(path) {}

void ReplayLink::open() {
    QFile file(path_);
    if (!file.open(QIODevice::ReadOnly)) {
        emit stateChanged(QStringLiteral("error"), QStringLiteral("Cannot open %1").arg(path_));
        return;
    }
    const QByteArray bytes = file.readAll();
    if (!reader_.open_memory(reinterpret_cast<const std::uint8_t*>(bytes.constData()), static_cast<std::size_t>(bytes.size()))) {
        emit stateChanged(QStringLiteral("error"), QStringLiteral("Not a telemetry log: %1").arg(path_));
        return;
    }
    // One pass to find the time span.
    te::TlogReader::Record rec;
    std::uint64_t first = 0, last = 0, n = 0;
    while (reader_.next(rec)) {
        if (n++ == 0) first = rec.unix_time_us;
        last = rec.unix_time_us;
    }
    if (n == 0) {
        emit stateChanged(QStringLiteral("error"), QStringLiteral("Empty telemetry log"));
        return;
    }
    firstUs_ = first;
    duration.store(static_cast<double>(last - first) * 1e-6);
    rewind();

    timer_ = new QTimer(this);
    timer_->setTimerType(Qt::PreciseTimer);
    connect(timer_, &QTimer::timeout, this, &ReplayLink::step);
    clock_.start();
    lastTickNs_ = 0;
    timer_->start(10);
    emit stateChanged(QStringLiteral("online"),
                      QStringLiteral("Replay: %1 frames, %2 s").arg(n).arg(duration.load(), 0, 'f', 0));
}

void ReplayLink::rewind() {
    reader_.rewind();
    playhead_ = 0.0;
    havePending_ = false;
    finished_ = false;
    position.store(0.0);
    seconds.store(0.0);
}

void ReplayLink::close() {
    if (timer_) timer_->stop();
    emit stateChanged(QStringLiteral("offline"), QString());
}

void ReplayLink::step() {
    const qint64 now = clock_.nsecsElapsed();
    const double wall = static_cast<double>(now - lastTickNs_) * 1e-9;
    lastTickNs_ = now;
    if (restartRequested.exchange(false)) rewind();
    if (paused.load() || finished_) return;
    playhead_ += std::min(wall, 0.25) * speed.load();

    // Push every record whose timestamp is due. Records are handed to the pipeline exactly as a
    // radio would deliver them, so parsing, state tracking and statistics all run for real.
    for (;;) {
        if (!havePending_) {
            if (!reader_.next(pending_)) {
                finished_ = true;
                break;
            }
            havePending_ = true;
        }
        const double t = static_cast<double>(pending_.unix_time_us - firstUs_) * 1e-6;
        if (t > playhead_) break;
        pipeline_->push(pending_.data, pending_.len);
        havePending_ = false;
    }
    const double total = duration.load();
    seconds.store(std::min(playhead_, total));
    position.store(total > 0.0 ? std::min(playhead_ / total, 1.0) : 1.0);
}

#ifndef Q_OS_WASM
// ---- UdpLink ---------------------------------------------------------------------------------------

void UdpLink::open() {
    socket_ = new QUdpSocket(this);
    connect(socket_, &QUdpSocket::readyRead, this, &UdpLink::onReadyRead);
    if (!socket_->bind(QHostAddress::AnyIPv4, port_, QUdpSocket::ShareAddress | QUdpSocket::ReuseAddressHint)) {
        emit stateChanged(QStringLiteral("error"), QStringLiteral("UDP %1: %2").arg(port_).arg(socket_->errorString()));
        return;
    }
    emit stateChanged(QStringLiteral("connecting"), QStringLiteral("Listening on UDP %1").arg(port_));
}

void UdpLink::close() {
    if (socket_) socket_->close();
    emit stateChanged(QStringLiteral("offline"), QString());
}

void UdpLink::onReadyRead() {
    std::uint8_t scratch[2048];
    while (socket_->hasPendingDatagrams()) {
        // Receive straight into the next free chunk of the engine's ingress ring: no copy between
        // the socket and the parser thread. If the ring is full, the datagram is dropped here,
        // at the cheapest point, and counted.
        te::Chunk* chunk = pipeline_->begin_chunk();
        const qint64 n = socket_->readDatagram(reinterpret_cast<char*>(chunk ? chunk->data : scratch),
                                               chunk ? static_cast<qint64>(te::Chunk::kCapacity) : static_cast<qint64>(sizeof(scratch)),
                                               &peer_, &peerPort_);
        if (n <= 0) continue;
        if (chunk) {
            pipeline_->commit_chunk(static_cast<std::size_t>(n));
        } else {
            pipeline_->count_drop(static_cast<std::size_t>(n));
        }
        if (!announced_) {
            announced_ = true;
            emit stateChanged(QStringLiteral("online"), QStringLiteral("UDP %1, peer %2:%3").arg(port_).arg(peer_.toString()).arg(peerPort_));
        }
    }
}

void UdpLink::write(const QByteArray& bytes) {
    if (socket_ && peerPort_ != 0) socket_->writeDatagram(bytes, peer_, peerPort_);
}

// ---- TcpLink ---------------------------------------------------------------------------------------

void TcpLink::open() {
    socket_ = new QTcpSocket(this);
    socket_->setSocketOption(QAbstractSocket::LowDelayOption, 1);  // small latency-sensitive packets: no Nagle
    retry_ = new QTimer(this);
    retry_->setSingleShot(true);
    connect(retry_, &QTimer::timeout, this, &TcpLink::connectNow);
    connect(socket_, &QTcpSocket::readyRead, this, &TcpLink::onReadyRead);
    connect(socket_, &QTcpSocket::connected, this, [this] {
        emit stateChanged(QStringLiteral("online"), QStringLiteral("TCP %1:%2").arg(host_).arg(port_));
    });
    connect(socket_, &QTcpSocket::disconnected, this, [this] {
        if (closing_) return;
        emit stateChanged(QStringLiteral("connecting"), QStringLiteral("TCP %1:%2 closed, retrying").arg(host_).arg(port_));
        retry_->start(2000);
    });
    connect(socket_, &QTcpSocket::errorOccurred, this, [this](QAbstractSocket::SocketError) {
        if (closing_ || socket_->state() == QAbstractSocket::ConnectedState) return;
        emit stateChanged(QStringLiteral("connecting"), QStringLiteral("TCP %1:%2: %3, retrying").arg(host_).arg(port_).arg(socket_->errorString()));
        retry_->start(2000);
    });
    connectNow();
}

void TcpLink::connectNow() {
    if (closing_) return;
    emit stateChanged(QStringLiteral("connecting"), QStringLiteral("Connecting to %1:%2").arg(host_).arg(port_));
    socket_->abort();
    socket_->connectToHost(host_, port_);
}

void TcpLink::close() {
    closing_ = true;
    if (retry_) retry_->stop();
    if (socket_) socket_->abort();
    emit stateChanged(QStringLiteral("offline"), QString());
}

void TcpLink::onReadyRead() {
    std::uint8_t scratch[2048];
    while (socket_->bytesAvailable() > 0) {
        te::Chunk* chunk = pipeline_->begin_chunk();
        const qint64 n = socket_->read(reinterpret_cast<char*>(chunk ? chunk->data : scratch),
                                       chunk ? static_cast<qint64>(te::Chunk::kCapacity) : static_cast<qint64>(sizeof(scratch)));
        if (n <= 0) break;
        if (chunk) {
            pipeline_->commit_chunk(static_cast<std::size_t>(n));
        } else {
            pipeline_->count_drop(static_cast<std::size_t>(n));
        }
    }
}

void TcpLink::write(const QByteArray& bytes) {
    if (socket_ && socket_->state() == QAbstractSocket::ConnectedState) socket_->write(bytes);
}
#endif
