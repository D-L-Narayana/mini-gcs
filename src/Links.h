#pragma once
// Links: where bytes come from. Every link feeds the same te::Pipeline and exposes the same
// tiny interface, so the rest of the application cannot tell a radio from a simulator or a log.
//
// On desktop a link object lives in its own QThread (the "link thread" of the engine's design):
// socket notifications and timers run there and write straight into pipeline chunks. In the
// single-threaded WebAssembly build the same objects simply live on the main thread.

#include <QByteArray>
#include <QElapsedTimer>
#include <QObject>
#include <QString>
#include <QTimer>

#include <atomic>
#include <cstdint>
#include <memory>
#include <vector>

#include "te/pipeline.hpp"
#include "te/sim/sim_vehicle.hpp"
#include "te/tlog.hpp"

#ifndef Q_OS_WASM
#include <QHostAddress>
#include <QTcpSocket>
#include <QUdpSocket>
#endif

class Link : public QObject {
    Q_OBJECT
public:
    explicit Link(te::Pipeline* pipeline) : pipeline_(pipeline) {}
    ~Link() override = default;

    /// True if commands written to this link reach a vehicle (false for log replay).
    virtual bool canSend() const { return true; }

public slots:
    virtual void open() = 0;
    virtual void close() = 0;
    virtual void write(const QByteArray& bytes) = 0;

signals:
    /// state: "connecting", "online", "offline" or "error".
    void stateChanged(const QString& state, const QString& detail);

protected:
    te::Pipeline* const pipeline_;
};

/// Built-in simulator: a quadcopter and a loitering fixed-wing sharing one link.
class SimLink final : public Link {
    Q_OBJECT
public:
    explicit SimLink(te::Pipeline* pipeline);

public slots:
    void open() override;
    void close() override;
    void write(const QByteArray& bytes) override;

private:
    void step();
    te::sim::SimWorld world_;
    QTimer* timer_ = nullptr;
    QElapsedTimer clock_;
    double simTime_ = 0.0;
    std::vector<std::uint8_t> out_;
};

/// Plays a recorded telemetry log (.tlog) back through the pipeline at a chosen speed.
class ReplayLink final : public Link {
    Q_OBJECT
public:
    ReplayLink(te::Pipeline* pipeline, const QString& path);
    bool canSend() const override { return false; }

    // Shared with the GUI thread through atomics: no locks, no queued calls for a slider.
    std::atomic<double> speed{1.0};
    std::atomic<bool> paused{false};
    std::atomic<bool> restartRequested{false};
    std::atomic<double> position{0.0};   ///< 0..1
    std::atomic<double> seconds{0.0};    ///< log time played so far
    std::atomic<double> duration{0.0};   ///< total log time

public slots:
    void open() override;
    void close() override;
    void write(const QByteArray&) override {}

private:
    void step();
    void rewind();
    QString path_;
    te::TlogReader reader_;
    QTimer* timer_ = nullptr;
    QElapsedTimer clock_;
    qint64 lastTickNs_ = 0;
    double playhead_ = 0.0;            // seconds of log time
    std::uint64_t firstUs_ = 0;
    te::TlogReader::Record pending_{};
    bool havePending_ = false;
    bool finished_ = false;
};

#ifndef Q_OS_WASM
/// UDP: listens on a port and replies to whoever talks to us (SITL, MAVProxy, telemetry radios).
class UdpLink final : public Link {
    Q_OBJECT
public:
    UdpLink(te::Pipeline* pipeline, quint16 port) : Link(pipeline), port_(port) {}

public slots:
    void open() override;
    void close() override;
    void write(const QByteArray& bytes) override;

private:
    void onReadyRead();
    quint16 port_;
    QUdpSocket* socket_ = nullptr;
    QHostAddress peer_;
    quint16 peerPort_ = 0;
    bool announced_ = false;
};

/// TCP client, e.g. ArduPilot SITL on port 5760. Reconnects automatically.
class TcpLink final : public Link {
    Q_OBJECT
public:
    TcpLink(te::Pipeline* pipeline, QString host, quint16 port) : Link(pipeline), host_(std::move(host)), port_(port) {}

public slots:
    void open() override;
    void close() override;
    void write(const QByteArray& bytes) override;

private:
    void connectNow();
    void onReadyRead();
    QString host_;
    quint16 port_;
    QTcpSocket* socket_ = nullptr;
    QTimer* retry_ = nullptr;
    bool closing_ = false;
};
#endif
