#pragma once
// Vehicle: the QML-facing view of one vehicle.
//
// The telemetry engine updates vehicle state hundreds of times per second on its own threads.
// The UI does not need (and must not pay for) every update: the controller takes a lock-free
// snapshot of each vehicle at display rate and hands it to Vehicle::apply(), which compares it
// with what QML already knows and emits one change signal per *group* of properties that really
// changed. Bindings therefore re-evaluate at most 30 times a second, and only where needed.

#include <QColor>
#include <QList>
#include <QObject>
#include <QPointF>
#include <QString>
#include <QStringList>
#include <QtQml/qqmlregistration.h>

#include <cstdint>
#include <vector>

#include "te/timeseries.hpp"
#include "te/vehicle_state.hpp"

class Vehicle : public QObject {
    Q_OBJECT
    QML_ELEMENT
    QML_UNCREATABLE("Vehicles are created by the controller")

    Q_PROPERTY(int sysid READ sysid CONSTANT)
    Q_PROPERTY(QColor color READ color CONSTANT)
    Q_PROPERTY(QString callsign READ callsign CONSTANT)

    // identity / status
    Q_PROPERTY(QString typeName READ typeName NOTIFY statusChanged)
    Q_PROPERTY(bool isCopter READ isCopter NOTIFY statusChanged)
    Q_PROPERTY(QString modeName READ modeName NOTIFY statusChanged)
    Q_PROPERTY(QStringList modes READ modes NOTIFY statusChanged)
    Q_PROPERTY(bool armed READ armed NOTIFY statusChanged)
    Q_PROPERTY(bool flying READ flying NOTIFY statusChanged)
    Q_PROPERTY(bool online READ online NOTIFY statusChanged)
    Q_PROPERTY(QString stateText READ stateText NOTIFY statusChanged)

    // position
    Q_PROPERTY(bool hasPosition READ hasPosition NOTIFY positionChanged)
    Q_PROPERTY(double lat READ lat NOTIFY positionChanged)
    Q_PROPERTY(double lon READ lon NOTIFY positionChanged)
    Q_PROPERTY(double altRel READ altRel NOTIFY positionChanged)
    Q_PROPERTY(double altMsl READ altMsl NOTIFY positionChanged)
    Q_PROPERTY(double heading READ heading NOTIFY positionChanged)
    Q_PROPERTY(double distanceHome READ distanceHome NOTIFY positionChanged)

    // attitude (degrees)
    Q_PROPERTY(double roll READ roll NOTIFY attitudeChanged)
    Q_PROPERTY(double pitch READ pitch NOTIFY attitudeChanged)

    // flight data
    Q_PROPERTY(double groundSpeed READ groundSpeed NOTIFY flightDataChanged)
    Q_PROPERTY(double airSpeed READ airSpeed NOTIFY flightDataChanged)
    Q_PROPERTY(double climb READ climb NOTIFY flightDataChanged)
    Q_PROPERTY(double throttle READ throttle NOTIFY flightDataChanged)
    Q_PROPERTY(double wpDistance READ wpDistance NOTIFY flightDataChanged)
    Q_PROPERTY(int missionSeq READ missionSeq NOTIFY flightDataChanged)
    Q_PROPERTY(int missionTotal READ missionTotal NOTIFY flightDataChanged)

    // power / sensors / link
    Q_PROPERTY(int batteryPct READ batteryPct NOTIFY systemChanged)
    Q_PROPERTY(double batteryVoltage READ batteryVoltage NOTIFY systemChanged)
    Q_PROPERTY(double batteryCurrent READ batteryCurrent NOTIFY systemChanged)
    Q_PROPERTY(int satellites READ satellites NOTIFY systemChanged)
    Q_PROPERTY(QString gpsFixText READ gpsFixText NOTIFY systemChanged)
    Q_PROPERTY(double hdop READ hdop NOTIFY systemChanged)
    Q_PROPERTY(double lossPct READ lossPct NOTIFY systemChanged)
    Q_PROPERTY(double messageRate READ messageRate NOTIFY systemChanged)

    // home
    Q_PROPERTY(bool hasHome READ hasHome NOTIFY homeChanged)
    Q_PROPERTY(double homeLat READ homeLat NOTIFY homeChanged)
    Q_PROPERTY(double homeLon READ homeLon NOTIFY homeChanged)

    // guided target ("fly here"), set by the controller
    Q_PROPERTY(bool hasTarget READ hasTarget NOTIFY targetChanged)
    Q_PROPERTY(double targetLat READ targetLat NOTIFY targetChanged)
    Q_PROPERTY(double targetLon READ targetLon NOTIFY targetChanged)

    // history for the map trail and the charts
    Q_PROPERTY(QList<QPointF> trail READ trail NOTIFY trailChanged)
    Q_PROPERTY(QList<QPointF> altHistory READ altHistory NOTIFY historyChanged)
    Q_PROPERTY(QList<QPointF> speedHistory READ speedHistory NOTIFY historyChanged)
    Q_PROPERTY(QList<QPointF> batteryHistory READ batteryHistory NOTIFY historyChanged)
    Q_PROPERTY(double flightDistance READ flightDistance NOTIFY trailChanged)
    Q_PROPERTY(int flightSeconds READ flightSeconds NOTIFY historyChanged)

public:
    Vehicle(int sysid, int fleetIndex, QObject* parent = nullptr);

    /// Applies a fresh snapshot (GUI thread). `now_ns` is the pipeline clock; `t_s` the UI clock.
    void apply(const te::VehicleState& s, std::uint64_t now_ns, double t_s);

    const te::VehicleState& state() const { return s_; }
    std::uint32_t modeNumber(const QString& name) const;
    void setTarget(double lat, double lon);
    void clearTarget();
    Q_INVOKABLE void clearTrail();

    int sysid() const { return sysid_; }
    QColor color() const { return color_; }
    QString callsign() const { return callsign_; }
    QString typeName() const { return typeName_; }
    bool isCopter() const { return isCopter_; }
    QString modeName() const { return modeName_; }
    QStringList modes() const;
    bool armed() const { return s_.armed; }
    bool flying() const { return flying_; }
    bool online() const { return online_; }
    QString stateText() const;
    bool hasPosition() const { return s_.has(te::VehicleState::kPosition); }
    double lat() const { return s_.lat_deg; }
    double lon() const { return s_.lon_deg; }
    double altRel() const { return s_.alt_rel_m; }
    double altMsl() const { return s_.alt_msl_m; }
    double heading() const { return s_.heading_deg; }
    double distanceHome() const { return distanceHome_; }
    double roll() const { return rollDeg_; }
    double pitch() const { return pitchDeg_; }
    double groundSpeed() const { return s_.groundspeed; }
    double airSpeed() const { return s_.airspeed; }
    double climb() const { return s_.climb; }
    double throttle() const { return s_.throttle; }
    double wpDistance() const { return s_.wp_dist_m; }
    int missionSeq() const { return s_.mission_seq; }
    int missionTotal() const { return s_.mission_total; }
    int batteryPct() const { return s_.battery_remaining; }
    double batteryVoltage() const { return s_.battery_voltage; }
    double batteryCurrent() const { return s_.battery_current; }
    int satellites() const { return s_.satellites; }
    QString gpsFixText() const;
    double hdop() const { return s_.hdop; }
    double lossPct() const { return s_.loss_pct(); }
    double messageRate() const { return messageRate_; }
    bool hasHome() const { return s_.has(te::VehicleState::kHome); }
    double homeLat() const { return s_.home_lat_deg; }
    double homeLon() const { return s_.home_lon_deg; }
    bool hasTarget() const { return hasTarget_; }
    double targetLat() const { return targetLat_; }
    double targetLon() const { return targetLon_; }
    QList<QPointF> trail() const { return trail_; }
    QList<QPointF> altHistory() const { return altHistory_; }
    QList<QPointF> speedHistory() const { return speedHistory_; }
    QList<QPointF> batteryHistory() const { return batteryHistory_; }
    double flightDistance() const { return flightDistance_; }
    int flightSeconds() const { return static_cast<int>(flightSeconds_); }

signals:
    void statusChanged();
    void positionChanged();
    void attitudeChanged();
    void flightDataChanged();
    void systemChanged();
    void homeChanged();
    void targetChanged();
    void trailChanged();
    void historyChanged();
    /// Edge-triggered events worth a line in the event log.
    void event(int severity, const QString& text);

private:
    void appendTrail(double t_s);
    void sampleHistory(double t_s);
    static QList<QPointF> downsample(const te::RingHistory<te::Sample>& h, std::size_t points);

    const int sysid_;
    const QColor color_;
    const QString callsign_;
    te::VehicleState s_;
    bool first_ = true;

    QString typeName_ = QStringLiteral("Vehicle");
    QString modeName_ = QStringLiteral("-");
    bool isCopter_ = true;
    bool flying_ = false;
    bool online_ = false;
    double rollDeg_ = 0.0, pitchDeg_ = 0.0;
    double distanceHome_ = 0.0;
    double messageRate_ = 0.0;
    std::uint64_t rateCount_ = 0;
    double rateTime_ = 0.0;

    bool hasTarget_ = false;
    double targetLat_ = 0.0, targetLon_ = 0.0;

    // trail: (lon, lat) pairs; simplified in place with Ramer-Douglas-Peucker when it grows
    QList<QPointF> trail_;
    double lastTrailLat_ = 0.0, lastTrailLon_ = 0.0;
    double lastTrailEmit_ = 0.0;
    bool trailDirty_ = false;
    double flightDistance_ = 0.0;

    // chart history, sampled at 5 Hz, 20 minutes deep
    te::RingHistory<te::Sample> alt_{6000}, speed_{6000}, battery_{6000};
    QList<QPointF> altHistory_, speedHistory_, batteryHistory_;
    double lastSample_ = -1.0;
    double lastHistoryEmit_ = 0.0;
    double flightSeconds_ = 0.0;
    double lastFlightTick_ = -1.0;
};
