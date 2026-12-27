#pragma once
// List models exposed to QML: the fleet, the event log and the MAVLink inspector.

#include <QAbstractListModel>
#include <QDateTime>
#include <QHash>
#include <QList>
#include <QString>
#include <QtQml/qqmlregistration.h>

#include <cstdint>
#include <vector>

#include "Vehicle.h"
#include "te/msg_stats.hpp"

class FleetModel : public QAbstractListModel {
    Q_OBJECT
    QML_ELEMENT
    QML_UNCREATABLE("Owned by the controller")
    Q_PROPERTY(int count READ count NOTIFY countChanged)

public:
    enum Roles { VehicleRole = Qt::UserRole + 1 };
    using QAbstractListModel::QAbstractListModel;

    int rowCount(const QModelIndex& parent = QModelIndex()) const override { return parent.isValid() ? 0 : vehicles_.size(); }
    QVariant data(const QModelIndex& index, int role) const override;
    QHash<int, QByteArray> roleNames() const override { return {{VehicleRole, "vehicle"}}; }

    int count() const { return vehicles_.size(); }
    Vehicle* add(int sysid);
    Vehicle* find(int sysid) const;
    Q_INVOKABLE Vehicle* at(int row) const { return row >= 0 && row < vehicles_.size() ? vehicles_.at(row) : nullptr; }
    const QList<Vehicle*>& vehicles() const { return vehicles_; }
    void clear();

signals:
    void countChanged();

private:
    QList<Vehicle*> vehicles_;
};

/// Operator-facing event log: autopilot status texts, command results and local events.
class EventLogModel : public QAbstractListModel {
    Q_OBJECT
    QML_ELEMENT
    QML_UNCREATABLE("Owned by the controller")
    Q_PROPERTY(int count READ count NOTIFY countChanged)

public:
    enum Roles { TimeRole = Qt::UserRole + 1, SeverityRole, SourceRole, TextRole, ColorRole };
    using QAbstractListModel::QAbstractListModel;

    int rowCount(const QModelIndex& parent = QModelIndex()) const override { return parent.isValid() ? 0 : entries_.size(); }
    QVariant data(const QModelIndex& index, int role) const override;
    QHash<int, QByteArray> roleNames() const override;

    int count() const { return entries_.size(); }
    /// severity follows MAV_SEVERITY: 0 emergency .. 3 error, 4 warning, 5 notice, 6 info, 7 debug.
    void add(int severity, const QString& source, const QString& text, const QString& color = QString());
    Q_INVOKABLE void clear();

signals:
    void countChanged();
    /// Emitted for warnings and worse, so the UI can raise a toast.
    void alert(int severity, const QString& text);

private:
    struct Entry {
        QString time;
        int severity;
        QString source;
        QString text;
        QString color;
    };
    QList<Entry> entries_;  // newest first
    static constexpr int kMax = 400;
};

/// MAVLink inspector: one row per (system, message) with count and live rate.
class InspectorModel : public QAbstractListModel {
    Q_OBJECT
    QML_ELEMENT
    QML_UNCREATABLE("Owned by the controller")
    Q_PROPERTY(int count READ count NOTIFY countChanged)

public:
    enum Roles { SysidRole = Qt::UserRole + 1, MsgIdRole, NameRole, CountRole, RateRole, BytesRole };
    using QAbstractListModel::QAbstractListModel;

    int rowCount(const QModelIndex& parent = QModelIndex()) const override { return parent.isValid() ? 0 : rows_.size(); }
    QVariant data(const QModelIndex& index, int role) const override;
    QHash<int, QByteArray> roleNames() const override;

    int count() const { return rows_.size(); }
    /// Pulls a lock-free snapshot of the engine's counters; call about once a second.
    void refresh(const te::MsgStats& stats, double t_s);
    void clear();

signals:
    void countChanged();

private:
    struct Row {
        int sysid;
        quint32 msgid;
        QString name;
        quint64 count;
        quint64 bytes;
        double rate;
    };
    QList<Row> rows_;
    QHash<quint64, quint64> lastCount_;
    double lastTime_ = 0.0;
    std::vector<te::MsgStats::Row> scratch_;
};
