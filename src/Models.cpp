#include "Models.h"

#include <algorithm>

#include "te/mavlink/msg_table.hpp"

// ---- FleetModel ------------------------------------------------------------------------------------

QVariant FleetModel::data(const QModelIndex& index, int role) const {
    if (!index.isValid() || index.row() >= vehicles_.size() || role != VehicleRole) return {};
    return QVariant::fromValue(vehicles_.at(index.row()));
}

Vehicle* FleetModel::add(int sysid) {
    beginInsertRows({}, vehicles_.size(), vehicles_.size());
    auto* v = new Vehicle(sysid, vehicles_.size(), this);
    vehicles_.append(v);
    endInsertRows();
    emit countChanged();
    return v;
}

Vehicle* FleetModel::find(int sysid) const {
    for (Vehicle* v : vehicles_) {
        if (v->sysid() == sysid) return v;
    }
    return nullptr;
}

void FleetModel::clear() {
    if (vehicles_.isEmpty()) return;
    beginResetModel();
    for (Vehicle* v : vehicles_) v->deleteLater();
    vehicles_.clear();
    endResetModel();
    emit countChanged();
}

// ---- EventLogModel ---------------------------------------------------------------------------------

QHash<int, QByteArray> EventLogModel::roleNames() const {
    return {{TimeRole, "time"}, {SeverityRole, "severity"}, {SourceRole, "source"}, {TextRole, "text"}, {ColorRole, "sourceColor"}};
}

QVariant EventLogModel::data(const QModelIndex& index, int role) const {
    if (!index.isValid() || index.row() >= entries_.size()) return {};
    const Entry& e = entries_.at(index.row());
    switch (role) {
        case TimeRole: return e.time;
        case SeverityRole: return e.severity;
        case SourceRole: return e.source;
        case TextRole: return e.text;
        case ColorRole: return e.color;
        default: return {};
    }
}

void EventLogModel::add(int severity, const QString& source, const QString& text, const QString& color) {
    beginInsertRows({}, 0, 0);
    entries_.prepend({QDateTime::currentDateTime().toString(QStringLiteral("HH:mm:ss")), severity, source, text, color});
    endInsertRows();
    if (entries_.size() > kMax) {
        beginRemoveRows({}, kMax, entries_.size() - 1);
        entries_.erase(entries_.begin() + kMax, entries_.end());
        endRemoveRows();
    }
    emit countChanged();
    if (severity <= 4) emit alert(severity, source.isEmpty() ? text : source + QStringLiteral(": ") + text);
}

void EventLogModel::clear() {
    if (entries_.isEmpty()) return;
    beginResetModel();
    entries_.clear();
    endResetModel();
    emit countChanged();
}

// ---- InspectorModel --------------------------------------------------------------------------------

QHash<int, QByteArray> InspectorModel::roleNames() const {
    return {{SysidRole, "sysid"}, {MsgIdRole, "msgid"}, {NameRole, "name"}, {CountRole, "count"}, {RateRole, "rate"}, {BytesRole, "bytes"}};
}

QVariant InspectorModel::data(const QModelIndex& index, int role) const {
    if (!index.isValid() || index.row() >= rows_.size()) return {};
    const Row& r = rows_.at(index.row());
    switch (role) {
        case SysidRole: return r.sysid;
        case MsgIdRole: return r.msgid;
        case NameRole: return r.name;
        case CountRole: return r.count;
        case RateRole: return r.rate;
        case BytesRole: return r.bytes;
        default: return {};
    }
}

void InspectorModel::refresh(const te::MsgStats& stats, double t_s) {
    scratch_.resize(te::MsgStats::kCapacity);
    const std::size_t n = stats.snapshot(scratch_.data(), scratch_.size());
    const double dt = t_s - lastTime_;
    QList<Row> rows;
    rows.reserve(static_cast<qsizetype>(n));
    QHash<quint64, quint64> counts;
    counts.reserve(static_cast<qsizetype>(n));
    for (std::size_t i = 0; i < n; ++i) {
        const te::MsgStats::Row& s = scratch_[i];
        const quint64 key = (static_cast<quint64>(s.sysid) << 32) | s.msgid;
        const te::mavlink::MsgEntry* entry = te::mavlink::find_msg_entry(s.msgid);
        const quint64 before = lastCount_.value(key, 0);
        const double rate = (lastTime_ > 0.0 && dt > 0.05 && s.count >= before) ? static_cast<double>(s.count - before) / dt : 0.0;
        rows.append({s.sysid, s.msgid, entry ? QString::fromLatin1(entry->name) : QStringLiteral("#%1").arg(s.msgid), s.count, s.bytes, rate});
        counts.insert(key, s.count);
    }
    std::sort(rows.begin(), rows.end(), [](const Row& a, const Row& b) {
        return a.sysid != b.sysid ? a.sysid < b.sysid : a.name < b.name;
    });
    lastCount_ = counts;
    lastTime_ = t_s;

    // Same set of streams as before (the common case): update in place so the view keeps its
    // scroll position and only repaints the numbers.
    bool sameShape = rows.size() == rows_.size();
    for (qsizetype i = 0; sameShape && i < rows.size(); ++i) {
        sameShape = rows[i].sysid == rows_[i].sysid && rows[i].msgid == rows_[i].msgid;
    }
    if (sameShape) {
        rows_ = rows;
        if (!rows_.isEmpty()) emit dataChanged(index(0), index(rows_.size() - 1), {CountRole, RateRole, BytesRole});
    } else {
        beginResetModel();
        rows_ = rows;
        endResetModel();
        emit countChanged();
    }
}

void InspectorModel::clear() {
    beginResetModel();
    rows_.clear();
    lastCount_.clear();
    lastTime_ = 0.0;
    endResetModel();
    emit countChanged();
}
