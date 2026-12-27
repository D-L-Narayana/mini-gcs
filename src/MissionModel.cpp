#include "MissionModel.h"

#include <cmath>

#include "te/geo.hpp"
#include "te/mavlink/generated/enums.hpp"

using te::MissionItem;
namespace mav = te::mavlink;

MissionModel::MissionModel(QObject* parent) : QAbstractListModel(parent) {}

QHash<int, QByteArray> MissionModel::roleNames() const {
    return {{CommandRole, "command"}, {NameRole, "name"},         {LatRole, "lat"},     {LonRole, "lon"},
            {AltRole, "alt"},         {HoldRole, "hold"},         {HasLocationRole, "hasLocation"}, {LabelRole, "label"}};
}

bool MissionModel::hasLocation(const MissionItem& it) {
    return it.command == mav::MAV_CMD_NAV_WAYPOINT || it.command == mav::MAV_CMD_NAV_LOITER_UNLIM ||
           it.command == mav::MAV_CMD_NAV_LOITER_TIME || (it.command == mav::MAV_CMD_NAV_LAND && (it.x != 0 || it.y != 0));
}

QString MissionModel::nameOf(const MissionItem& it) {
    switch (it.command) {
        case mav::MAV_CMD_NAV_WAYPOINT: return QStringLiteral("Waypoint");
        case mav::MAV_CMD_NAV_TAKEOFF: return QStringLiteral("Take-off");
        case mav::MAV_CMD_NAV_RETURN_TO_LAUNCH: return QStringLiteral("Return to launch");
        case mav::MAV_CMD_NAV_LAND: return QStringLiteral("Land");
        case mav::MAV_CMD_NAV_LOITER_UNLIM: return QStringLiteral("Loiter");
        case mav::MAV_CMD_NAV_LOITER_TIME: return QStringLiteral("Loiter (timed)");
        case mav::MAV_CMD_DO_CHANGE_SPEED: return QStringLiteral("Change speed");
        default: return QStringLiteral("Command %1").arg(it.command);
    }
}

QVariant MissionModel::data(const QModelIndex& index, int role) const {
    if (!index.isValid() || index.row() >= count()) return {};
    const MissionItem& it = items_[static_cast<std::size_t>(index.row())];
    switch (role) {
        case CommandRole: return it.command;
        case NameRole: return nameOf(it);
        case LatRole: return it.lat_deg();
        case LonRole: return it.lon_deg();
        case AltRole: return it.z;
        case HoldRole: return it.param1;
        case HasLocationRole: return hasLocation(it);
        case LabelRole: {
            switch (it.command) {
                case mav::MAV_CMD_NAV_TAKEOFF: return QStringLiteral("T");
                case mav::MAV_CMD_NAV_RETURN_TO_LAUNCH: return QStringLiteral("R");
                case mav::MAV_CMD_NAV_LAND: return QStringLiteral("L");
                default: return QString::number(index.row() + 1);
            }
        }
        default: return {};
    }
}

void MissionModel::rebuild(bool markDirty) {
    path_.clear();
    totalDistance_ = 0.0;
    te::geo::LatLon prev{};
    bool havePrev = false;
    for (const MissionItem& it : items_) {
        if (!hasLocation(it)) continue;
        const te::geo::LatLon p{it.lat_deg(), it.lon_deg()};
        path_.append(QPointF(p.lon, p.lat));
        if (havePrev) totalDistance_ += te::geo::distance_m(prev, p);
        prev = p;
        havePrev = true;
    }
    if (markDirty && !dirty_) {
        dirty_ = true;
        emit dirtyChanged();
    }
    emit changed();
}

void MissionModel::setDefaultAltitude(double alt) {
    alt = std::fmin(std::fmax(alt, 2.0), 500.0);
    if (alt == defaultAltitude_) return;
    defaultAltitude_ = alt;
    emit defaultAltitudeChanged();
}

void MissionModel::addWaypoint(double lat, double lon) {
    // Keep a trailing "return"/"land" last: new waypoints go in front of it.
    std::size_t pos = items_.size();
    if (!items_.empty() && (items_.back().command == mav::MAV_CMD_NAV_RETURN_TO_LAUNCH ||
                            (items_.back().command == mav::MAV_CMD_NAV_LAND && !hasLocation(items_.back())))) {
        pos = items_.size() - 1;
    }
    beginInsertRows({}, static_cast<int>(pos), static_cast<int>(pos));
    items_.insert(items_.begin() + static_cast<std::ptrdiff_t>(pos), MissionItem::waypoint(lat, lon, static_cast<float>(defaultAltitude_)));
    endInsertRows();
    if (pos + 1 < items_.size()) emit dataChanged(index(static_cast<int>(pos)), index(count() - 1));  // labels shift
    rebuild();
}

void MissionModel::addTakeoff() {
    if (startsWithTakeoff()) return;
    prependTakeoff();
}

void MissionModel::prependTakeoff() {
    beginInsertRows({}, 0, 0);
    items_.insert(items_.begin(), MissionItem::takeoff(static_cast<float>(defaultAltitude_)));
    endInsertRows();
    if (count() > 1) emit dataChanged(index(1), index(count() - 1));
    rebuild();
}

bool MissionModel::startsWithTakeoff() const { return !items_.empty() && items_.front().command == mav::MAV_CMD_NAV_TAKEOFF; }

void MissionModel::addReturn() {
    if (!items_.empty() && items_.back().command == mav::MAV_CMD_NAV_RETURN_TO_LAUNCH) return;
    beginInsertRows({}, count(), count());
    items_.push_back(MissionItem::return_to_launch());
    endInsertRows();
    rebuild();
}

void MissionModel::addLand() {
    if (!items_.empty() && items_.back().command == mav::MAV_CMD_NAV_LAND) return;
    beginInsertRows({}, count(), count());
    items_.push_back(MissionItem::land());
    endInsertRows();
    rebuild();
}

void MissionModel::removeAt(int row) {
    if (row < 0 || row >= count()) return;
    beginRemoveRows({}, row, row);
    items_.erase(items_.begin() + row);
    endRemoveRows();
    if (row < count()) emit dataChanged(index(row), index(count() - 1));
    rebuild();
}

void MissionModel::moveWaypoint(int row, double lat, double lon) {
    if (row < 0 || row >= count()) return;
    MissionItem& it = items_[static_cast<std::size_t>(row)];
    if (!hasLocation(it)) return;
    it.x = static_cast<std::int32_t>(std::lround(lat * 1e7));
    it.y = static_cast<std::int32_t>(std::lround(lon * 1e7));
    emit dataChanged(index(row), index(row), {LatRole, LonRole});
    rebuild();
}

void MissionModel::setAltitude(int row, double alt) {
    if (row < 0 || row >= count()) return;
    MissionItem& it = items_[static_cast<std::size_t>(row)];
    alt = std::fmin(std::fmax(alt, 0.0), 500.0);
    if (static_cast<double>(it.z) == alt) return;
    it.z = static_cast<float>(alt);
    emit dataChanged(index(row), index(row), {AltRole});
    rebuild();
}

void MissionModel::clear() {
    if (items_.empty()) return;
    beginResetModel();
    items_.clear();
    endResetModel();
    rebuild();
}

// ---- survey ----------------------------------------------------------------------------------------

double MissionModel::surveyArea() const {
    if (survey_.size() < 3) return 0.0;
    std::vector<te::geo::LatLon> poly;
    for (const QPointF& p : survey_) poly.push_back({p.y(), p.x()});
    return te::geo::polygon_area_m2(poly) / 1e4;
}

void MissionModel::addSurveyVertex(double lat, double lon) {
    survey_.append(QPointF(lon, lat));
    emit surveyChanged();
}

void MissionModel::moveSurveyVertex(int i, double lat, double lon) {
    if (i < 0 || i >= survey_.size()) return;
    survey_[i] = QPointF(lon, lat);
    emit surveyChanged();
}

void MissionModel::clearSurvey() {
    if (survey_.isEmpty()) return;
    survey_.clear();
    emit surveyChanged();
}

int MissionModel::generateSurvey(double spacingM, double angleDeg, bool withTakeoff) {
    if (survey_.size() < 3) return 0;
    std::vector<te::geo::LatLon> poly;
    for (const QPointF& p : survey_) poly.push_back({p.y(), p.x()});
    te::geo::SurveyParams params;
    params.spacing_m = std::fmax(spacingM, 2.0);
    params.angle_deg = angleDeg;
    const std::vector<te::geo::LatLon> track = te::geo::survey_grid(poly, params);
    if (track.size() < 2) return 0;

    beginResetModel();
    items_.clear();
    if (withTakeoff) items_.push_back(MissionItem::takeoff(static_cast<float>(defaultAltitude_)));
    for (const te::geo::LatLon& p : track) items_.push_back(MissionItem::waypoint(p.lat, p.lon, static_cast<float>(defaultAltitude_)));
    items_.push_back(MissionItem::return_to_launch());
    endResetModel();
    rebuild();
    return static_cast<int>(track.size());
}

// ---- engine side -----------------------------------------------------------------------------------

std::vector<MissionItem> MissionModel::toItems(double homeLat, double homeLon) const {
    std::vector<MissionItem> out;
    out.reserve(items_.size() + 1);
    out.push_back(MissionItem::waypoint(homeLat, homeLon, 0.0f));
    out.insert(out.end(), items_.begin(), items_.end());
    return out;
}

void MissionModel::fromItems(const std::vector<MissionItem>& items) {
    beginResetModel();
    items_.clear();
    if (items.size() > 1) items_.assign(items.begin() + 1, items.end());
    endResetModel();
    rebuild(false);
    setClean();
}

void MissionModel::setClean() {
    if (!dirty_) return;
    dirty_ = false;
    emit dirtyChanged();
}
