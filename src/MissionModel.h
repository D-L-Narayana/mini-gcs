#pragma once
// MissionModel: the mission being planned (editable list + survey polygon), independent of what
// is currently stored on any vehicle. Converts to and from the engine's MissionItem.

#include <QAbstractListModel>
#include <QList>
#include <QPointF>
#include <QString>
#include <QtQml/qqmlregistration.h>

#include <vector>

#include "te/mission.hpp"

class MissionModel : public QAbstractListModel {
    Q_OBJECT
    QML_ELEMENT
    QML_UNCREATABLE("Owned by the controller")

    Q_PROPERTY(int count READ count NOTIFY changed)
    Q_PROPERTY(QList<QPointF> path READ path NOTIFY changed)                    ///< (lon, lat) of the flown track
    Q_PROPERTY(double totalDistance READ totalDistance NOTIFY changed)           ///< metres
    Q_PROPERTY(bool dirty READ dirty NOTIFY dirtyChanged)                        ///< edited since the last upload/download
    Q_PROPERTY(double defaultAltitude READ defaultAltitude WRITE setDefaultAltitude NOTIFY defaultAltitudeChanged)
    Q_PROPERTY(QList<QPointF> surveyPolygon READ surveyPolygon NOTIFY surveyChanged)  ///< (lon, lat) vertices
    Q_PROPERTY(double surveyArea READ surveyArea NOTIFY surveyChanged)           ///< hectares

public:
    enum Roles { CommandRole = Qt::UserRole + 1, NameRole, LatRole, LonRole, AltRole, HoldRole, HasLocationRole, LabelRole };
    explicit MissionModel(QObject* parent = nullptr);

    int rowCount(const QModelIndex& parent = QModelIndex()) const override { return parent.isValid() ? 0 : static_cast<int>(items_.size()); }
    QVariant data(const QModelIndex& index, int role) const override;
    QHash<int, QByteArray> roleNames() const override;

    int count() const { return static_cast<int>(items_.size()); }
    QList<QPointF> path() const { return path_; }
    double totalDistance() const { return totalDistance_; }
    bool dirty() const { return dirty_; }
    double defaultAltitude() const { return defaultAltitude_; }
    void setDefaultAltitude(double alt);
    QList<QPointF> surveyPolygon() const { return survey_; }
    double surveyArea() const;

    // ---- editing (from QML) --------------------------------------------------------------------
    Q_INVOKABLE void addWaypoint(double lat, double lon);
    Q_INVOKABLE void addTakeoff();
    Q_INVOKABLE void addReturn();
    Q_INVOKABLE void addLand();
    Q_INVOKABLE void removeAt(int row);
    Q_INVOKABLE void moveWaypoint(int row, double lat, double lon);
    Q_INVOKABLE void setAltitude(int row, double alt);
    Q_INVOKABLE void clear();

    // ---- survey --------------------------------------------------------------------------------
    Q_INVOKABLE void addSurveyVertex(double lat, double lon);
    Q_INVOKABLE void moveSurveyVertex(int index, double lat, double lon);
    Q_INVOKABLE void clearSurvey();
    /// Replaces the mission with take-off, a lawn-mower pattern over the polygon and return.
    /// Returns the number of waypoints generated (0 if the polygon is not usable).
    Q_INVOKABLE int generateSurvey(double spacingM, double angleDeg, bool withTakeoff);

    // ---- engine side ---------------------------------------------------------------------------
    /// Items as sent to a vehicle: item 0 is the home position (ArduPilot convention).
    std::vector<te::MissionItem> toItems(double homeLat, double homeLon) const;
    /// Replaces the plan with a mission downloaded from a vehicle (item 0 is dropped).
    void fromItems(const std::vector<te::MissionItem>& items);
    void setClean();
    bool startsWithTakeoff() const;
    void prependTakeoff();

signals:
    void changed();
    void dirtyChanged();
    void defaultAltitudeChanged();
    void surveyChanged();

private:
    void rebuild(bool markDirty = true);
    static bool hasLocation(const te::MissionItem& it);
    static QString nameOf(const te::MissionItem& it);

    std::vector<te::MissionItem> items_;  // user items only (no home item)
    QList<QPointF> path_;
    QList<QPointF> survey_;
    double totalDistance_ = 0.0;
    double defaultAltitude_ = 30.0;
    bool dirty_ = false;
};
