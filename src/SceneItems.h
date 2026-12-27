#pragma once
// Scene-graph items for the two things a ground station redraws all the time: lines on the map
// (flown trails, the planned route, the survey polygon) and telemetry charts.
//
// Both are drawn as GPU geometry on Qt Quick's render thread (QSGGeometryNode) rather than with
// QPainter/Canvas: a few hundred vertices are rebuilt in microseconds when the data or the view
// changes, nothing is rasterised on the CPU, and nothing at all happens while the scene is idle.

#include <QColor>
#include <QList>
#include <QPointF>
#include <QQuickItem>
#include <QtQml/qqmlregistration.h>

/// A geographic polyline or polygon. Points are (longitude, latitude) in degrees; the view is
/// described the same way as for TileLayer, so the item simply fills the map.
class PolylineItem : public QQuickItem {
    Q_OBJECT
    QML_ELEMENT
    Q_PROPERTY(QList<QPointF> points MEMBER points_ NOTIFY changed)
    Q_PROPERTY(QColor color MEMBER color_ NOTIFY changed)
    Q_PROPERTY(QColor fillColor MEMBER fillColor_ NOTIFY changed)   ///< closed shapes only; transparent = none
    Q_PROPERTY(qreal lineWidth MEMBER lineWidth_ NOTIFY changed)
    Q_PROPERTY(qreal dashLength MEMBER dashLength_ NOTIFY changed)  ///< pixels; 0 = solid
    Q_PROPERTY(bool closed MEMBER closed_ NOTIFY changed)
    Q_PROPERTY(qreal viewX MEMBER viewX_ NOTIFY changed)            ///< view centre, normalised Web Mercator
    Q_PROPERTY(qreal viewY MEMBER viewY_ NOTIFY changed)
    Q_PROPERTY(qreal worldSize MEMBER worldSize_ NOTIFY changed)    ///< pixels across the whole world

public:
    explicit PolylineItem(QQuickItem* parent = nullptr);

signals:
    void changed();

protected:
    QSGNode* updatePaintNode(QSGNode* old, UpdatePaintNodeData*) override;

private:
    QList<QPointF> points_;
    QColor color_{Qt::white};
    QColor fillColor_{Qt::transparent};
    qreal lineWidth_ = 2.0;
    qreal dashLength_ = 0.0;
    bool closed_ = false;
    qreal viewX_ = 0.5, viewY_ = 0.5, worldSize_ = 256.0;
};

/// A time-series chart: filled area plus line, auto-scaled. Points are (seconds, value).
class ChartItem : public QQuickItem {
    Q_OBJECT
    QML_ELEMENT
    Q_PROPERTY(QList<QPointF> points READ points WRITE setPoints NOTIFY pointsChanged)
    Q_PROPERTY(QColor color MEMBER color_ NOTIFY styleChanged)
    Q_PROPERTY(qreal lineWidth MEMBER lineWidth_ NOTIFY styleChanged)
    Q_PROPERTY(qreal minSpan READ minSpan WRITE setMinSpan NOTIFY styleChanged)  ///< smallest value range shown
    Q_PROPERTY(bool zeroBased READ zeroBased WRITE setZeroBased NOTIFY styleChanged)
    Q_PROPERTY(qreal minValue READ minValue NOTIFY rangeChanged)
    Q_PROPERTY(qreal maxValue READ maxValue NOTIFY rangeChanged)
    Q_PROPERTY(qreal lastValue READ lastValue NOTIFY rangeChanged)
    Q_PROPERTY(qreal spanSeconds READ spanSeconds NOTIFY rangeChanged)

public:
    explicit ChartItem(QQuickItem* parent = nullptr);

    QList<QPointF> points() const { return points_; }
    void setPoints(const QList<QPointF>& p);
    qreal minSpan() const { return minSpan_; }
    void setMinSpan(qreal v);
    bool zeroBased() const { return zeroBased_; }
    void setZeroBased(bool v);
    qreal minValue() const { return min_; }
    qreal maxValue() const { return max_; }
    qreal lastValue() const { return points_.isEmpty() ? 0.0 : points_.last().y(); }
    qreal spanSeconds() const { return points_.size() < 2 ? 0.0 : points_.last().x() - points_.first().x(); }

signals:
    void pointsChanged();
    void styleChanged();
    void rangeChanged();

protected:
    QSGNode* updatePaintNode(QSGNode* old, UpdatePaintNodeData*) override;

private:
    void rescale();
    QList<QPointF> points_;
    QColor color_{Qt::white};
    qreal lineWidth_ = 1.6;
    qreal minSpan_ = 1.0;
    bool zeroBased_ = false;
    qreal min_ = 0.0, max_ = 1.0;
};
