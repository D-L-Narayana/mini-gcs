#pragma once
// TileLayer: a slippy-map raster layer drawn directly on Qt Quick's scene graph.
//
// Qt's own map item lives in QtLocation, which is not available for WebAssembly and brings a
// plugin stack this application does not need. A ground station needs one thing from a map and
// needs it to be cheap: textured quads that follow the view. This item does exactly that.
//
//   GUI thread     decides which tiles the view needs, fetches them (at most six at a time,
//                  nearest the centre first, stale requests aborted, failures retried with
//                  exponential backoff), decodes them and keeps an LRU cache of images
//   render thread  updatePaintNode(): one textured quad per visible tile. A tile that has not
//                  arrived yet is drawn from a cached ancestor (zooming in) or from cached
//                  children (zooming out), so the map never flashes empty while it loads
//
// Fractional zoom levels are supported: tiles of the nearest integer level are scaled.

#include <QColor>
#include <QHash>
#include <QImage>
#include <QList>
#include <QQuickItem>
#include <QString>
#include <QtQml/qqmlregistration.h>

class QNetworkAccessManager;
class QNetworkReply;
class QTimer;

class TileLayer : public QQuickItem {
    Q_OBJECT
    QML_ELEMENT
    Q_PROPERTY(qreal viewX MEMBER viewX_ NOTIFY viewChanged)   ///< view centre, normalised Web Mercator [0, 1]
    Q_PROPERTY(qreal viewY MEMBER viewY_ NOTIFY viewChanged)
    Q_PROPERTY(qreal zoom MEMBER zoom_ NOTIFY viewChanged)     ///< may be fractional
    /// e.g. "https://tile.example.org/{z}/{x}/{y}{r}.png"; {s} = a..d, {r} = "@2x" on high-DPI screens
    Q_PROPERTY(QString urlTemplate READ urlTemplate WRITE setUrlTemplate NOTIFY urlTemplateChanged)
    Q_PROPERTY(int maxNativeZoom MEMBER maxNativeZoom_ NOTIFY viewChanged)  ///< deeper zooms upscale this level
    /// "" shows tiles as they are; "dark" recolours light street maps for a dark interface
    Q_PROPERTY(QString filter READ filter WRITE setFilter NOTIFY urlTemplateChanged)
    Q_PROPERTY(QColor backgroundColor MEMBER background_ NOTIFY viewChanged)
    Q_PROPERTY(int loading READ loading NOTIFY statsChanged)
    Q_PROPERTY(int cachedTiles READ cachedTiles NOTIFY statsChanged)
    Q_PROPERTY(int failedTiles READ failedTiles NOTIFY statsChanged)

public:
    explicit TileLayer(QQuickItem* parent = nullptr);
    ~TileLayer() override;

    QString urlTemplate() const { return urlTemplate_; }
    void setUrlTemplate(const QString& url);
    QString filter() const { return filter_; }
    void setFilter(const QString& filter);
    int loading() const { return static_cast<int>(inflight_.size() + queue_.size()); }
    int cachedTiles() const { return static_cast<int>(images_.size()); }
    int failedTiles() const { return failures_; }

signals:
    void viewChanged();
    void urlTemplateChanged();
    void statsChanged();

protected:
    void updatePolish() override;
    QSGNode* updatePaintNode(QSGNode* old, UpdatePaintNodeData*) override;
    void geometryChange(const QRectF& newGeometry, const QRectF& oldGeometry) override;

private:
    struct Cached {
        QImage image;
        quint64 lastUsed = 0;
    };
    struct View {  // what the current view needs, in tile coordinates of level z
        int z = 0;
        int x0 = 0, y0 = 0, x1 = -1, y1 = -1;
        double tileSize = 256.0;         // on-screen size of one tile of level z
        double originX = 0.0, originY = 0.0;  // world pixel (at level z scale) of the item's top-left corner
    };
    static quint64 key(int z, int x, int y) { return (quint64(z) << 48) | (quint64(x) << 24) | quint64(y); }
    View view() const;
    void pump();
    void request(quint64 k);
    void finished(QNetworkReply* reply, quint64 k, int generation);
    void evict();
    void resetSource();

    qreal viewX_ = 0.5, viewY_ = 0.5, zoom_ = 2.0;
    int maxNativeZoom_ = 19;
    QColor background_{QStringLiteral("#0d1217")};
    QString urlTemplate_;
    QString filter_;

    QNetworkAccessManager* network_ = nullptr;
    QHash<quint64, Cached> images_;
    QHash<quint64, QNetworkReply*> inflight_;
    struct Failure {
        int attempts = 0;
        qint64 retryAt = 0;  // ms since epoch
    };
    QHash<quint64, Failure> failed_;     // failed tiles and when to ask again (exponential backoff)
    QTimer* retryTimer_ = nullptr;
    QList<quint64> queue_;               // nearest the view centre first
    QList<quint64> evicted_;             // textures the render thread should release
    quint64 tick_ = 0;
    int generation_ = 0;                 // bumped when the tile source changes
    int failures_ = 0;
    bool resetTextures_ = false;
};
