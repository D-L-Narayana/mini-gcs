#include "TileLayer.h"

#include <QDateTime>
#include <QDir>
#include <QLoggingCategory>
#include <QNetworkAccessManager>
#include <QNetworkReply>
#include <QNetworkRequest>
#include <QQuickWindow>
#include <QSGSimpleRectNode>
#include <QSGSimpleTextureNode>
#include <QSGTexture>
#include <QSet>
#include <QStandardPaths>
#include <QTimer>

#ifndef Q_OS_WASM
#include <QNetworkDiskCache>
#endif

#include <algorithm>
#include <array>
#include <cmath>

// Enable with QT_LOGGING_RULES="minigcs.tiles.debug=true" to see every tile failure.
Q_LOGGING_CATEGORY(lcTiles, "minigcs.tiles", QtWarningMsg)

namespace {

#ifdef Q_OS_WASM
constexpr int kCacheTiles = 96;   // decoded tiles are 256 KiB each; the browser heap is precious
#else
constexpr int kCacheTiles = 256;
#endif
constexpr int kMaxConcurrent = 6;
constexpr qint64 kRetryFirstMs = 500;   // then 1 s, 2 s, 4 s ... capped
constexpr qint64 kRetryMaxMs = 20000;

/// Turns a light street map into a dark one: lightness is inverted while hue and chroma are
/// kept (water stays blue, parks stay green), then the result is desaturated slightly and mapped
/// into the tonal range of the interface. About 0.1 ms per tile.
void darken(QImage& image) {
    static const std::array<uchar, 256> curve = [] {
        std::array<uchar, 256> t{};
        for (int i = 0; i < 256; ++i) t[static_cast<std::size_t>(i)] = static_cast<uchar>(16.0 + std::pow(i / 255.0, 0.78) * 205.0);
        return t;
    }();
    for (int y = 0; y < image.height(); ++y) {
        auto* line = reinterpret_cast<QRgb*>(image.scanLine(y));
        for (int x = 0; x < image.width(); ++x) {
            int r = qRed(line[x]), g = qGreen(line[x]), b = qBlue(line[x]);
            const int shift = 255 - std::max({r, g, b}) - std::min({r, g, b});
            r += shift;
            g += shift;
            b += shift;
            const int luma = (r * 77 + g * 150 + b * 29) >> 8;
            r = luma + (r - luma) * 3 / 8;
            g = luma + (g - luma) * 3 / 8;
            b = luma + (b - luma) * 3 / 8;
            // A cool cast, to sit with the interface colours.
            line[x] = qRgb(curve[static_cast<std::size_t>(std::clamp(r - 5, 0, 255))], curve[static_cast<std::size_t>(std::clamp(g, 0, 255))],
                           curve[static_cast<std::size_t>(std::clamp(b + 9, 0, 255))]);
        }
    }
}

struct TileRoot final : QSGNode {
    QSGSimpleRectNode* background = nullptr;
    QSGNode* tiles = nullptr;
    QHash<quint64, QSGTexture*> textures;
    ~TileRoot() override { qDeleteAll(textures); }
};

}  // namespace

TileLayer::TileLayer(QQuickItem* parent) : QQuickItem(parent) {
    setFlag(ItemHasContents, true);
    network_ = new QNetworkAccessManager(this);
#ifndef Q_OS_WASM
    // Tiles are immutable for our purposes: keep them on disk so a second start works offline and
    // the tile servers are not asked twice for the same thing.
    const QString dir = QStandardPaths::writableLocation(QStandardPaths::CacheLocation);
    if (!dir.isEmpty()) {
        auto* cache = new QNetworkDiskCache(this);
        cache->setCacheDirectory(dir + QStringLiteral("/tiles"));
        cache->setMaximumCacheSize(256LL * 1024 * 1024);
        network_->setCache(cache);
    }
#endif
    connect(this, &TileLayer::viewChanged, this, [this] {
        polish();
        update();
    });
    // A tile that failed (a 5xx from a busy server, a dropped connection) is asked for again
    // later even if the view never moves: the timer simply schedules another polish pass.
    retryTimer_ = new QTimer(this);
    retryTimer_->setSingleShot(true);
    connect(retryTimer_, &QTimer::timeout, this, &QQuickItem::polish);
}

TileLayer::~TileLayer() {
    for (QNetworkReply* reply : std::as_const(inflight_)) {
        reply->disconnect(this);
        reply->abort();
        reply->deleteLater();
    }
}

void TileLayer::setUrlTemplate(const QString& url) {
    if (url == urlTemplate_) return;
    urlTemplate_ = url;
    resetSource();
}

void TileLayer::setFilter(const QString& filter) {
    if (filter == filter_) return;
    filter_ = filter;
    resetSource();
}

void TileLayer::resetSource() {
    ++generation_;
    for (QNetworkReply* reply : std::as_const(inflight_)) {
        reply->disconnect(this);
        reply->abort();
        reply->deleteLater();
    }
    inflight_.clear();
    queue_.clear();
    images_.clear();
    failed_.clear();
    retryTimer_->stop();
    evicted_.clear();
    failures_ = 0;
    resetTextures_ = true;
    emit urlTemplateChanged();
    emit statsChanged();
    polish();
    update();
}

void TileLayer::geometryChange(const QRectF& newGeometry, const QRectF& oldGeometry) {
    QQuickItem::geometryChange(newGeometry, oldGeometry);
    if (newGeometry.size() != oldGeometry.size()) {
        polish();
        update();
    }
}

TileLayer::View TileLayer::view() const {
    View v;
    v.z = std::clamp(static_cast<int>(std::floor(zoom_ + 0.5)), 0, maxNativeZoom_);
    v.tileSize = 256.0 * std::pow(2.0, zoom_ - v.z);
    const double world = v.tileSize * std::pow(2.0, v.z);  // pixels across the world at this zoom
    v.originX = viewX_ * world - width() * 0.5;
    v.originY = viewY_ * world - height() * 0.5;
    const int n = 1 << v.z;
    v.x0 = std::clamp(static_cast<int>(std::floor(v.originX / v.tileSize)), 0, n - 1);
    v.y0 = std::clamp(static_cast<int>(std::floor(v.originY / v.tileSize)), 0, n - 1);
    v.x1 = std::clamp(static_cast<int>(std::floor((v.originX + width()) / v.tileSize)), 0, n - 1);
    v.y1 = std::clamp(static_cast<int>(std::floor((v.originY + height()) / v.tileSize)), 0, n - 1);
    if (width() <= 0 || height() <= 0) v.x1 = v.x0 - 1;
    return v;
}

// GUI thread, at most once per frame: work out what the view needs and (re)prioritise the fetches.
void TileLayer::updatePolish() {
    if (urlTemplate_.isEmpty()) return;
    const View v = view();
    const qint64 nowMs = QDateTime::currentMSecsSinceEpoch();
    const double cx = (v.originX + width() * 0.5) / v.tileSize, cy = (v.originY + height() * 0.5) / v.tileSize;

    struct Want {
        quint64 k;
        double d2;
    };
    QList<Want> wanted;
    QSet<quint64> needed;
    qint64 nextRetry = 0;
    for (int y = v.y0; y <= v.y1; ++y) {
        for (int x = v.x0; x <= v.x1; ++x) {
            const quint64 k = key(v.z, x, y);
            needed.insert(k);
            if (auto it = images_.find(k); it != images_.end()) {
                it->lastUsed = ++tick_;
                continue;
            }
            // Not here yet: keep whatever will stand in for it alive in the cache.
            for (int d = 1; d <= 6 && v.z - d >= 0; ++d) {
                if (auto it = images_.find(key(v.z - d, x >> d, y >> d)); it != images_.end()) {
                    it->lastUsed = ++tick_;
                    break;
                }
            }
            if (inflight_.contains(k)) continue;
            if (const auto f = failed_.constFind(k); f != failed_.constEnd() && f->retryAt > nowMs) {
                nextRetry = nextRetry == 0 ? f->retryAt : std::min(nextRetry, f->retryAt);
                continue;
            }
            const double dx = x + 0.5 - cx, dy = y + 0.5 - cy;
            wanted.append({k, dx * dx + dy * dy});
        }
    }
    std::sort(wanted.begin(), wanted.end(), [](const Want& a, const Want& b) { return a.d2 < b.d2; });
    queue_.clear();
    for (const Want& w : std::as_const(wanted)) queue_.append(w.k);

    // Requests for tiles that scrolled or zoomed out of view are pointless now.
    for (auto it = inflight_.begin(); it != inflight_.end();) {
        if (needed.contains(it.key())) {
            ++it;
            continue;
        }
        QNetworkReply* reply = it.value();
        it = inflight_.erase(it);
        reply->disconnect(this);
        reply->abort();
        reply->deleteLater();
    }
    pump();
    if (nextRetry != 0) retryTimer_->start(static_cast<int>(std::max<qint64>(20, nextRetry - nowMs)));
    emit statsChanged();
}

void TileLayer::pump() {
    while (inflight_.size() < kMaxConcurrent && !queue_.isEmpty()) request(queue_.takeFirst());
}

void TileLayer::request(quint64 k) {
    const int z = static_cast<int>(k >> 48), x = static_cast<int>((k >> 24) & 0xFFFFFF), y = static_cast<int>(k & 0xFFFFFF);
    QString url = urlTemplate_;
    url.replace(QLatin1String("{z}"), QString::number(z));
    url.replace(QLatin1String("{x}"), QString::number(x));
    url.replace(QLatin1String("{y}"), QString::number(y));
    url.replace(QLatin1String("{s}"), QString(QChar(QLatin1Char("abcd"[(x + y) & 3]))));
    const bool retina = window() != nullptr && window()->effectiveDevicePixelRatio() >= 1.5;
    url.replace(QLatin1String("{r}"), retina ? QStringLiteral("@2x") : QString());

    QNetworkRequest req{QUrl(url)};
#ifndef Q_OS_WASM
    // Tile usage policies ask applications to identify themselves. (Browsers set their own.)
    req.setHeader(QNetworkRequest::UserAgentHeader, QStringLiteral("mini-gcs/" MINI_GCS_VERSION " (+https://github.com/D-L-Narayana/mini-gcs)"));
    req.setAttribute(QNetworkRequest::CacheLoadControlAttribute, QNetworkRequest::PreferCache);
#endif
    req.setTransferTimeout(15000);
    QNetworkReply* reply = network_->get(req);
    inflight_.insert(k, reply);
    const int generation = generation_;
    connect(reply, &QNetworkReply::finished, this, [this, reply, k, generation] { finished(reply, k, generation); });
}

void TileLayer::finished(QNetworkReply* reply, quint64 k, int generation) {
    reply->deleteLater();
    if (generation != generation_) return;  // the tile source changed while this was in flight
    inflight_.remove(k);
    QImage image;
    if (reply->error() == QNetworkReply::NoError) image.loadFromData(reply->readAll());
    if (!image.isNull()) {
        image = image.convertToFormat(QImage::Format_RGB32);
        if (filter_ == QLatin1String("dark")) darken(image);
        images_.insert(k, Cached{image, ++tick_});
        failed_.remove(k);
        evict();
        update();
    } else {
        qCDebug(lcTiles) << "tile failed:" << reply->url().toString() << reply->error() << reply->errorString()
                         << "http" << reply->attribute(QNetworkRequest::HttpStatusCodeAttribute).toInt();
        ++failures_;
        Failure& f = failed_[k];
        const qint64 delay = std::min(kRetryMaxMs, kRetryFirstMs << std::min(f.attempts, 8));
        ++f.attempts;
        f.retryAt = QDateTime::currentMSecsSinceEpoch() + delay;
        if (!retryTimer_->isActive() || retryTimer_->remainingTime() > delay) retryTimer_->start(static_cast<int>(delay));
    }
    pump();
    emit statsChanged();
}

void TileLayer::evict() {
    while (images_.size() > kCacheTiles) {
        auto oldest = images_.begin();
        for (auto it = images_.begin(); it != images_.end(); ++it) {
            if (it->lastUsed < oldest->lastUsed) oldest = it;
        }
        evicted_.append(oldest.key());
        images_.erase(oldest);
    }
}

// Render thread, with the GUI thread blocked: safe to read the image cache.
QSGNode* TileLayer::updatePaintNode(QSGNode* old, UpdatePaintNodeData*) {
    auto* root = static_cast<TileRoot*>(old);
    if (root == nullptr) {
        root = new TileRoot;
        root->background = new QSGSimpleRectNode;
        root->appendChildNode(root->background);
        root->tiles = new QSGNode;
        root->appendChildNode(root->tiles);
    }
    root->background->setRect(boundingRect());
    root->background->setColor(background_);

    if (resetTextures_) {
        while (QSGNode* child = root->tiles->firstChild()) {
            root->tiles->removeChildNode(child);
            delete child;
        }
        qDeleteAll(root->textures);
        root->textures.clear();
        resetTextures_ = false;
    }

    const View v = view();
    QSGNode* node = root->tiles->firstChild();
    QSet<QSGTexture*> inUse;

    const auto textureFor = [&](quint64 k, const QImage& image) {
        QSGTexture*& texture = root->textures[k];
        if (texture == nullptr) {
            texture = window()->createTextureFromImage(image, QQuickWindow::TextureIsOpaque);
            texture->setFiltering(QSGTexture::Linear);
            texture->setHorizontalWrapMode(QSGTexture::ClampToEdge);
            texture->setVerticalWrapMode(QSGTexture::ClampToEdge);
        }
        inUse.insert(texture);
        return texture;
    };
    const auto quad = [&](QSGTexture* texture, const QRectF& target, const QRectF& source) {
        QSGSimpleTextureNode* tile;
        if (node != nullptr) {
            tile = static_cast<QSGSimpleTextureNode*>(node);
            node = node->nextSibling();
        } else {
            tile = new QSGSimpleTextureNode;
            tile->setFiltering(QSGTexture::Linear);
            root->tiles->appendChildNode(tile);
        }
        tile->setTexture(texture);
        tile->setRect(target);
        tile->setSourceRect(source);
    };
    // Edges are rounded individually so neighbouring tiles share exactly the same pixel column.
    const auto edgeX = [&](double tx) { return std::round(tx * v.tileSize - v.originX); };
    const auto edgeY = [&](double ty) { return std::round(ty * v.tileSize - v.originY); };

    for (int y = v.y0; y <= v.y1; ++y) {
        for (int x = v.x0; x <= v.x1; ++x) {
            const QRectF target(QPointF(edgeX(x), edgeY(y)), QPointF(edgeX(x + 1), edgeY(y + 1)));
            if (const auto it = images_.constFind(key(v.z, x, y)); it != images_.constEnd()) {
                quad(textureFor(it.key(), it->image), target, QRectF(QPointF(0, 0), it->image.size()));
                continue;
            }
            // 1. The nearest cached ancestor, cropped to this tile's quarter (or sixteenth, ...).
            bool drawn = false;
            for (int d = 1; d <= 6 && v.z - d >= 0 && !drawn; ++d) {
                const auto it = images_.constFind(key(v.z - d, x >> d, y >> d));
                if (it == images_.constEnd()) continue;
                const double part = it->image.width() / static_cast<double>(1 << d);
                const QRectF source((x - ((x >> d) << d)) * part, (y - ((y >> d) << d)) * part, part, part);
                quad(textureFor(it.key(), it->image), target, source);
                drawn = true;
            }
            if (drawn) continue;
            // 2. Cached children, each covering a quarter of this tile.
            for (int cy = 0; cy < 2; ++cy) {
                for (int cx = 0; cx < 2; ++cx) {
                    const auto it = images_.constFind(key(v.z + 1, 2 * x + cx, 2 * y + cy));
                    if (it == images_.constEnd()) continue;
                    const QRectF part(QPointF(edgeX(x + cx * 0.5), edgeY(y + cy * 0.5)),
                                      QPointF(edgeX(x + (cx + 1) * 0.5), edgeY(y + (cy + 1) * 0.5)));
                    quad(textureFor(it.key(), it->image), part, QRectF(QPointF(0, 0), it->image.size()));
                }
            }
        }
    }
    // Quads left over from a larger view.
    while (node != nullptr) {
        QSGNode* next = node->nextSibling();
        root->tiles->removeChildNode(node);
        delete node;
        node = next;
    }
    // Release textures whose images left the cache, unless a quad still shows them this frame.
    for (qsizetype i = evicted_.size() - 1; i >= 0; --i) {
        const auto it = root->textures.find(evicted_.at(i));
        if (it != root->textures.end()) {
            if (inUse.contains(it.value())) continue;
            delete it.value();
            root->textures.erase(it);
        }
        evicted_.removeAt(i);
    }
    return root;
}
