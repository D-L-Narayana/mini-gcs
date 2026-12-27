#include "SceneItems.h"

#include <QRectF>
#include <QSGFlatColorMaterial>
#include <QSGGeometryNode>
#include <QSGVertexColorMaterial>

#include <algorithm>
#include <cmath>
#include <vector>

namespace {

using Pt = QSGGeometry::Point2D;

struct V2 {
    float x, y;
};
inline V2 operator-(V2 a, V2 b) { return {a.x - b.x, a.y - b.y}; }
inline V2 operator+(V2 a, V2 b) { return {a.x + b.x, a.y + b.y}; }
inline V2 operator*(V2 a, float s) { return {a.x * s, a.y * s}; }
inline float dot(V2 a, V2 b) { return a.x * b.x + a.y * b.y; }
inline float len(V2 a) { return std::sqrt(dot(a, a)); }
inline V2 norm(V2 a) {
    const float l = len(a);
    return l > 1e-6f ? V2{a.x / l, a.y / l} : V2{1.0f, 0.0f};
}
inline V2 perp(V2 a) { return {-a.y, a.x}; }

inline double mercX(double lon) { return (lon + 180.0) / 360.0; }
inline double mercY(double lat) {
    const double r = std::clamp(lat, -85.0511, 85.0511) * 0.017453292519943295;
    return (1.0 - std::log(std::tan(r) + 1.0 / std::cos(r)) / 3.141592653589793) * 0.5;
}

/// Extrudes a polyline into a triangle strip `width` pixels wide, with mitred joins. A mitre is
/// limited to 2.5 line widths so a hairpin turn cannot produce a spike.
void strokeStrip(const std::vector<V2>& p, bool closed, float width, std::vector<Pt>& out) {
    const std::size_t n = p.size();
    if (n < 2) return;
    const float h = width * 0.5f;
    const auto corner = [&](std::size_t i) {
        V2 in, next;
        if (closed) {
            in = norm(p[i] - p[(i + n - 1) % n]);
            next = norm(p[(i + 1) % n] - p[i]);
        } else {
            in = norm(p[i] - p[i == 0 ? 0 : i - 1]);
            next = norm(p[i + 1 < n ? i + 1 : i] - p[i]);
            if (i == 0) in = next;
            if (i + 1 == n) next = in;
        }
        const V2 nIn = perp(in);
        V2 m = norm(perp(in) + perp(next));
        float scale = dot(m, nIn);
        scale = scale > 0.4f ? 1.0f / scale : 2.5f;
        m = m * (h * scale);
        out.push_back({p[i].x + m.x, p[i].y + m.y});
        out.push_back({p[i].x - m.x, p[i].y - m.y});
    };
    for (std::size_t i = 0; i < n; ++i) corner(i);
    if (closed) corner(0);
}

/// Dashes: independent quads (two triangles each) laid along the path.
///
/// Dash positions are computed from an integer dash index, never by accumulating floats: adding a
/// sub-pixel remainder to a large coordinate does not change it, and a loop that advances by such
/// a remainder never ends. Each segment is first clipped to the visible rectangle, so a route
/// that extends far beyond the screen costs no more than the part that is shown.
void dashQuads(const std::vector<V2>& p, bool closed, float width, float dash, const QRectF& clip, std::vector<Pt>& out) {
    const std::size_t n = p.size();
    if (n < 2 || dash < 1.0f) return;
    const float h = width * 0.5f;
    const double period = static_cast<double>(dash) * 1.7;
    double travelled = 0.0;  // path length before the current segment
    const std::size_t segments = closed ? n : n - 1;
    for (std::size_t s = 0; s < segments; ++s) {
        const V2 a = p[s], b = p[(s + 1) % n];
        const double dx = static_cast<double>(b.x) - a.x, dy = static_cast<double>(b.y) - a.y;
        const double L = std::sqrt(dx * dx + dy * dy);
        if (L < 1e-3) continue;
        // Liang-Barsky: the parameter range [t0, t1] of the segment that lies inside the rectangle.
        double t0 = 0.0, t1 = 1.0;
        const auto inside = [&](double delta, double room) {
            if (delta == 0.0) return room >= 0.0;
            const double r = room / delta;
            if (delta < 0.0) {
                if (r > t1) return false;
                t0 = std::max(t0, r);
            } else {
                if (r < t0) return false;
                t1 = std::min(t1, r);
            }
            return true;
        };
        if (inside(-dx, a.x - clip.left()) && inside(dx, clip.right() - a.x) && inside(-dy, a.y - clip.top()) && inside(dy, clip.bottom() - a.y)) {
            const V2 d{static_cast<float>(dx / L), static_cast<float>(dy / L)};
            const V2 nrm = perp(d) * h;
            const double from = travelled + t0 * L, to = travelled + t1 * L;
            for (auto k = static_cast<long long>(std::floor(from / period)); static_cast<double>(k) * period < to; ++k) {
                const double d0 = std::max(static_cast<double>(k) * period, from);
                const double d1 = std::min(static_cast<double>(k) * period + dash, to);
                if (d1 <= d0) continue;
                const V2 q0 = a + d * static_cast<float>(d0 - travelled), q1 = a + d * static_cast<float>(d1 - travelled);
                const V2 c0 = q0 + nrm, c1 = q0 - nrm, c2 = q1 + nrm, c3 = q1 - nrm;
                out.push_back({c0.x, c0.y});
                out.push_back({c1.x, c1.y});
                out.push_back({c2.x, c2.y});
                out.push_back({c2.x, c2.y});
                out.push_back({c1.x, c1.y});
                out.push_back({c3.x, c3.y});
            }
        }
        travelled += L;
    }
}

/// Ear clipping for a simple polygon (survey areas are small and may be concave).
void triangulate(const std::vector<V2>& p, std::vector<Pt>& out) {
    const std::size_t n = p.size();
    if (n < 3) return;
    double area = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        const V2 a = p[i], b = p[(i + 1) % n];
        area += static_cast<double>(a.x) * b.y - static_cast<double>(b.x) * a.y;
    }
    std::vector<std::size_t> idx(n);
    for (std::size_t i = 0; i < n; ++i) idx[i] = area > 0 ? i : n - 1 - i;  // make it counter-clockwise
    const auto cross = [](V2 a, V2 b, V2 c) { return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x); };
    std::size_t guard = 0;
    while (idx.size() > 3 && guard++ < n * n) {
        bool clipped = false;
        for (std::size_t i = 0; i < idx.size(); ++i) {
            const std::size_t i0 = idx[(i + idx.size() - 1) % idx.size()], i1 = idx[i], i2 = idx[(i + 1) % idx.size()];
            const V2 a = p[i0], b = p[i1], c = p[i2];
            if (cross(a, b, c) <= 0.0f) continue;  // reflex corner
            bool empty = true;
            for (const std::size_t j : idx) {
                if (j == i0 || j == i1 || j == i2) continue;
                const V2 q = p[j];
                if (cross(a, b, q) >= 0.0f && cross(b, c, q) >= 0.0f && cross(c, a, q) >= 0.0f) {
                    empty = false;
                    break;
                }
            }
            if (!empty) continue;
            out.push_back({a.x, a.y});
            out.push_back({b.x, b.y});
            out.push_back({c.x, c.y});
            idx.erase(idx.begin() + static_cast<std::ptrdiff_t>(i));
            clipped = true;
            break;
        }
        if (!clipped) break;  // self-intersecting input: draw what we have
    }
    if (idx.size() == 3) {
        for (const std::size_t j : idx) out.push_back({p[j].x, p[j].y});
    }
}

/// A geometry node that owns its geometry and a flat-colour material.
QSGGeometryNode* makeFlatNode() {
    auto* node = new QSGGeometryNode;
    auto* geometry = new QSGGeometry(QSGGeometry::defaultAttributes_Point2D(), 0);
    geometry->setVertexDataPattern(QSGGeometry::DynamicPattern);
    node->setGeometry(geometry);
    node->setMaterial(new QSGFlatColorMaterial);
    node->setFlags(QSGNode::OwnsGeometry | QSGNode::OwnsMaterial);
    return node;
}

void fill(QSGGeometryNode* node, const std::vector<Pt>& vertices, QSGGeometry::DrawingMode mode, const QColor& color) {
    QSGGeometry* g = node->geometry();
    g->allocate(static_cast<int>(vertices.size()));
    g->setDrawingMode(mode);
    if (!vertices.empty()) std::copy(vertices.begin(), vertices.end(), g->vertexDataAsPoint2D());
    auto* material = static_cast<QSGFlatColorMaterial*>(node->material());
    if (material->color() != color) {
        material->setColor(color);
        node->markDirty(QSGNode::DirtyMaterial);
    }
    node->markDirty(QSGNode::DirtyGeometry);
}

}  // namespace

// ---- PolylineItem ----------------------------------------------------------------------------------

PolylineItem::PolylineItem(QQuickItem* parent) : QQuickItem(parent) {
    setFlag(ItemHasContents, true);
    connect(this, &PolylineItem::changed, this, &QQuickItem::update);
}

QSGNode* PolylineItem::updatePaintNode(QSGNode* old, UpdatePaintNodeData*) {
    QSGNode* root = old;
    if (root == nullptr) {
        root = new QSGNode;
        root->appendChildNode(makeFlatNode());  // fill
        root->appendChildNode(makeFlatNode());  // stroke
    }
    auto* fillNode = static_cast<QSGGeometryNode*>(root->childAtIndex(0));
    auto* strokeNode = static_cast<QSGGeometryNode*>(root->childAtIndex(1));

    // Project to screen pixels in double precision (float cannot hold a world position at zoom 20),
    // dropping points that land within half a pixel of the previous one.
    std::vector<V2> screen;
    screen.reserve(static_cast<std::size_t>(points_.size()));
    const double cx = width() * 0.5, cy = height() * 0.5;
    for (const QPointF& p : std::as_const(points_)) {
        const V2 s{static_cast<float>((mercX(p.x()) - viewX_) * worldSize_ + cx),
                   static_cast<float>((mercY(p.y()) - viewY_) * worldSize_ + cy)};
        if (!screen.empty() && std::fabs(screen.back().x - s.x) < 0.5f && std::fabs(screen.back().y - s.y) < 0.5f) continue;
        screen.push_back(s);
    }
    const bool closed = closed_ && screen.size() >= 3;

    std::vector<Pt> vertices;
    if (closed && fillColor_.alpha() != 0) triangulate(screen, vertices);
    fill(fillNode, vertices, QSGGeometry::DrawTriangles, fillColor_);

    vertices.clear();
    const auto w = static_cast<float>(lineWidth_);
    if (dashLength_ > 0.0) {
        dashQuads(screen, closed, w, static_cast<float>(dashLength_), boundingRect().adjusted(-8, -8, 8, 8), vertices);
        fill(strokeNode, vertices, QSGGeometry::DrawTriangles, color_);
    } else {
        strokeStrip(screen, closed, w, vertices);
        fill(strokeNode, vertices, QSGGeometry::DrawTriangleStrip, color_);
    }
    return root;
}

// ---- ChartItem -------------------------------------------------------------------------------------

ChartItem::ChartItem(QQuickItem* parent) : QQuickItem(parent) {
    setFlag(ItemHasContents, true);
    connect(this, &ChartItem::styleChanged, this, &QQuickItem::update);
}

void ChartItem::setPoints(const QList<QPointF>& p) {
    points_ = p;
    rescale();
    emit pointsChanged();
    update();
}

void ChartItem::setMinSpan(qreal v) {
    if (v == minSpan_) return;
    minSpan_ = v;
    rescale();
    emit styleChanged();
}

void ChartItem::setZeroBased(bool v) {
    if (v == zeroBased_) return;
    zeroBased_ = v;
    rescale();
    emit styleChanged();
}

void ChartItem::rescale() {
    double lo = 0.0, hi = 0.0;
    if (!points_.isEmpty()) {
        lo = hi = points_.first().y();
        for (const QPointF& p : std::as_const(points_)) {
            lo = std::min(lo, p.y());
            hi = std::max(hi, p.y());
        }
    }
    if (zeroBased_) {
        lo = std::min(lo, 0.0);
        // Sensor noise around zero (an altitude of -0.02 m on the ground) should not open a negative axis.
        if (lo > -0.05 * std::max(hi - lo, minSpan_)) lo = 0.0;
    }
    // Round the range outwards to a "nice" step so the axis labels do not flicker with every sample.
    const double span = std::max(hi - lo, minSpan_);
    const double mag = std::pow(10.0, std::floor(std::log10(span)));
    const double f = span / mag;
    const double step = (f <= 2.0 ? 0.5 : f <= 5.0 ? 1.0 : 2.0) * mag;
    double newMin = std::floor(lo / step) * step;
    double newMax = std::ceil(hi / step) * step;
    if (newMax - newMin < minSpan_) newMax = newMin + std::ceil(minSpan_ / step) * step;
    if (newMin != min_ || newMax != max_) {
        min_ = newMin;
        max_ = newMax;
    }
    emit rangeChanged();
}

QSGNode* ChartItem::updatePaintNode(QSGNode* old, UpdatePaintNodeData*) {
    QSGNode* root = old;
    if (root == nullptr) {
        root = new QSGNode;
        auto* area = new QSGGeometryNode;
        auto* geometry = new QSGGeometry(QSGGeometry::defaultAttributes_ColoredPoint2D(), 0);
        geometry->setDrawingMode(QSGGeometry::DrawTriangleStrip);
        geometry->setVertexDataPattern(QSGGeometry::DynamicPattern);
        area->setGeometry(geometry);
        area->setMaterial(new QSGVertexColorMaterial);
        area->setFlags(QSGNode::OwnsGeometry | QSGNode::OwnsMaterial);
        root->appendChildNode(area);
        root->appendChildNode(makeFlatNode());
    }
    auto* areaNode = static_cast<QSGGeometryNode*>(root->childAtIndex(0));
    auto* lineNode = static_cast<QSGGeometryNode*>(root->childAtIndex(1));

    const auto w = static_cast<float>(width()), h = static_cast<float>(height());
    std::vector<V2> screen;
    if (points_.size() >= 2 && w > 2.0f && h > 2.0f) {
        const double t0 = points_.first().x();
        const double dt = std::max(points_.last().x() - t0, 1e-6);
        const double range = std::max(max_ - min_, 1e-9);
        const float pad = static_cast<float>(lineWidth_) * 0.5f + 0.5f;
        screen.reserve(static_cast<std::size_t>(points_.size()));
        for (const QPointF& p : std::as_const(points_)) {
            const float x = static_cast<float>((p.x() - t0) / dt) * w;
            const float y = pad + static_cast<float>(1.0 - (p.y() - min_) / range) * (h - 2.0f * pad);
            screen.push_back({x, y});
        }
    }

    // Area under the curve: opaque-ish at the line, fading to nothing at the baseline.
    QSGGeometry* ag = areaNode->geometry();
    ag->allocate(static_cast<int>(screen.size() * 2));
    if (!screen.empty()) {
        QSGGeometry::ColoredPoint2D* v = ag->vertexDataAsColoredPoint2D();
        const float alpha = 0.30f;  // vertex colours are premultiplied
        const auto r = static_cast<uchar>(color_.red() * alpha), g = static_cast<uchar>(color_.green() * alpha),
                   b = static_cast<uchar>(color_.blue() * alpha), a = static_cast<uchar>(255 * alpha);
        for (std::size_t i = 0; i < screen.size(); ++i) {
            v[2 * i].set(screen[i].x, screen[i].y, r, g, b, a);
            v[2 * i + 1].set(screen[i].x, h, 0, 0, 0, 0);
        }
    }
    areaNode->markDirty(QSGNode::DirtyGeometry);

    std::vector<Pt> vertices;
    strokeStrip(screen, false, static_cast<float>(lineWidth_), vertices);
    fill(lineNode, vertices, QSGGeometry::DrawTriangleStrip, color_);
    return root;
}
