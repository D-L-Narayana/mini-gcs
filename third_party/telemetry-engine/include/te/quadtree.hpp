#pragma once
// QuadTree: point-region quadtree over a 2-D plane for map objects (waypoints, markers, track
// points). Supports rectangular range queries (viewport culling) and nearest-neighbour search
// (hit-testing a tap on the map) in O(log n) on average instead of scanning every object.

#include <cstddef>
#include <limits>
#include <memory>
#include <vector>

namespace te {

struct Rect {
    double min_x = 0.0;
    double min_y = 0.0;
    double max_x = 0.0;
    double max_y = 0.0;

    bool contains(double x, double y) const noexcept { return x >= min_x && x <= max_x && y >= min_y && y <= max_y; }
    bool intersects(const Rect& o) const noexcept {
        return !(o.min_x > max_x || o.max_x < min_x || o.min_y > max_y || o.max_y < min_y);
    }
    /// Squared distance from a point to the rectangle (0 if inside).
    double dist2(double x, double y) const noexcept {
        const double dx = x < min_x ? min_x - x : (x > max_x ? x - max_x : 0.0);
        const double dy = y < min_y ? min_y - y : (y > max_y ? y - max_y : 0.0);
        return dx * dx + dy * dy;
    }
};

template <typename T>
class QuadTree {
public:
    struct Item {
        double x;
        double y;
        T value;
    };

    explicit QuadTree(const Rect& bounds, std::size_t node_capacity = 8, int max_depth = 16)
        : root_(new Node{bounds, {}, {}}), node_capacity_(node_capacity), max_depth_(max_depth) {}

    /// Inserts a point. Returns false if it lies outside the tree bounds.
    bool insert(double x, double y, const T& value) {
        if (!root_->bounds.contains(x, y)) return false;
        insert(root_.get(), Item{x, y, value}, 0);
        ++size_;
        return true;
    }

    /// Appends every item inside `range` to `out`.
    void query(const Rect& range, std::vector<Item>& out) const { query(root_.get(), range, out); }

    /// Nearest item to (x, y) within `max_dist`, or nullptr.
    const Item* nearest(double x, double y, double max_dist = std::numeric_limits<double>::infinity()) const {
        const Item* best = nullptr;
        double best_d2 = max_dist * max_dist;
        nearest(root_.get(), x, y, best, best_d2);
        return best;
    }

    std::size_t size() const noexcept { return size_; }

    void clear() {
        const Rect bounds = root_->bounds;
        root_.reset(new Node{bounds, {}, {}});
        size_ = 0;
    }

private:
    struct Node {
        Rect bounds;
        std::vector<Item> items;
        std::unique_ptr<Node> child[4];
        bool leaf() const noexcept { return child[0] == nullptr; }
    };

    static int quadrant(const Rect& b, double x, double y) noexcept {
        const double mx = (b.min_x + b.max_x) / 2.0;
        const double my = (b.min_y + b.max_y) / 2.0;
        return (x >= mx ? 1 : 0) | (y >= my ? 2 : 0);
    }

    void split(Node* n) {
        const Rect& b = n->bounds;
        const double mx = (b.min_x + b.max_x) / 2.0;
        const double my = (b.min_y + b.max_y) / 2.0;
        n->child[0].reset(new Node{Rect{b.min_x, b.min_y, mx, my}, {}, {}});
        n->child[1].reset(new Node{Rect{mx, b.min_y, b.max_x, my}, {}, {}});
        n->child[2].reset(new Node{Rect{b.min_x, my, mx, b.max_y}, {}, {}});
        n->child[3].reset(new Node{Rect{mx, my, b.max_x, b.max_y}, {}, {}});
        std::vector<Item> items;
        items.swap(n->items);
        for (Item& it : items) n->child[quadrant(b, it.x, it.y)]->items.push_back(std::move(it));
    }

    void insert(Node* n, Item item, int depth) {
        while (true) {
            if (n->leaf()) {
                if (n->items.size() < node_capacity_ || depth >= max_depth_) {
                    n->items.push_back(std::move(item));
                    return;
                }
                split(n);
            }
            n = n->child[quadrant(n->bounds, item.x, item.y)].get();
            ++depth;
        }
    }

    void query(const Node* n, const Rect& range, std::vector<Item>& out) const {
        if (!n->bounds.intersects(range)) return;
        for (const Item& it : n->items) {
            if (range.contains(it.x, it.y)) out.push_back(it);
        }
        if (n->leaf()) return;
        for (const auto& c : n->child) query(c.get(), range, out);
    }

    void nearest(const Node* n, double x, double y, const Item*& best, double& best_d2) const {
        if (n->bounds.dist2(x, y) > best_d2) return;  // prune: this cell cannot contain a closer point
        for (const Item& it : n->items) {
            const double d2 = (it.x - x) * (it.x - x) + (it.y - y) * (it.y - y);
            if (d2 <= best_d2) {
                best_d2 = d2;
                best = &it;
            }
        }
        if (n->leaf()) return;
        const int first = quadrant(n->bounds, x, y);  // descend into the closest quadrant first
        nearest(n->child[first].get(), x, y, best, best_d2);
        for (int q = 0; q < 4; ++q) {
            if (q != first) nearest(n->child[q].get(), x, y, best, best_d2);
        }
    }

    std::unique_ptr<Node> root_;
    std::size_t node_capacity_;
    int max_depth_;
    std::size_t size_ = 0;
};

}  // namespace te
