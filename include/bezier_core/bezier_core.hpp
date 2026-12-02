#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <vector>

namespace bezier_core {

struct Point {
    double x = 0.0;
    double y = 0.0;
};

struct CubicBezier {
    Point p0, p1, p2, p3;
};

enum class Direction { Auto, Horizontal, Vertical, ArcUp, ArcDown, ArcLeft, ArcRight };

inline CubicBezier MakeCurve(Point start, Point end, double smoothness = 100.0,
                             double bendBias = 50.0, Direction direction = Direction::Auto) {
    const double dx = end.x - start.x, dy = end.y - start.y;
    const double handle = std::sqrt(dx * dx + dy * dy) * (smoothness / 100.0) * 0.5;
    const double bias = std::clamp(bendBias / 100.0, 0.0, 1.0);
    const double startHandle = handle * (0.1 + 1.8 * bias);
    const double endHandle = handle * (1.9 - 1.8 * bias);
    Point c1 = start, c2 = end;

    if (direction == Direction::ArcUp || direction == Direction::ArcDown) {
        const double sign = direction == Direction::ArcUp ? -1.0 : 1.0;
        c1.y += startHandle * sign;
        c2.y += endHandle * sign;
    } else if (direction == Direction::ArcLeft || direction == Direction::ArcRight) {
        const double sign = direction == Direction::ArcLeft ? -1.0 : 1.0;
        c1.x += startHandle * sign;
        c2.x += endHandle * sign;
    } else if (direction == Direction::Horizontal ||
               (direction == Direction::Auto && std::abs(dx) >= std::abs(dy))) {
        const double sign = dx < 0.0 ? -1.0 : 1.0;
        c1.x += startHandle * sign;
        c2.x -= endHandle * sign;
    } else {
        const double sign = dy < 0.0 ? -1.0 : 1.0;
        c1.y += startHandle * sign;
        c2.y -= endHandle * sign;
    }
    return {start, c1, c2, end};
}

inline Point Evaluate(const CubicBezier& curve, double t) {
    t = std::clamp(t, 0.0, 1.0);
    const double u = 1.0 - t;
    const double a = u * u * u;
    const double b = 3.0 * u * u * t;
    const double c = 3.0 * u * t * t;
    const double d = t * t * t;
    return {a * curve.p0.x + b * curve.p1.x + c * curve.p2.x + d * curve.p3.x,
            a * curve.p0.y + b * curve.p1.y + c * curve.p2.y + d * curve.p3.y};
}

struct Bounds {
    double minX = 0.0, minY = 0.0, maxX = 0.0, maxY = 0.0;
    bool Intersects(const Bounds& other) const {
        return !(maxX < other.minX || other.maxX < minX || maxY < other.minY || other.maxY < minY);
    }
};

struct Segment {
    Point a, b;
    double t0 = 0.0, t1 = 1.0;
    Bounds bounds;
};

inline double Distance(Point a, Point b) {
    return std::hypot(b.x - a.x, b.y - a.y);
}

// Uniform parameter sampling. Choose a larger count for final-quality output.
inline std::vector<Point> Sample(const CubicBezier& curve, std::size_t segmentCount) {
    if (segmentCount == 0) throw std::invalid_argument("segmentCount must be greater than zero");
    std::vector<Point> points;
    points.reserve(segmentCount + 1);
    for (std::size_t i = 0; i <= segmentCount; ++i)
        points.push_back(Evaluate(curve, static_cast<double>(i) / segmentCount));
    return points;
}

inline std::vector<Segment> MakeSegments(const CubicBezier& curve, std::size_t segmentCount,
                                        double padding = 0.0) {
    if (!std::isfinite(padding) || padding < 0.0) throw std::invalid_argument("padding must be finite and non-negative");
    const auto points = Sample(curve, segmentCount);
    std::vector<Segment> result;
    result.reserve(segmentCount);
    for (std::size_t i = 0; i < segmentCount; ++i) {
        const Point a = points[i], b = points[i + 1];
        result.push_back({a, b, static_cast<double>(i) / segmentCount,
            static_cast<double>(i + 1) / segmentCount,
            {std::min(a.x, b.x) - padding, std::min(a.y, b.y) - padding,
             std::max(a.x, b.x) + padding, std::max(a.y, b.y) + padding}});
    }
    return result;
}

struct Hit {
    std::size_t segmentIndex = 0;
    double distance = std::numeric_limits<double>::infinity();
    double t = 0.0;
    Point closest;
};

inline bool ClosestPoint(const Segment& segment, Point query, Hit* hit) {
    if (!hit || !segment.bounds.Intersects({query.x, query.y, query.x, query.y})) return false;
    const double dx = segment.b.x - segment.a.x, dy = segment.b.y - segment.a.y;
    const double lengthSquared = dx * dx + dy * dy;
    const double u = lengthSquared > 0.0
        ? std::clamp(((query.x - segment.a.x) * dx + (query.y - segment.a.y) * dy) / lengthSquared, 0.0, 1.0)
        : 0.0;
    const Point closest{segment.a.x + dx * u, segment.a.y + dy * u};
    *hit = {0, Distance(query, closest), segment.t0 + (segment.t1 - segment.t0) * u, closest};
    return true;
}

// Fixed-grid broad phase: query only segments whose padded bounds touch the cell.
class SegmentGrid {
public:
    SegmentGrid(std::size_t columns, std::size_t rows, Bounds bounds)
        : columns_(columns), rows_(rows), bounds_(bounds), cells_(columns * rows) {
        if (!columns || !rows || !(bounds.maxX > bounds.minX) || !(bounds.maxY > bounds.minY))
            throw std::invalid_argument("grid dimensions and bounds must have positive area");
    }

    void Insert(std::size_t segmentIndex, const Bounds& bounds) {
        const auto x0 = CellX(bounds.minX), x1 = CellX(bounds.maxX);
        const auto y0 = CellY(bounds.minY), y1 = CellY(bounds.maxY);
        for (std::size_t y = y0; y <= y1; ++y)
            for (std::size_t x = x0; x <= x1; ++x)
                cells_[y * columns_ + x].push_back(segmentIndex);
    }

    std::vector<std::size_t> Query(Point point) const {
        if (point.x < bounds_.minX || point.x > bounds_.maxX ||
            point.y < bounds_.minY || point.y > bounds_.maxY) return {};
        return cells_[CellY(point.y) * columns_ + CellX(point.x)];
    }

private:
    std::size_t CellX(double x) const { return Cell(x, bounds_.minX, bounds_.maxX, columns_); }
    std::size_t CellY(double y) const { return Cell(y, bounds_.minY, bounds_.maxY, rows_); }
    static std::size_t Cell(double v, double lo, double hi, std::size_t count) {
        const double normalized = std::clamp((v - lo) / (hi - lo), 0.0, 1.0);
        return std::min(static_cast<std::size_t>(normalized * count), count - 1);
    }
    std::size_t columns_, rows_;
    Bounds bounds_;
    std::vector<std::vector<std::size_t>> cells_;
};

} // namespace bezier_core
