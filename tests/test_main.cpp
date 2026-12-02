#include <cassert>
#include <cmath>
#include <iostream>
#include "bezier_core/bezier_core.hpp"

using namespace bezier_core;

int main() {
    const CubicBezier curve{{0, 0}, {0, 10}, {10, 10}, {10, 0}};
    const auto start = Evaluate(curve, -1);
    const auto mid = Evaluate(curve, 0.5);
    const auto end = Evaluate(curve, 1);
    assert(start.x == 0 && start.y == 0);
    assert(std::abs(mid.x - 5) < 1e-12 && std::abs(mid.y - 7.5) < 1e-12);
    assert(end.x == 10 && end.y == 0);

    const auto generated = MakeCurve({0, 0}, {200, 0}, 100, 50, Direction::ArcUp);
    const auto generatedMid = Evaluate(generated, 0.5);
    assert(std::abs(generatedMid.x - 100) < 1e-12);
    assert(std::abs(generatedMid.y + 75) < 1e-12);

    const auto points = Sample(curve, 32);
    assert(points.size() == 33 && points.front().x == 0 && points.back().x == 10);
    const auto segments = MakeSegments(curve, 32, 0.5);
    SegmentGrid grid(8, 8, {-1, -1, 11, 11});
    for (std::size_t i = 0; i < segments.size(); ++i) grid.Insert(i, segments[i].bounds);
    const auto candidates = grid.Query({5, 7.5});
    assert(!candidates.empty() && candidates.size() < segments.size());
    Hit best;
    for (const auto index : candidates) {
        Hit candidate;
        if (ClosestPoint(segments[index], {5, 7.5}, &candidate) && candidate.distance < best.distance) {
            best = candidate;
            best.segmentIndex = index;
        }
    }
    assert(best.distance < 0.1);
    std::cout << "Bezier core tests passed\n";
}
