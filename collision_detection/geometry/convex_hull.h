#pragma once

#include <vector>
#include <algorithm>
#include <stdexcept>
#include <cstddef>
#include <numeric>

#include "geometry/primitives.h"

// Cross product of vectors (a -> b) x (a -> c)
inline float cross(const Point& a, const Point& b, const Point& c) noexcept {
    return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

// Grows one half of the convex hull (Monotone Chain)
inline void grow_convex_hull(std::vector<Point>& h, const Point& next) {
    //constexpr float EPS = 1e-7f;
    while (h.size() >= 2 &&
        cross(h[h.size() - 2], h[h.size() - 1], next) <= 0) {
        h.pop_back();
    }
    h.push_back(next);
    //return h;
}

// Filters a set of points to only include those that are part of the convex hull
inline std::vector<Point> convex_hull_from_points(std::vector<Point> points) {
    // Sort points by x coordinate (and y as tie-breaker)
    std::sort(points.begin(), points.end(),
        [](const Point& a, const Point& b) {
            if (a.x < b.x) return true;
            if (a.x > b.x) return false;
            return a.y < b.y;
        });

    std::vector<Point> lower_hull;
    lower_hull.reserve(points.size());
    for (const auto& p : points) {
        grow_convex_hull(lower_hull, p);
    }

    std::vector<Point> upper_hull;
    upper_hull.reserve(points.size());
    for (auto it = points.rbegin(); it != points.rend(); ++it) {
        grow_convex_hull(upper_hull, *it);
    }

    // Remove duplicate endpoints
    if (!lower_hull.empty()) lower_hull.pop_back();
    if (!upper_hull.empty()) upper_hull.pop_back();

    lower_hull.insert(
        lower_hull.end(),
        upper_hull.begin(),
        upper_hull.end()
    );

    return lower_hull;
}
