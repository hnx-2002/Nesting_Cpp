#pragma once

#include <array>
#include <optional>
#include <cassert>
#include <algorithm>

#include "geometry/primitives.h"

// ------------------------------------------------------------
// Marker interface for QT-queryable primitives
// ------------------------------------------------------------
// Collision half enum
enum class CollisionHalf {
    FirstHalf,
    Halfway,
    SecondHalf
};

// Generic case: Circle / Rect
template <typename T>
inline std::array<bool, 4>
    collides_with_quadrants(
        const T& obj,
        const Rect& r,
        const std::array<const Rect*, 4>& qs
    ) {
//#ifndef NDEBUG
//        auto rq = r.quadrants();
//        for (size_t i = 0; i < 4; ++i) {
//            assert(*rq[i] == *qs[i]);
//        }
//#endif

    return {
        obj.collides_with(*qs[0]),
        obj.collides_with(*qs[1]),
        obj.collides_with(*qs[2]),
        obj.collides_with(*qs[3])
    };
}

// Similar to `edge_intersection`, but in case of an intersection, it returns in which half for both edge the intersection occurs.
inline std::optional<std::pair<CollisionHalf, CollisionHalf>>
edge_intersection_half(const Edge& e1, const Edge& e2)
{
    constexpr float EPS = 1e-6f;
    const auto& [x1, y1] = e1.start;
    const auto& [x2, y2] = e1.end;
    const auto& [x3, y3] = e2.start;
    const auto& [x4, y4] = e2.end;

    const float dx1 = x2 - x1;
    const float dy1 = y2 - y1;
    const float dx2 = x4 - x3;
    const float dy2 = y4 - y3;
    const float denom = dx1 * dy2 - dy1 * dx2;
    if (std::abs(denom) < EPS)
        return std::nullopt;
    float t_nom = (x2 - x4) * dy2 - (y2 - y4) * dx2;
    float u_nom = (x2 - x4) * dy1 - (y2 - y4) * dx1;

    float t = t_nom / denom;//refers to the position along e1
    float u = u_nom / denom;//refers to the position along e2

    if (t < 0.f || t > 1.f || u < 0.f || u > 1.f)
        return std::nullopt;

    auto classify = [](float v) {
        if (v > 0.5f) return CollisionHalf::FirstHalf;
        if (v < 0.5f) return CollisionHalf::SecondHalf;
        return CollisionHalf::Halfway;
        };

    return std::make_pair(classify(t), classify(u));
}

// If e1 intersects with e2 in the first half of e2, it sets all bools in `fst` to true,
// if e1 intersects with e2 the second half of e2, it sets all bools in `snd` to true.
template <size_t N>
inline void half_intersect(
    const Edge& e1,
    const Edge& e2,
    const std::array<std::optional<bool>*, N>& fst,
    const std::array<std::optional<bool>*, N>& snd
) {
    auto any_undetermined = [&]() {
        for (auto* p : fst) if (!p->has_value()) return true;
        for (auto* p : snd) if (!p->has_value()) return true;
        return false;
        };

    if (!any_undetermined()) return;

    auto res = edge_intersection_half(e1, e2);
    if (!res) return;

    switch (res->second) {
    case CollisionHalf::FirstHalf:
        for (auto* p : fst) *p = true;
        break;
    case CollisionHalf::Halfway:
        for (auto* p : fst) *p = true;
        for (auto* p : snd) *p = true;
        break;
    case CollisionHalf::SecondHalf:
        for (auto* p : snd) *p = true;
        break;
    }
}

// ------------------------------------------------------------
// Edge-specific implementation
// ------------------------------------------------------------
inline std::array<bool, 4> collides_with_quadrants(
    const Edge& e,
    const Rect& r,
    const std::array<const Rect*, 4>& qs
){
    /*auto rq = r.quadrants();
    for (size_t i = 0; i < 4; ++i) {
        assert(*rq[i] == *qs[i]);
    }*/

    const float e_x_min = e.x_min();
    const float e_x_max = e.x_max();
    const float e_y_min = e.y_min();
    const float e_y_max = e.y_max();

    std::array<std::optional<bool>, 4> c{};

    for (size_t idx = 0; idx < 4; ++idx) {
        const Rect& q = *qs[idx];

        bool x_no_overlap =
            std::max(e_x_min, q.x_min) >= std::min(e_x_max, q.x_max);
        bool y_no_overlap =
            std::max(e_y_min, q.y_min) >= std::min(e_y_max, q.y_max);

        if (x_no_overlap || y_no_overlap) {
            c[idx] = false;
        }
        else if (q.collides_with(e.start) ||
            q.collides_with(e.end)) {
            c[idx] = true;
        }
        else {
            // Undetermined, we need to check for intersections with the sides of the quadrants
            c[idx] = std::nullopt;
        }
    }

    // If all quadrants are already determined, we can return early
    if (std::all_of(c.begin(), c.end(),
        [](const auto& v) { return v.has_value(); }))
    {
        return {
            c[0].value(), c[1].value(),
            c[2].value(), c[3].value()
        };
    }

    // Otherwise, we need to check for intersections with the edges of the quadrants
    // We can exploit the fact that the quadrants have a fixed layout, and share edges.
    const Point center = r.centroid();
    auto [top, left, bottom, right] = r.edges();

    Edge h_bisect{
        Point(r.x_min, center.y),
        Point(r.x_max, center.y)
    };

    Edge v_bisect{
        Point(center.x, r.y_min),
        Point(center.x, r.y_max)
    };

    half_intersect<1>(e, left, { &c[1] }, { &c[2] });
    half_intersect<1>(e, right, { &c[3] }, { &c[0] });
    half_intersect<1>(e, top, { &c[0] }, { &c[1] });
    half_intersect<1>(e, bottom, { &c[2] }, { &c[3] });

    half_intersect<2>(e, h_bisect,
        { &c[1], &c[2] },
        { &c[0], &c[3] });

    half_intersect<2>(e, v_bisect,
        { &c[2], &c[3] },
        { &c[0], &c[1] });

    std::array<bool, 4> result{};
    for (size_t i = 0; i < 4; ++i) {
        result[i] = c[i].value_or(false);
    }

#ifndef NDEBUG
    for (size_t i = 0; i < 4; ++i) {
        if ((*qs[i]).collides_with(e)) {
            assert(result[i]);
        }
    }
#endif

    return result;
}
