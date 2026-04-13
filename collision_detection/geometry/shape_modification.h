#pragma once

#include <vector>
#include <optional>
#include <algorithm>
#include <cmath>
#include <cassert>
#include <cstdlib>
#include <limits>
#include <utility>

#include <iostream>

#include <clipper2/clipper.h>

#include "geometry/primitives.h"
#include "geometry/simple_polygon.h"
#include "geometry/polygon_holes.h"
#include "io/ext_repr.h"

// --------------------------------------------------
// ShapeModifyMode
// --------------------------------------------------
// Whether to strictly inflate or deflate when making any modifications to shape.
/// Depends on the [`position`](crate::collision_detection::hazards::HazardEntity::scope) of the [`HazardEntity`](crate::collision_detection::hazards::HazardEntity) that the shape represents.
enum class ShapeModifyMode {
    Inflate,   // strictly larger (superset)
    Deflate    // strictly smaller (subset)
};

// --------------------------------------------------
// ShapeModifyConfig
// --------------------------------------------------

struct ShapeModifyConfig {
    // Maximum deviation of the simplified polygon with respect to the original polygon area as a ratio.
    std::optional<float> simplify_tolerance;// If undefined, no simplification is performed.
    // Offset by which to inflate or deflate the polygon.
    std::optional<float> offset;// If undefined, no offset is applied.
    /// Definition for narrow concavities that can be closed by a straight edge.
    /// Defined as a tuple of (max_distance_ratio, max_area_ratio) where:
    /// - max_distance_ratio: maximum distance between two vertices of a polygon to consider it a narrow concavity, defined as a fraction of the item's diameter.
    /// - max_area_ratio: maximum area of the sub-shape formed by the vertices between the two vertices, defined as a fraction of the item's area.

    std::optional<std::pair<float, float>> narrow_concavity_cutoff;// If undefined, no concavity closing is performed.
};

// ==================================================
// Internal helpers
// ==================================================
struct InvalidCandidate {};
//Corner is defined as the left hand side of points 0-1-2
struct Corner {
    std::size_t prev;
    std::size_t curr;
    std::size_t next;

    void flip() {
        std::swap(prev, next);
    }

    std::array<Point, 3> to_points(const std::vector<Point>& pts) const {
        return { pts[prev], pts[curr], pts[next] };
    }
};

enum class CornerType {
    Concave,
    Convex,
    Collinear
};

inline CornerType classify_corner(const std::array<Point, 3>& p) {
    const auto& p1 = p[0];
    const auto& p2 = p[1];
    const auto& p3 = p[2];

    const float x1 = p2.x - p1.x;
    const float y1 = p2.y - p1.y;
    const float x2 = p3.x - p1.x;
    const float y2 = p3.y - p1.y;

    const float cross = x1 * y2 - y1 * x2;

    //a positive cross product indicates that p2p3 turns to the left with respect to p1p2
    if (cross > 0.f) return CornerType::Convex;
    if (cross < 0.f) return CornerType::Concave;
    return CornerType::Collinear;
}

enum class CandidateKind {
    Concave,
    ConvexConvex,
    Collinear
};

struct Candidate {
    CandidateKind kind;
    Corner c1;
    Corner c2; // only used for ConvexConvex
};

inline float triangle_area(
    const Point& a,
    const Point& b,
    const Point& c
) {
    const float cross =
        (b.x - a.x) * (c.y - a.y) -
        (b.y - a.y) * (c.x - a.x);

    return 0.5f * std::abs(cross);
}

//Calculates the intersection point between l1 and l2 if both were extended in front to infinity.
inline std::optional<Point>
calculate_intersection_in_front(const Edge& l1, const Edge& l2) {
    const float x1 = l1.start.x;
    const float y1 = l1.start.y;
    const float x2 = l1.end.x;
    const float y2 = l1.end.y;

    const float x3 = l2.start.x;
    const float y3 = l2.start.y;
    const float x4 = l2.end.x;
    const float y4 = l2.end.y;

    const float t_nom =
        (x2 - x4) * (y4 - y3) - (y2 - y4) * (x4 - x3);
    const float denom =
        (x2 - x1) * (y4 - y3) - (y2 - y1) * (x4 - x3);

    const float u_nom =
        (x2 - x4) * (y2 - y1) - (y2 - y4) * (x2 - x1);

    constexpr float EPS = 1e-7f;
    if (std::abs(denom) < EPS)
        return std::nullopt; // parallel or degenerate

    const float t = t_nom / denom;
    const float u = u_nom / denom;

    // t < 0 && u < 0 → intersection in front
    if (t < 0.f && u < 0.f) {
        return Point{
            x2 + t * (x1 - x2),
            y2 + t * (y1 - y2)
        };
    }

    return std::nullopt;
}

inline std::optional<Point> replacing_vertex_convex_convex_candidate(
    const std::vector<Point>& shape,
    const Corner& c1,
    const Corner& c2
) {
    if (c1.next != c2.curr || c1.curr != c2.prev) {
        throw InvalidCandidate{};
    }

    auto edge_prev = Edge::try_new(shape[c1.prev], shape[c1.curr]);
    auto edge_next = Edge::try_new(shape[c2.next], shape[c2.curr]);

    /*if (!edge_prev || !edge_next)
        throw InvalidCandidate{};*/

    auto intersection =
        calculate_intersection_in_front(edge_prev, edge_next);

    if (!intersection)
        return std::nullopt;//throw InvalidCandidate{};

    return *intersection;
}

inline std::vector<Point> execute_candidate(std::vector<Point> points,
    const Candidate& candidate)
{
    switch (candidate.kind) {
    case CandidateKind::Collinear:
    case CandidateKind::Concave: {
        points.erase(points.begin() + static_cast<std::ptrdiff_t>(candidate.c1.curr));
        break;
    }

    case CandidateKind::ConvexConvex: {
        const Corner& c1 = candidate.c1;
        const Corner& c2 = candidate.c2;

        std::optional<Point> replacing_vertex =
            replacing_vertex_convex_convex_candidate(
                points, c1, c2);

        if (!replacing_vertex)
            break;
        // remove first corner vertex
        points.erase(points.begin() + static_cast<std::ptrdiff_t>(c1.curr));

        // adjust index of second corner
        std::size_t other_index =
            (c1.curr < c2.curr) ? (c2.curr - 1) : c2.curr;

        points.erase(points.begin() + static_cast<std::ptrdiff_t>(other_index));

        // insert replacement
        points.insert(points.begin() + static_cast<std::ptrdiff_t>(other_index),
            *replacing_vertex);
        break;
    }
    }

    return points;
}

inline float calculate_area_delta(
    const std::vector<Point>& shape,
    const Candidate& candidate
) {
    switch (candidate.kind) {
    case CandidateKind::Collinear:
        return 0.f;

    case CandidateKind::Concave: {
        const auto& c = candidate.c1;
        return triangle_area(
            shape[c.prev],
            shape[c.curr],
            shape[c.next]
        );
    }

    case CandidateKind::ConvexConvex: {
        std::optional<Point> replacing =
            replacing_vertex_convex_convex_candidate(shape, candidate.c1, candidate.c2);
        if (!replacing)
            return std::numeric_limits<float>::infinity();
        return triangle_area(
            shape[candidate.c1.curr],
            *replacing,
            shape[candidate.c2.curr]
        );
    }
    }

    return std::numeric_limits<float>::infinity();
}

//ensure the removal/replacement does not create any self intersections
inline bool candidate_is_valid(
    const std::vector<Point>& shape,
    const Candidate& candidate,
    const std::vector<Edge>& edges
) {
    if (candidate.kind == CandidateKind::Collinear)
        return true;

    if (candidate.kind == CandidateKind::Concave) {
        const auto& c = candidate.c1;

        auto new_edge = Edge::try_new(shape[c.prev], shape[c.next]);

        std::array<Point, 3> affected = {
            shape[c.prev],
            shape[c.curr],
            shape[c.next]
        };

        for (const Edge& e : edges) {
            if (std::any_of(std::begin(affected), std::end(affected),
                [&](const Point& p) {
                    return (p.x == e.start.x && p.y == e.start.y) ||
                        (p.x == e.end.x && p.y == e.end.y);
                }))
                continue;

            if (new_edge.collides_with(e))
                return false;
        }

        return true;
    }

    // Convex–convex
    std::optional<Point> new_vertex;
    try {
        new_vertex =
            replacing_vertex_convex_convex_candidate(shape, candidate.c1, candidate.c2);
    }
    catch (...) {
        return false;
    }
    if (!new_vertex)
        return false;

    auto e1 = Edge::try_new(shape[candidate.c1.prev], *new_vertex);
    auto e2 = Edge::try_new(*new_vertex, shape[candidate.c2.next]);

    /*if (!e1 || !e2) edge_iter
        return false;*/

    std::array<Point, 4> affected = {
        shape[candidate.c1.curr], shape[candidate.c1.prev],
        shape[candidate.c2.curr], shape[candidate.c2.next]
    };

    for (const Edge& e : edges) {
        if (std::any_of(std::begin(affected), std::end(affected),
            [&](const Point& p) {
                return (p.x == e.start.x && p.y == e.start.y) ||
                    (p.x == e.end.x && p.y == e.end.y);
            }))
            continue;

        if (e1.collides_with(e) || e2.collides_with(e))
            return false;
    }

    return true;
}

/// Simplifies a [`SPolygon`] by reducing the number of edges.
/// The simplified shape will either be a subset or a superset of the original shape, depending on the [`ShapeModifyMode`].
/// The procedure sequentially eliminates edges until either the change in area (ratio)
/// exceeds `max_area_delta` or the number of edges < 4.
SPolygon simplify_shape(
    const SPolygon& shape,
    ShapeModifyMode mode,
    float max_area_change_ratio,
    const std::vector<Edge>& edges = {}
) {
    /*if (shape.n_vertices() < 4)
        return shape;*/
    const float original_area = shape.area;
    std::vector<Point> ref_points = shape.vertices;

    std::size_t n = ref_points.size();
    std::vector<Corner> corners;
    corners.reserve(n);
    
    for (std::size_t i = 0; i < n; ++i) {
        corners.emplace_back((i + n - 1) % n, i, (i + 1) % n);
    }
    auto rebuild_corners = [&]() {
        n = ref_points.size();
        for (std::size_t i = 0; i < n; ++i) {
            corners[i] = { (i + n - 1) % n, i, (i + 1) % n };
        }
        };

    for (std::size_t iter = 0; iter < shape.n_vertices(); ++iter) {
        if (n < 4) break;
        if (mode == ShapeModifyMode::Deflate) {
            std::reverse(corners.begin(), corners.end());
            for (auto& c : corners) c.flip();
        }
        std::vector<Candidate> candidates;
        candidates.reserve(n);
        Corner prev = corners[n-1];
        auto prev_type = classify_corner(prev.to_points(ref_points));

        for (std::size_t i = 0; i < n; ++i){
            Corner& c = corners[i];
            auto type = classify_corner(c.to_points(ref_points));
            //Generate a removal candidate (or not)
            if (type == CornerType::Concave) {
                candidates.emplace_back(CandidateKind::Concave, c, c);
            }
            else if (type == CornerType::Collinear) {
                candidates.emplace_back(CandidateKind::Collinear, c, c);
            }
            else if (type == CornerType::Convex &&
                prev_type == CornerType::Convex) {
                candidates.emplace_back(CandidateKind::ConvexConvex, prev, c);
            }

            prev = c;
            prev_type = type;
        }

        //search the candidate with the smallest change in area that is valid
        Candidate* best_candidate = nullptr;
        float best_area_delta = std::numeric_limits<float>::infinity();

        for (Candidate& c : candidates) {
            float delta = calculate_area_delta(ref_points, c);
            if (delta < best_area_delta &&
                candidate_is_valid(ref_points, c, edges)) {
                best_area_delta = delta;
                best_candidate = &c;
            }
        }

        //if it is within the area change constraints, execute the candidate
        if (best_candidate) {
            std::vector<Point> new_shape =
                execute_candidate(ref_points, *best_candidate);

            float new_area = SPolygon::calculate_area(new_shape);
            float area_delta =
                std::abs(new_area - original_area) / original_area;

            if (area_delta <= max_area_change_ratio) {
#ifndef NDEBUG
                std::cout << "[PS] executed simplification, area change = "
                    << area_delta * 100.0f << "%" << std::endl;
#endif
                ref_points = std::move(new_shape);
                rebuild_corners();
            }
            else {
                break; // area change too large
            }
        }
        else {
            break; // no candidate found
        }
    }

    SPolygon simpl_shape = SPolygon::new_polygon(ref_points);

    if (simpl_shape.n_vertices() < shape.n_vertices()) {
        std::cout<<"[PS] simplified from "
            << shape.n_vertices() << " to "
            << simpl_shape.n_vertices()
            << " edges with "
            << (simpl_shape.area - shape.area) / shape.area * 100.0f
            << "% area difference" << std::endl;
    }
    else {
        std::cout << "[PS] no simplification possible within area change constraints" << std::endl;
    }

    return simpl_shape;
}

PolygonWithHoles simplify_shape(
    const PolygonWithHoles& shape,
    ShapeModifyMode mode,
    float max_area_change_ratio
) {
    std::vector<Edge> edges = shape.edge_iter();
    SPolygon simpl_outer = simplify_shape(shape.outer, mode, max_area_change_ratio, edges);
    std::vector<SPolygon> simpl_holes;
    simpl_holes.reserve(shape.holes.size());
    if (mode == ShapeModifyMode::Deflate) {
        mode = ShapeModifyMode::Inflate;
    }
    else {
        mode = ShapeModifyMode::Deflate;
    }
    for (std::size_t i = 0; i < shape.holes.size(); i++) {
        simpl_holes.push_back(simplify_shape(shape.holes[i], mode, max_area_change_ratio, edges));
    }

    PolygonWithHoles simpl_shape = PolygonWithHoles::new_polygon(simpl_outer, simpl_holes);

    if (simpl_shape.n_vertices() < shape.n_vertices()) {
        std::cout << "[PS] simplified from "
            << shape.n_vertices() << " to "
            << simpl_shape.n_vertices()
            << " edges with "
            << (simpl_shape.area - shape.area) / shape.area * 100.0f
            << "% area difference" << std::endl;
    }
    else {
        std::cout << "[PS] no simplification possible within area change constraints" << std::endl;
    }

    return simpl_shape;
}

inline SPolygon from_clipper(const Clipper2Lib::Path64& poly, double scale = 1)
{
    std::vector<Point> pts;
    pts.reserve(poly.size());

    for (const auto& pt : poly)
    {
        pts.emplace_back(
            static_cast<float>(pt.x / scale),
            static_cast<float>(pt.y / scale)
        );
    }
    return SPolygon::new_polygon(std::move(pts));
}

// ==================================================
// offset_shape (API preserved, implementation delegated)
// ==================================================
// Offsets a [`SPolygon`] by a certain `distance` either inwards or outwards depending on the [`ShapeModifyMode`].
SPolygon offset_shape(const SPolygon& sp, ShapeModifyMode mode, float distance) {
    // 1. Set the offset value based on mode
    const double delta = (mode == ShapeModifyMode::Deflate) ? -static_cast<double>(distance)
        : static_cast<double>(distance);

    // 2. Convert to Clipper2 Paths (Internal representation)
    // Clipper2 uses integers for precision; use Scale to keep float detail
    const double scale = 10000.0;
    Clipper2Lib::Path64 subject;
    subject.reserve(sp.vertices.size());
    for (const auto& p : sp.vertices) {
        subject.emplace_back(static_cast<int64_t>(std::llround(p.x * scale)),
            static_cast<int64_t>(std::llround(p.y * scale)));
    }

    // 3. Execute the Offset
    Clipper2Lib::ClipperOffset offsetter;
    // JoinType::Round matches your Rust 'buffer_polygon_rounded' JoinType::Miter, Square
    offsetter.AddPath(subject, Clipper2Lib::JoinType::Round, Clipper2Lib::EndType::Polygon);

    Clipper2Lib::Paths64 solution;
    offsetter.Execute(delta * scale, solution);

    // 4. Handle results (Check for empty or multiple polygons)
    if (solution.empty()) {
        throw std::runtime_error("Offset resulted in an empty polygon");
    }
    if (solution.size() > 1) {
        std::cout << "Warning: Offset resulted in multiple polygons, taking first.\n";
        auto best = std::max_element(
            solution.begin(),
            solution.end(),
            [](const auto& a, const auto& b)
            {
                return std::abs(Clipper2Lib::Area(a))
                    < std::abs(Clipper2Lib::Area(b));
            });
        
        return from_clipper(*best, scale);
    }
    
    // 5. Convert back to SPolygon
    return from_clipper(solution[0], scale);
}

inline PolygonWithHoles offset_shape(
    const PolygonWithHoles& shape,
    ShapeModifyMode mode,
    float distance)
{
    if (distance == 0.0f)
        return shape;

    const double delta =
        (mode == ShapeModifyMode::Inflate)
        ? static_cast<double>(distance)
        : -static_cast<double>(distance);

    constexpr double scale = 10000.0;

    Clipper2Lib::Paths64 subjects;
    subjects.reserve(1 + shape.holes.size());

    // --------------------------------------------------
    // 1️⃣ Convert outer polygon
    // --------------------------------------------------
    {
        Clipper2Lib::Path64 outer;
        outer.reserve(shape.outer.vertices.size());

        for (const auto& p : shape.outer.vertices)
        {
            outer.emplace_back(static_cast<int64_t>(std::llround(p.x * scale)),
                static_cast<int64_t>(std::llround(p.y * scale)));
        }

        subjects.push_back(std::move(outer));
    }

    // --------------------------------------------------
    // 2️⃣ Convert holes
    // --------------------------------------------------
    for (const auto& hole : shape.holes)
    {
        Clipper2Lib::Path64 hole_path;
        hole_path.reserve(hole.vertices.size());

        for (auto it = hole.vertices.rbegin(); it != hole.vertices.rend(); ++it)
        {
            hole_path.emplace_back(static_cast<int64_t>(std::llround((*it).x * scale)),
                static_cast<int64_t>(std::llround((*it).y * scale)));
        }
        subjects.push_back(std::move(hole_path));
    }

    // --------------------------------------------------
    // 3️⃣ Execute offset
    // --------------------------------------------------
    Clipper2Lib::ClipperOffset offsetter;
    offsetter.AddPaths(
        subjects,
        Clipper2Lib::JoinType::Round,
        Clipper2Lib::EndType::Polygon);

    Clipper2Lib::Paths64 solution;
    offsetter.Execute(delta * scale, solution);

    if (solution.empty())
        throw std::runtime_error("offset_shape: empty result");

    // --------------------------------------------------
    // 4️⃣ Convert result back to PolygonWithHoles
    // --------------------------------------------------
    // Clipper returns multiple paths.
    // We must reconstruct outer + holes by orientation.

    std::vector<SPolygon> outers;
    std::vector<SPolygon> holes;

    for (auto& path : solution)
    {
        std::vector<Point> pts;
        pts.reserve(path.size());

        for (const auto& pt : path)
        {
            pts.emplace_back(
                static_cast<float>(pt.x / scale),
                static_cast<float>(pt.y / scale)
            );
        }

        SPolygon poly = SPolygon::new_polygon(std::move(pts));

        if (Clipper2Lib::IsPositive(path))
            outers.push_back(std::move(poly));
        else
            holes.push_back(std::move(poly));
    }

    if (outers.empty())
        throw std::runtime_error("offset_shape: no outer polygon");

    // If multiple outers exist, pick largest area
    auto best_outer = std::max_element(
        outers.begin(),
        outers.end(),
        [](const SPolygon& a, const SPolygon& b)
        {
            return a.area < b.area;
        });

    SPolygon final_outer = std::move(*best_outer);

    // Assign holes that are inside chosen outer
    std::vector<SPolygon> final_holes;
    final_holes.reserve(holes.size());

    for (auto& h : holes)
        final_holes.push_back(std::move(h));

    return PolygonWithHoles::new_polygon(
        std::move(final_outer),
        std::move(final_holes));
}

// Closes narrow concavities in a [`SPolygon`] by replacing them with a straight edge, eliminating the vertices in between.
SPolygon close_narrow_concavities(
    const SPolygon& orig,
    ShapeModifyMode mode,
    std::pair<float, float> cutoff_ratios
) {
    auto [cutoff_distance_ratio, cutoff_area_ratio] = cutoff_ratios;
    std::vector<Edge> edges = orig.edge_iter();
    std::size_t n_concav_closed = 0;
    SPolygon shape = orig;

    for (std::size_t iter = 0; iter < shape.n_vertices(); ++iter) {
        const std::size_t n = shape.n_vertices();

        auto calc_vert_elim = [&](std::size_t i, std::size_t j) -> std::size_t {
            if (j > i) {
                return j - i - 1;
            }
            else {
                return n - i + j - 1;
            }
            };

        std::optional<std::pair<std::size_t, std::size_t>> best_candidate;

        for (std::size_t i = 0; i < n; ++i) {
            for (std::size_t j = 0; j < n; ++j) {
                if (i == j || (i + 1) % n == j || (j + 1) % n == i)
                    continue;//skip adjacent points

                Edge e(shape.vertex(i), shape.vertex(j));
                Edge c_edge = e.scale(0.9999);
                if (c_edge.sq_length() > 
                    cutoff_distance_ratio * shape.diameter * cutoff_distance_ratio * shape.diameter)
                    continue;//If the edge is too long, skip it

                if (mode == ShapeModifyMode::Inflate) {
                    if (shape.collides_with(c_edge.start) ||
                        shape.collides_with(c_edge.end)) {
                        continue;
                    }
                }
                else { // Deflate
                    if (!(shape.collides_with(c_edge.start) &&
                        shape.collides_with(c_edge.end))) {
                        continue;
                    }
                }
                // check edge collisions
                bool collides = false;
                for (const Edge& e : edges) {
                    if (e.collides_with(c_edge)) {
                        collides = true;
                        break; 
                    }
                }
                if (collides) {
                    continue;
                }
                //the eliminated vertices should form a negative area (in inflation mode) or positive area (in deflation mode)
                std::vector<Point> sub_shape_points;
                if (j > i) {
                    sub_shape_points.assign(
                        shape.vertices.begin() + static_cast<std::ptrdiff_t>(i),
                        shape.vertices.begin() + static_cast<std::ptrdiff_t>(j)
                    );
                }
                else {
                    sub_shape_points.insert(
                        sub_shape_points.end(),
                        shape.vertices.begin() + static_cast<std::ptrdiff_t>(i),
                        shape.vertices.end()
                    );
                    sub_shape_points.insert(
                        sub_shape_points.end(),
                        shape.vertices.begin(),
                        shape.vertices.begin() + static_cast<std::ptrdiff_t>(j)
                    );
                }

                float sub_shape_area =
                    SPolygon::calculate_area(sub_shape_points);

                if (mode == ShapeModifyMode::Inflate && sub_shape_area >= 0.0f) {
                    continue;
                }
                else if (mode == ShapeModifyMode::Deflate && sub_shape_area <= 0.0f) {
                    continue;
                }
                //if the area is too large, skip it
                if (std::abs(sub_shape_area) > cutoff_area_ratio * shape.area)
                    continue;

                // valid candidate
                if (!best_candidate.has_value()) {
                    best_candidate = { i, j };
                }
                else {
                    auto [bi, bj] = *best_candidate;
                    //check the number of points that would be removed
                    if (calc_vert_elim(i, j) >
                        calc_vert_elim(bi, bj)) {
                        best_candidate = { i, j };
                    }
                }
            }
        }
        if (best_candidate.has_value()) {
            auto [i, j] = *best_candidate;
            std::vector<Point> ref_points = shape.vertices;

            std::ptrdiff_t start = static_cast<std::ptrdiff_t>(i) + 1;
            std::ptrdiff_t end = static_cast<std::ptrdiff_t>(j) - 1;
#ifndef NDEBUG
            std::cout<<"[PS] closing concavity between points (idx: "
                << i << ", (" << shape.vertex(i).x << "," << shape.vertex(i).y
                << ") and (idx: "
                << j << ", (" << shape.vertex(j).x << "," << shape.vertex(j).y
                << ") with edge length "
                << Edge::try_new(shape.vertex(i), shape.vertex(j)).length()
                << " (" << calc_vert_elim(i, j)
                << " vertices eliminated)" << std::endl;
#endif
            if (start <= end) {
                // if j does not wrap around the shape
                ref_points.erase(
                    ref_points.begin() + start,
                    ref_points.begin() + end + 1
                );
            }
            else {
                // if j wraps around the shape
                if (start < static_cast<std::ptrdiff_t>(ref_points.size())) {
                    //remove from `start` to back
                    ref_points.erase(
                        ref_points.begin() + start,
                        ref_points.end()
                    );
                }
                if (end >= 0) {
                    //remove from front to `end`
                    ref_points.erase(
                        ref_points.begin(),
                        ref_points.begin() + end + 1
                    );
                }
            }

            shape = SPolygon::new_polygon(ref_points);
            ++n_concav_closed;
        }
        else {//no more candidates found, break the loop
            break;
        }
    }

    if (n_concav_closed > 0) {
#ifndef NDEBUG
        std::cout<<"[PS] [EXPERIMENTAL] closed "
            << n_concav_closed
            << " concavities closer than "
            << cutoff_distance_ratio * 100.0f
            << "% of diameter, and "
            << cutoff_area_ratio * 100.0f
            << "% area change, reducing vertices from "
            << orig.n_vertices()
            << " to "
            << shape.n_vertices() << std::endl;
#endif
    }

    return shape;
}

PolygonWithHoles close_narrow_concavities(
    const PolygonWithHoles& orig,
    ShapeModifyMode mode,
    std::pair<float, float> cutoff_ratios
) {
    SPolygon simpl_outer = close_narrow_concavities(orig.outer, mode, cutoff_ratios);
    std::vector<SPolygon> simpl_holes;
    simpl_holes.reserve(orig.holes.size());
    if (mode == ShapeModifyMode::Deflate) {
        mode = ShapeModifyMode::Inflate;
    }
    else {
        mode = ShapeModifyMode::Deflate;
    }
    for (std::size_t i = 0; i < orig.holes.size(); i++) {
        simpl_holes.push_back(close_narrow_concavities(orig.holes[i], mode, cutoff_ratios));
    }

    PolygonWithHoles simpl_shape = PolygonWithHoles::new_polygon(simpl_outer, simpl_holes);

    if (simpl_shape.n_vertices() < orig.n_vertices()) {
        std::cout << "[PS] simplified from "
            << orig.n_vertices() << " to "
            << simpl_shape.n_vertices()
            << " edges with "
            << (simpl_shape.area - orig.area) / orig.area * 100.0f
            << "% area difference" << std::endl;
    }
    else {
        std::cout << "[PS] no simplification possible within area change constraints" << std::endl;
    }

    return simpl_shape;
}

//make sure each point of the original shape is either in the new shape or included (in case of inflation)/excluded (in case of deflation) in the new shape
bool shape_modification_valid(
    const SPolygon& orig,
    const SPolygon& simpl,
    ShapeModifyMode mode
) {
    auto on_edge = [&](const Point& p) {
        const std::size_t n = simpl.n_vertices();
        for (std::size_t i = 0; i < n; ++i) {
            std::size_t j = (i + 1 == n) ? 0 : i + 1;
            if (Edge(simpl.vertices[i], simpl.vertices[j]).distance_to(p) < simpl.diameter * 1e-6f)
                return true;
        }
        return false;
        };

    for (const auto& p : orig.vertices) {
        if (std::find(simpl.vertices.begin(), simpl.vertices.end(), p)
            != simpl.vertices.end())
            continue;

        const bool inside = simpl.collides_with(p);
        const bool edge = on_edge(p);

        if (mode == ShapeModifyMode::Inflate) {
            if (!inside && !edge) return false;
        }
        else {
            if (inside && !edge) return false;
        }
    }
    return true;
}

bool shape_modification_valid(
    const PolygonWithHoles& orig,
    const PolygonWithHoles& simpl,
    ShapeModifyMode mode
) {
    auto on_edge = [&](const Point& p, const SPolygon& sp) {
        //for (const auto& e : sp.edge_iter()) {
        const std::size_t n = sp.vertices.size();
        for (std::size_t i = 0; i < n; ++i) {
            const Point& a = sp.vertices[i];
            const Point& b = sp.vertices[(i + 1) % n];
            Edge e{ a, b };
            if (e.distance_to(p) < sp.diameter * 1e-6f)
                return true;
        }
        return false;
        };

    for (const auto& p : orig.outer.vertices) {
        if (std::find(simpl.outer.vertices.begin(), simpl.outer.vertices.end(), p)
            != simpl.outer.vertices.end())
            continue;

        const bool inside = simpl.collides_with(p);
        const bool edge = on_edge(p, simpl.outer);

        if (mode == ShapeModifyMode::Inflate) {
            if (!inside && !edge) return false;
        }
        else {
            if (inside && !edge) return false;
        }
    }

    for (std::size_t i = 0; i < orig.holes.size(); i++) {
        const SPolygon h = orig.holes[i];
        const SPolygon hs = simpl.holes[i];
        for (const auto& p : h.vertices) {
            if (std::find(hs.vertices.begin(), hs.vertices.end(), p)
                != hs.vertices.end())
                continue;

            const bool inside = simpl.collides_with(p);
            const bool edge = on_edge(p, hs);

            if (mode == ShapeModifyMode::Inflate) {
                if (!inside && !edge) return false;
            }
            else {
                if (inside && !edge) return false;
            }
        }
    }
    return true;
}