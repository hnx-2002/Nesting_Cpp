#pragma once

#include <vector>
#include <optional>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <limits>
#include <numeric>

//#include<iostream>//

#include "primitives.h"

#include "geo_enums.h"
#include "surrogate/sp_surrogate.h"
#include "convex_hull.h"

class Transformation;
//template <typename Shape>
//Circle compute_pole(const Shape& shape, const std::vector<Circle>& poles = {});
Circle compute_pole(const SPolygon& shape, const std::vector<Circle>& poles = {});
// A Simple Polygon is a polygon that does not intersect itself and contains no holes.
// It is a closed shape with a finite number of vertices and edges.
struct SPolygon {
    /* ---------------- data ---------------- */

    std::vector<Point> vertices;// Set of points that form the polygon
    Rect bbox;// Bounding box
    float area;// Area of its interior
    float diameter;// Maximum distance between any two points in the polygon
    Circle poi;// [Pole of inaccessibility] represented as a circle
    std::optional<SPSurrogate> surrogate;// Optional surrogate representation of the polygon (subset of the original)

    /* ---------------- construction ---------------- */
    //or std::optional<SPolygon>
    [[nodiscard]] static SPolygon new_polygon(std::vector<Point> points) {
        if (points.size() < 3) {
            throw std::runtime_error("Simple polygon must have at least 3 points");
        }

        // check duplicates
        /*std::vector<Point> copy = points;
        std::sort(copy.begin(), copy.end());
        if (std::adjacent_find(copy.begin(), copy.end()) != copy.end()) {
            throw std::runtime_error("Simple polygon contains duplicate points");
        }*/

        float a = calculate_area(points);
        if (a == 0.0f) {
            throw std::runtime_error("Simple polygon has zero area");
        }

        if (a < 0.0f) {
            //edges should always be ordered counterclockwise (positive area)
            std::reverse(points.begin(), points.end());
            a = -a;
        }

        float d = calculate_diameter(points);

        Rect bb = generate_bounding_box(points);
        Circle p = calculate_poi(points, d);

        

        return SPolygon{
            std::move(points),
            bb,
            a,
            d,
            p,
            std::nullopt
        };
    }

    /* ---------------- basic access ---------------- */
    //regenerate the surrogate if it is not present or if the config has changed
    void generate_surrogate(const SPSurrogateConfig& config) {
        if (surrogate.has_value() && surrogate->config == config) {
            return;
        }

        surrogate = SPSurrogate(*this, config);
    }

    std::size_t n_vertices() const noexcept {
        return vertices.size();
    }

    Point vertex(std::size_t i) const noexcept {
        return vertices.at(i);
    }

    Edge edge(std::size_t i) const {
        if (i >= n_vertices()) {
            throw std::runtime_error("Index is out of bounds.");
        }
        std::size_t j = (i + 1 == n_vertices()) ? 0 : i + 1;
        return Edge{ vertices[i], vertices[j] };
    }

    std::vector<Edge> edge_iter() const noexcept {
        std::vector<Edge> edges;
        const std::size_t n = n_vertices();
        edges.reserve(n);
        for (std::size_t i = 0; i < n; ++i) {
            std::size_t j = (i + 1 == n) ? 0 : i + 1;
            edges.emplace_back(vertices[i], vertices[j]);
        }
        return edges;
    }

    /*const SPSurrogate& surrogate_ref() const {
        if (!surrogate.has_value()) {
            throw std::runtime_error("surrogate not generated");
        }
        return surrogate;
    }*/

    /* ---------------- geometry helpers ---------------- */

    static Rect generate_bounding_box(const std::vector<Point>& points) {
        float x_min = std::numeric_limits<float>::max();
        float y_min = std::numeric_limits<float>::max();
        float x_max = std::numeric_limits<float>::lowest();
        float y_max = std::numeric_limits<float>::lowest();

        for (const auto& p : points) {
            x_min = std::min(x_min, p.x);
            y_min = std::min(y_min, p.y);
            x_max = std::max(x_max, p.x);
            y_max = std::max(y_max, p.y);
        }

        return Rect{ x_min, y_min, x_max, y_max };//::try_new(x_min, y_min, x_max, y_max);
    }

    //counterclockwise = positive area, clockwise = negative area
    static float calculate_area(const std::vector<Point>& points) noexcept {
        float sigma = 0.0f;
        const std::size_t n = points.size();
        for (std::size_t i = 0; i < n; ++i) {
            std::size_t j = (i + 1) % n;
            sigma += (points[i].y + points[j].y)
                * (points[i].x - points[j].x);
        }
        return 0.5f * sigma;
    }

    static float calculate_diameter(std::vector<Point>& points) {
        auto hull = convex_hull_from_points(points);
        const std::size_t n = hull.size();
        //Rotating Calipers
        float max_sq = 0.0f;
        std::size_t j = 1;
        for (std::size_t i = 0; i < n; ++i) {

            const std::size_t next_i = (i + 1) % n;

            // Advance j while area increases
            while (true) {
                const std::size_t next_j = (j + 1) % n;

                const float cross =
                    (hull[next_i].x - hull[i].x) *
                    (hull[next_j].y - hull[j].y)
                    -
                    (hull[next_i].y - hull[i].y) *
                    (hull[next_j].x - hull[j].x);

                if (cross > 0)
                    j = next_j;
                else
                    break;
            }

            max_sq = std::max(max_sq,
                hull[i].sq_distance_to(hull[j]));
        }
        /*for (std::size_t i = 0; i < hull.size(); ++i) {
            for (std::size_t j = i + 1; j < hull.size(); ++j) {
                max_sq = std::max(
                    max_sq,
                    hull[i].sq_distance_to(hull[j])
                );
            }
        }*/
        return std::sqrt(max_sq);
    }

    //need to make a dummy simple polygon, because the pole generation algorithm
    //relies on many of the methods provided by the simple polygon struct
    static Circle calculate_poi(const std::vector<Point>& points, float diameter) {
        SPolygon dummy{
            points,
            generate_bounding_box(points),
            calculate_area(points),
            diameter,
            Circle::try_new(Point{
                std::numeric_limits<float>::max(),
                std::numeric_limits<float>::max()
            }, std::numeric_limits<float>::max()),
            std::nullopt
        };

        return compute_pole(dummy);
    }

    /* ---------------- centroid ---------------- */
    //based on: https://en.wikipedia.org/wiki/Centroid#Of_a_polygon
    Point centroid() const noexcept {
        float cx = 0.0f;
        float cy = 0.0f;

        const std::size_t n = n_vertices();
        for (std::size_t i = 0; i < n; ++i) {
            std::size_t j = (i + 1 == n) ? 0 : i + 1;
            const auto& p1 = vertices[i];
            const auto& p2 = vertices[j];

            float cross = p1.x * p2.y - p2.x * p1.y;
            cx += (p1.x + p2.x) * cross;
            cy += (p1.y + p2.y) * cross;
        }

        cx /= (6.0f * area);
        cy /= (6.0f * area);
        return Point{ cx, cy };
    }

    /* ---------------- transforms (mutating like Rust) ---------------- */

    SPolygon& transform(const Transformation& t) {
        for (auto& p : vertices) {
            p.transform(t);
        }

        poi.transform(t);

        if (surrogate.has_value()) {
            surrogate->transform(t);
        }

        bbox = generate_bounding_box(vertices);
        return *this;
    }

    SPolygon& transform_from(const SPolygon& ref, const Transformation& t) {
        for (std::size_t i = 0; i < vertices.size(); ++i) {
            vertices[i].transform_from(ref.vertices[i], t);
        }

        poi.transform_from(ref.poi, t);

        if (surrogate.has_value() && ref.surrogate.has_value()) {
            surrogate->transform_from(*ref.surrogate, t);//(ref.surrogate_ref(), t);
        }

        bbox = generate_bounding_box(vertices);
        return *this;
    }

    SPolygon transform_clone(const Transformation& t) const noexcept {
        SPolygon copy = *this;
        copy.transform(t);
        return copy;
    }

    /* ---------------- collisions ---------------- */

    //based on the ray casting algorithm: https://en.wikipedia.org/wiki/Point_in_polygon#Ray_casting_algorithm
    [[nodiscard]] bool collides_with(const Point& point) const noexcept {
        if (!bbox.collides_with(point)) {
            return false;
        }

        //horizontal ray shot to the right.
        //Starting from the point to another point that is certainly outside the shape
        Point outside{ bbox.x_max + bbox.width(), point.y };
        

        Edge ray{ point, outside };

        std::size_t intersections = 0;
        //for (const Edge& e : edge_iter()) {
        for (std::size_t i = 0; i < vertices.size(); ++i) {
            const Point& a = vertices[i];
            const Point& b = vertices[(i + 1) % vertices.size()];
            
            Edge e{ a, b };
            //Check if the ray does not go through (or almost through) a vertex
            //This can result in funky behaviour, which could incorrect results
            //Therefore we handle this case
            // Wrap coordinates in FPA for approximate comparison
            FPA s_x(a.x);
            FPA s_y(a.y);
            FPA e_x(b.x);
            FPA e_y(b.y);
            FPA p_x(point.x);
            FPA p_y(point.y);
            // Ray passes through (or very close to) a vertex
            if ((s_y == p_y && s_x > p_x) ||
                (e_y == p_y && e_x > p_x))
            {
                // Only count intersection if the edge is below the ray
                if (s_y < p_y || e_y < p_y) {
                    ++intersections;
                }
            }
            else if (ray.collides_with(e)) {
                ++intersections;
            }
        }
        return (intersections % 2) == 1;
    }

    /*or faster [[nodiscard]]
    bool collides_with(const Point& point) const noexcept
    {
        if (!bbox.collides_with(point))
            return false;

        bool inside = false;
        const std::size_t n = vertices.size();

        for (std::size_t i = 0, j = n - 1; i < n; j = i++) {
            const Point& pi = vertices[i];
            const Point& pj = vertices[j];

            const bool intersect =
                ((pi.y > point.y) != (pj.y > point.y)) &&
                (point.x <
                    (pj.x - pi.x) * (point.y - pi.y) /
                    (pj.y - pi.y) + pi.x);

            if (intersect)
                inside = !inside;
        }

        return inside;
    }*/

    /* ---------------- distances ---------------- */

    float sq_distance_to(const Point& point) const {
        if (collides_with(point)) {
            return 0.0f;
        }

        float min_sq = std::numeric_limits<float>::max();
        //for (const auto& e : edge_iter()) {
        const std::size_t n = vertices.size();
        for (std::size_t i = 0; i < n; ++i) {
            const Point& a = vertices[i];
            const Point& b = vertices[(i + 1) % n];
            const Edge e{ a, b };
            min_sq = std::min(min_sq, e.sq_distance_to(point));
        }
        return min_sq;
    }

    float distance_to(const Point& point) const {
        return std::sqrt(sq_distance_to(point));
    }

    std::pair<GeoPosition, float> separation_distance(const Point& point) const {
        float d = distance_to(point);
        return {
            collides_with(point)
                ? GeoPosition::Interior
                : GeoPosition::Exterior,
            d
        };
    }

    //float sq_distance_to_hole(const Point& point) const {
    //    float min_sq = diameter;
    //    const std::size_t n = vertices.size();
    //    for (std::size_t i = 0; i < n; ++i) {
    //        const Point& a = vertices[i];
    //        const Point& b = vertices[(i + 1) % n];
    //        const Edge e{ a, b };
    //        min_sq = std::min(min_sq, e.sq_distance_to(point));
    //    }
    //    return min_sq;
    //}

    //std::pair<float, float> radius_centroid(const Point& point) const {
    //    float max_r = 0.0f;
    //    float min_r = diameter;
    //    for (std::size_t i: surrogate->convex_hull_indices) {
    //        float d = vertices[i].sq_distance_to(point);
    //        max_r = std::max(max_r, d);
    //        min_r = std::min(min_r, d);
    //    }
    //    return { min_r, max_r };
    //}

    /* ---------------- Rect ¡ú Polygon ---------------- */

    static SPolygon from_rect(const Rect& r) {
        return new_polygon({
            { r.x_min, r.y_min },
            { r.x_max, r.y_min },
            { r.x_max, r.y_max },
            { r.x_min, r.y_max }
            });
    }

    std::vector<std::size_t> convex_hull_to_indices() const {
        const auto& pts = vertices;

        std::vector<std::size_t> order(pts.size());
        std::iota(order.begin(), order.end(), 0);

        std::sort(order.begin(), order.end(),
            [&](std::size_t i, std::size_t j) {
                if (pts[i].x != pts[j].x) return pts[i].x < pts[j].x;
                return pts[i].y < pts[j].y;
            });

        std::vector<std::size_t> hull;
        hull.reserve(order.size());

        auto cross_idx = [&](std::size_t a,
            std::size_t b,
            std::size_t c) {
                return cross(pts[a], pts[b], pts[c]);
            };

        // lower
        constexpr float EPS = 1e-7f;
        for (auto i : order) {
            while (hull.size() >= 2 &&
                cross_idx(hull[hull.size() - 2],
                    hull[hull.size() - 1],
                    i) <= EPS) {
                hull.pop_back();
            }
            hull.push_back(i);
        }

        // upper
        std::size_t lower_size = hull.size();

        for (auto it = order.rbegin(); it != order.rend(); ++it) {
            std::size_t i = *it;
            while (hull.size() > lower_size &&
                cross_idx(hull[hull.size() - 2],
                    hull[hull.size() - 1],
                    i) <= EPS) {
                hull.pop_back();
            }
            hull.push_back(i);
        }

        hull.pop_back(); // remove duplicate
        return hull;
    }

    /// Reconstitutes the convex hull of an SPolygon using its surrogate
    std::vector<Point> convex_hull_from_surrogate() const {
        if (!surrogate.has_value()) {
            throw std::runtime_error("no surrogate present");
        }

        const auto& indices = surrogate->convex_hull_indices;

        std::vector<Point> result;
        result.reserve(indices.size());

        for (std::size_t i : indices) {
            result.push_back(vertices[i]);
        }

        return result;
    }
};