#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <utility>
#include <functional>
#include "geometry/geo_enums.h"
#include "geometry/transformation.h"
#include "util/fpa.h"

// A Point in 2D space with x and y coordinates
struct Point final {
    float x{};
    float y{};

    /* ---------- Construction ---------- */

    constexpr Point() noexcept = default;
    constexpr Point(float x_, float y_) noexcept : x(x_), y(y_) {}

    /* ---------- Distance ---------- */

    [[nodiscard]] constexpr float
        sq_distance_to(const Point& other) const noexcept {
        const float dx = x - other.x;
        const float dy = y - other.y;
        return dx * dx + dy * dy;
    }

    [[nodiscard]] float
        distance_to(const Point& other) const noexcept {
        return std::sqrt(sq_distance_to(other));
    }

    /* ---------- Transform ---------- */

    constexpr Point& transform(const Transformation& t) noexcept {
        const float px = x;
        const float py = y;

        x = t.c * px - t.s * py + t.tx;
        y = t.s * px + t.c * py + t.ty;
        return *this;
    }

    constexpr Point& transform_from(const Point& reference,
        const Transformation& t) noexcept {
        x = t.c * reference.x - t.s * reference.y + t.tx;
        y = t.s * reference.x + t.c * reference.y + t.ty;
        return *this;
    }

    /* ---------- Equality ---------- */

    [[nodiscard]] constexpr bool
        operator==(const Point& rhs) const noexcept {
        return x == rhs.x && y == rhs.y;
    }

    [[nodiscard]] constexpr bool
        operator!=(const Point& rhs) const noexcept {
        return x != rhs.x || y != rhs.y;
    }

    template <typename T>
    [[nodiscard]] constexpr bool collides_with(const T& other) const {//noexcept(noexcept(other.collides_with(*this)))
        return other.collides_with(*this);
    }
};

struct PointHash {
    size_t operator()(const Point& p) const {
        size_t h1 = std::hash<float>{}(p.x);
        size_t h2 = std::hash<float>{}(p.y);
        return h1 ^ (h2 + 0x9e3779b9 + (h1 << 6) + (h1 >> 2));
    }
};

struct Edge final {
    Point start;
    Point end;

    // =========================
    // Construction
    // =========================
    constexpr Edge() noexcept = default;

    constexpr Edge(const Point& s, const Point& e) noexcept
        : start(s), end(e) {
    }

    static Edge try_new(const Point& s, const Point& e) {
        if (s == e) {
            throw std::invalid_argument("degenerate edge: start == end");
        }
        return Edge{ s, e };
    }
    //or std::optional<Edge> return std::nullopt; or assert(s != e && "degenerate edge");

    // =========================
    // Geometry operations
    // =========================
    [[nodiscard]] constexpr float dx() const noexcept {
        return end.x - start.x;
    }

    [[nodiscard]] constexpr float dy() const noexcept {
        return end.y - start.y;
    }
    //extend the line at the front by distance d
    [[nodiscard]] Edge extend_at_front(float d) const noexcept {
        const float ddx = dx();
        const float ddy = dy();
        const float l = length();

        return Edge{ {start.x - ddx * (d / l), start.y - ddy * (d / l)}, end };
    }

    //extend the line at the back by distance d
    [[nodiscard]] Edge extend_at_back(float d) const noexcept {
        const float ddx = dx();
        const float ddy = dy();
        const float l = length();

        return Edge{ start, {end.x + ddx * (d / l), end.y + ddy * (d / l)} };
    }

    [[nodiscard]] Edge scale(float factor) const noexcept {
        const float ddx = dx();
        const float ddy = dy();
        const float s = (factor - 1.0f) * 0.5f;
        return Edge{ {start.x - ddx * s, start.y - ddy * s}, {end.x + ddx * s, end.y + ddy * s} };
    }

    [[nodiscard]] Edge reverse() const noexcept {
        return Edge{ end, start };
    }

    // =========================
    // Distance
    // =========================
    // Returns the closest point which lies on the edge to the given point
    Point closest_point_on_edge(const Point& p) const {
        const float x1 = start.x;
        const float y1 = start.y;
        const float x2 = end.x;
        const float y2 = end.y;

        const float a = p.x - x1;
        const float b = p.y - y1;
        const float c = x2 - x1;
        const float d = y2 - y1;

        const float len_sq = c * c + d * d;

        if (len_sq == 0.0f)
            return start;
        float param = (a * c + b * d) / len_sq;

        if (param < 0.0f) {
            return start;
        }
        else if (param > 1.0f) {
            return end;
        }

        return Point{ x1 + param * c, y1 + param * d };
    }

    [[nodiscard]] float distance_to(const Point& p) const noexcept {
        return std::sqrt(sq_distance_to(p));
    }

    [[nodiscard]] float sq_distance_to(const Point& p) const noexcept {
        const Point cp = closest_point_on_edge(p);
        const float dx = p.x - cp.x;
        const float dy = p.y - cp.y;
        return dx * dx + dy * dy;
    }

    // =========================
    // Bounds
    // =========================

    [[nodiscard]] constexpr float x_min() const noexcept {
        return std::min(start.x, end.x);
    }

    [[nodiscard]] constexpr float y_min() const noexcept {
        return std::min(start.y, end.y);
    }

    [[nodiscard]] constexpr float x_max() const noexcept {
        return std::max(start.x, end.x);
    }

    [[nodiscard]] constexpr float y_max() const noexcept {
        return std::max(start.y, end.y);
    }

    [[nodiscard]] float length() const noexcept {
        return start.distance_to(end);
    }

    [[nodiscard]] float sq_length() const noexcept {
        return start.sq_distance_to(end);
    }

    [[nodiscard]] Point centroid() const noexcept {
        return Point{
            (start.x + end.x) * 0.5f,
            (start.y + end.y) * 0.5f
        };
    }


    // =========================
    // Traits 
    // =========================

    Edge& transform(const Transformation& t) noexcept {
        start.transform(t);
        end.transform(t);
        return *this;
    }

    Edge transform_clone(const Transformation& t) const noexcept {
        Edge copy = *this;
        copy.transform(t);
        return copy;
    }

    Edge& transform_from(const Edge& ref, const Transformation& t) noexcept {
        start.transform_from(ref.start, t);
        end.transform_from(ref.end, t);
        return *this;
    }

    // =========================
    // Intersection
    // =========================

    [[nodiscard]] std::optional<Point> collides_at(const Edge& other) const noexcept {
        return edge_intersection(other, true);
    }

    [[nodiscard]] bool collides_with(const Edge& other) const noexcept {
        return edge_intersection(other, false).has_value();
    }

    /*[[nodiscard]] bool collides_with(const Rect& r) const noexcept {
        return r.collides_with(*this);
    }*/

    [[nodiscard]] constexpr bool
        operator==(const Edge& rhs) const noexcept {
        return start == rhs.start && end == rhs.end;
    }

    [[nodiscard]] constexpr bool
        operator!=(const Edge& rhs) const noexcept {
        return start != rhs.start || end != rhs.end;
    }

private:
    // =========================
    // Intersection helper
    // =========================

    [[nodiscard]] std::optional<Point> edge_intersection (const Edge& e2, bool calc_loc) const noexcept
    {
        // Bounding box early exit
        if (x_max() < e2.x_min() ||
            x_min() > e2.x_max() ||
            y_max() < e2.y_min() ||
            y_min() > e2.y_max())
            return std::nullopt;

        const float r_x = dx();
        const float r_y = dy();
        const float s_x = e2.dx();
        const float s_y = e2.dy();

        const float denom = r_x * s_y - r_y * s_x;
        if (denom == 0.0f)
            return std::nullopt;
        const float qp_x = e2.start.x - start.x;
        const float qp_y = e2.start.y - start.y;
        const float t = (qp_x * s_y - qp_y * s_x) / denom;
        const float u = (qp_x * r_y - qp_y * r_x) / denom;

        if (t < 0 || t > 1 || u < 0 || u > 1)
            return std::nullopt;

        if (!calc_loc)
            return Point{};

        return Point{
            start.x + t * r_x,
            start.y + t * r_y
        };
    }
};

// Axis-aligned rectangle
struct Rect
{
    float x_min;
    float y_min;
    float x_max;
    float y_max;

    /* =======================
        * Construction
        * ======================= */

    constexpr Rect(float xmin, float ymin, float xmax, float ymax) noexcept : x_min(xmin), y_min(ymin), x_max(xmax),
        y_max(ymax) {
    }

    static std::optional<Rect>
        try_new(float xmin, float ymin, float xmax, float ymax)
    {
        if (xmin < xmax && ymin < ymax)
            return Rect(xmin, ymin, xmax, ymax);
        return std::nullopt;
    }

    static std::optional<Rect>
        from_diagonal_corners(const Point& c1, const Point& c2) {
        float x_min = std::min(c1.x, c2.x);
        float y_min = std::min(c1.y, c2.y);
        float x_max = std::max(c1.x, c2.x);
        float y_max = std::max(c1.y, c2.y);
        return try_new(x_min, y_min, x_max, y_max);
    }

    [[nodiscard]] static constexpr Rect bbox(const Edge& e) noexcept {
        return Rect{ e.x_min(), e.y_min(), e.x_max(), e.y_max() };
    }

    /* =======================
        * Basic geometry
        * ======================= */

    constexpr float width() const noexcept { return x_max - x_min; }
    constexpr float height() const noexcept { return y_max - y_min; }

    [[nodiscard]] constexpr float area() const noexcept
    {
        return width() * height();
    }

    [[nodiscard]]
    float diameter() const noexcept
    {
        float dx = x_max - x_min;
        float dy = y_max - y_min;
        return std::sqrt(dx * dx + dy * dy);
    }

    [[nodiscard]] constexpr Point centroid() const noexcept
    {
        return Point{ (x_min + x_max) * 0.5f, (y_min + y_max) * 0.5f };
    }

    /* =======================
        * Spatial relations
        * ======================= */

    [[nodiscard]] GeoRelation relation_to(const Rect& other) const {
        if (!collides_with(other))
            return GeoRelation::Disjoint;

        if (x_min <= other.x_min && y_min <= other.y_min &&
            x_max >= other.x_max && y_max >= other.y_max)
            return GeoRelation::Surrounding;

        if (x_min >= other.x_min && y_min >= other.y_min &&
            x_max <= other.x_max && y_max <= other.y_max)
            return GeoRelation::Enclosed;

        return GeoRelation::Intersecting;
    };

    // GeoRelation almost_relation_to(const Rect& other) const;
    // tolerance-based version (implemented later if needed)
    [[nodiscard]] GeoRelation
        almost_relation_to(const Rect& other) const
    {
        if (!almost_collides_with(other)) {
            return GeoRelation::Disjoint;
        }

        // self surrounds other
        if (FPA(x_min) <= FPA(other.x_min) &&
            FPA(y_min) <= FPA(other.y_min) &&
            FPA(x_max) >= FPA(other.x_max) &&
            FPA(y_max) >= FPA(other.y_max))
        {
            return GeoRelation::Surrounding;
        }

        // self is enclosed by other
        if (FPA(x_min) >= FPA(other.x_min) &&
            FPA(y_min) >= FPA(other.y_min) &&
            FPA(x_max) <= FPA(other.x_max) &&
            FPA(y_max) <= FPA(other.y_max))
        {
            return GeoRelation::Enclosed;
        }

        return GeoRelation::Intersecting;
    }

    /* =======================
        * Transformations
        * ======================= */
        // Returns a new rectangle with the same centroid but inflated
        // to be the minimum square that contains `self`.
    Rect inflate_to_square() const
    {
        float w = width();
        float h = height();
        float dx = 0.0, dy = 0.0;

        if (h < w)      dy = (w - h) * 0.5;
        else if (w < h) dx = (h - w) * 0.5;

        return Rect(
            x_min - dx,
            y_min - dy,
            x_max + dx,
            y_max + dy
        );
    }

    // Returns a new rectangle with the same centroid but scaled by `factor`.
    Rect scale(float factor) const
    {
        float dx = width() * (factor - 1.0) * 0.5;
        float dy = height() * (factor - 1.0) * 0.5;
        return Rect(x_min - dx, y_min - dy,
            x_max + dx, y_max + dy);
    }

    // Returns a new rectangle with the same centroid as `self` but expanded by `dx` in both x-directions and by `dy` in both y-directions.
    // If the new rectangle is invalid (x_min >= x_max or y_min >= y_max), returns None.
    std::optional<Rect> resize_by(float dx, float dy) const
    {
        float nx0 = x_min - dx;
        float ny0 = y_min - dy;
        float nx1 = x_max + dx;
        float ny1 = y_max + dy;

        if (nx0 < nx1 && ny0 < ny1)
            return Rect(nx0, ny0, nx1, ny1);
        return std::nullopt;
    }

    /* =======================
        * Quadrants
        * ======================= */
        // For all quadrants, contains indices of the two neighbors of the quadrant at that index.
    static constexpr std::array<std::array<int, 2>, 4>
        QUADRANT_NEIGHBOR_LAYOUT{ {
            {{1,3}}, {{0,2}}, {{1,3}}, {{0,2}}
        } };

    // Returns the four corners of `self`, in the same order as [Rect::quadrants].
    std::array<Point, 4> corners() const
    {
        return { Point(x_max, y_max), Point(x_min, y_max), Point(x_min, y_min), Point(x_max, y_min) };
    }

    // Returns the four edges that make up `self`, in the same order as [Rect::quadrants].
    std::array<Edge, 4> edges() const {
        std::array<Point, 4> c = corners();
        return { Edge{c[0], c[1]}, Edge{c[1], c[2]},
        Edge{c[2], c[3]}, Edge{c[3], c[0]} };
    }

    // Returns the 4 quadrants of `self`.
    // Ordered in the same way as quadrants in a cartesian plane:
    // <https://en.wikipedia.org/wiki/Quadrant_(plane_geometry)>
    std::array<std::optional<Rect>, 4> quadrants() const
    {
        Point mid = centroid();
        std::array<Point, 4> c = corners();
        return { from_diagonal_corners(c[0], mid),
            from_diagonal_corners(c[1], mid),
            from_diagonal_corners(c[2], mid),
            from_diagonal_corners(c[3], mid) };
    }

    /* =======================
        * Set operations
        * ======================= */

    [[nodiscard]] static std::optional<Rect>
        intersection(const Rect& a, const Rect& b)
    {
        float xmin = std::max(a.x_min, b.x_min);
        float ymin = std::max(a.y_min, b.y_min);
        float xmax = std::min(a.x_max, b.x_max);
        float ymax = std::min(a.y_max, b.y_max);

        if (xmin < xmax && ymin < ymax)
            return Rect{ xmin, ymin, xmax, ymax };
        return std::nullopt;
    }

    static Rect bounding_rect(const Rect& a, const Rect& b)
    {
        return Rect{
            std::min(a.x_min, b.x_min),
            std::min(a.y_min, b.y_min),
            std::max(a.x_max, b.x_max),
            std::max(a.y_max, b.y_max)
        };
    }

    /* =======================
        * Collision tests
        * ======================= */

    bool collides_with(const Rect& other) const noexcept
    {
        return std::max(x_min, other.x_min) <= std::min(x_max, other.x_max) &&
            std::max(y_min, other.y_min) <= std::min(y_max, other.y_max);
    }

    [[nodiscard]] bool
        almost_collides_with(const Rect& other) const
    {
        return FPA(std::max(x_min, other.x_min)) <=
            FPA(std::min(x_max, other.x_max))
            && FPA(std::max(y_min, other.y_min)) <=
            FPA(std::min(y_max, other.y_max));
    }

    bool collides_with(const Point& p) const noexcept {
        return p.x >= x_min && p.x <= x_max &&
            p.y >= y_min && p.y <= y_max;
    }

    bool collides_with(const Edge& e) const {
        //First check if the bounding boxes of the rectangle and edge overlap
        if (std::max(e.x_min(), x_min) > std::min(e.x_max(), x_max) ||
            std::max(e.y_min(), y_min) > std::min(e.y_max(), y_max))
            return false;

        // Edge has at least one end point in the rectangle
        if (collides_with(e.start) || collides_with(e.end))
            return true;

        //All corners need to be on the same side of the edge for there to be no intersection.
        //Meaning the 2D cross-products should be either all positive or all negative
        const float dx = e.end.x - e.start.x;
        const float dy = e.end.y - e.start.y;

        auto c = corners();
        bool all_pos = true;
        bool all_neg = true;

        for (const auto& p : c) {
            float cross = (p.x - e.start.x) * dy -
                (p.y - e.start.y) * dx;
            all_pos &= (cross > 0.0f);
            all_neg &= (cross < 0.0f);
        }
        return !(all_pos || all_neg);
    }

    /* =======================
        * Distance queries
        * ======================= */

    float sq_distance_to(const Point& p) const noexcept {
        float d = 0.0f;
        if (p.x < x_min) d += (p.x - x_min) * (p.x - x_min);
        else if (p.x > x_max) d += (p.x - x_max) * (p.x - x_max);

        if (p.y < y_min) d += (p.y - y_min) * (p.y - y_min);
        else if (p.y > y_max) d += (p.y - y_max) * (p.y - y_max);
        return d;
    }

    float distance_to(const Point& p) const noexcept
    {
        return std::sqrt(sq_distance_to(p));
    }

    std::pair<GeoPosition, float>
        separation_distance(const Point& p) const {
        auto r = sq_separation_distance(p);
        return { r.first, std::sqrt(r.second) };
    }

    std::pair<GeoPosition, float>
        sq_separation_distance(const Point& p) const {
        if (!collides_with(p))
            return { GeoPosition::Exterior, sq_distance_to(p) };

        float d = std::min({
            std::fabs(p.x - x_min),
            std::fabs(p.x - x_max),
            std::fabs(p.y - y_min),
            std::fabs(p.y - y_max)
            });
        return { GeoPosition::Interior, d * d };
    }
};

struct Circle {
    Point center;
    float radius;

    // =========================
    // Construction
    // =========================
    constexpr Circle(const Point& c, float r) noexcept
        : center(c), radius(r) {
    }

    static Circle try_new(const Point& c, float r) {
        if (!std::isfinite(r) || r < 0.0f) {
            throw std::invalid_argument("invalid circle radius");
        }
        if (!std::isfinite(c.x) || !std::isfinite(c.y)) {
            throw std::invalid_argument("invalid circle center");
        }
        return Circle{ c, r };
    }
    /*[[nodiscard]]
    static std::optional<Circle> try_new(const Point& c, float r) noexcept
    {
        if (!std::isfinite(r) || r < 0.0f)
            return std::nullopt;
        if (!std::isfinite(c.x) || !std::isfinite(c.y))
            return std::nullopt;

        return Circle{ c, r };
    }*/

    // =========================
    // Bounding circle
    // =========================
    // Returns the smallest possible circle that fully contains all ```circles```
    template <typename It>
    static Circle bounding_circle(It begin, It end) {
        if (begin == end) {
            throw std::invalid_argument("no circles provided");
        }

        Circle bounding = *begin;
        ++begin;

        for (; begin != end; ++begin) {
            const Circle& c = *begin;

            const float d = bounding.center.distance_to(c.center);

            if (bounding.radius < d + c.radius) {
                Edge diameter{
                    bounding.center,
                    c.center
                };

                diameter = diameter
                    .extend_at_front(bounding.radius)
                    .extend_at_back(c.radius);

                bounding.center = diameter.centroid();
                bounding.radius = diameter.length() * 0.5f;
            }
        }
        return bounding;
    }

    // Convenience overload
    template <typename Container>
    static Circle bounding_circle(const Container& circles) {
        return bounding_circle(circles.begin(), circles.end());
    }

    // =========================
    // Geometry
    // =========================
    [[nodiscard]]
    float area() const noexcept
    {
        return radius * radius * std::numbers::pi_v<float>;
    }

    [[nodiscard]]
    Rect bbox() const noexcept {
        return Rect{
            center.x - radius,
            center.y - radius,
            center.x + radius,
            center.y + radius};
    }

    [[nodiscard]] float diameter() const noexcept {
    return radius * 2.0f;
    }

    // =========================
    // Transforms
    // =========================
    Circle& transform(const Transformation& t) noexcept {
        center.transform(t);
        return *this;
    }

    Circle& transform_from(const Circle& ref,
    const Transformation& t) noexcept {
        center.transform_from(ref.center, t);
        return *this;
    }

    Circle transform_clone(const Transformation& t) const noexcept {
        Circle copy = *this;
        copy.transform(t);
        return copy;
    }

    // =========================
    // Collision tests
    // =========================
    [[nodiscard]] bool collides_with(const Circle& other) const noexcept {
    const float dx = center.x - other.center.x;
    const float dy = center.y - other.center.y;
    const float r = radius + other.radius;
    return dx * dx + dy * dy < r * r;
    }

    [[nodiscard]] bool collides_with(const Edge& e) const noexcept {
    return e.sq_distance_to(center) < radius * radius;
    }

    [[nodiscard]] bool collides_with(const Rect& r) const noexcept {
    //x and y coordinates inside the rectangle, closest to the circle center
    const float nx = std::clamp(center.x, r.x_min, r.x_max);
    const float ny = std::clamp(center.y, r.y_min, r.y_max);

    const float dx = nx - center.x;
    const float dy = ny - center.y;
    return dx * dx + dy * dy < radius * radius;
    }

    [[nodiscard]] bool collides_with(const Point& p) const noexcept {
    return p.sq_distance_to(center) < radius * radius;
    }

    // =========================
    // Distance to Point
    // =========================
    [[nodiscard]]
    float sq_distance_to(const Point& p) const noexcept
    {
    const float d2 = p.sq_distance_to(center);
    const float r2 = radius * radius;

    if (d2 <= r2)
        return 0.0f;

    const float d = std::sqrt(d2);
    const float sep = d - radius;
    return sep * sep;
    }

    [[nodiscard]]
    float distance_to(const Point& p) const noexcept
    {
    const float d2 = p.sq_distance_to(center);
    const float r2 = radius * radius;

    if (d2 <= r2)
        return 0.0f;

    return std::sqrt(d2) - radius;
    }

    // =========================
    // Separation distance: Point
    // =========================
    std::pair<GeoPosition, float> separation_distance(const Point& p) const {
    const float d = std::sqrt(p.sq_distance_to(center));

    if (d < radius) {
        return { GeoPosition::Interior, radius - d };
    }
    else {
        return { GeoPosition::Exterior, d - radius };
    }
    }

    std::pair<GeoPosition, float> sq_separation_distance(const Point& p) const {
    const float d = p.sq_distance_to(center);
    const float sd = radius * radius - d;
    if (sd > 0) {
        return { GeoPosition::Interior, sd };
    }
    else {
        return { GeoPosition::Exterior, -sd };
    }
    }

    // =========================
    // Distance to Circle
    // =========================
    [[nodiscard]]
    float distance_to(const Circle& other) const noexcept
    {
    const float d2 = center.sq_distance_to(other.center);
    const float r = radius + other.radius;
    const float r2 = r * r;

    if (d2 <= r2)
        return 0.0f;

    return std::sqrt(d2) - r;
    }

    [[nodiscard]]
    float sq_distance_to(const Circle& other) const noexcept
    {
    const float d = distance_to(other);
    return d * d;
    }

    // =========================
    // Distance to Edge
    // =========================
    [[nodiscard]]
    float distance_to(const Edge& e) const noexcept
    {
    const float d = e.distance_to(center);
    return d <= radius ? 0.0f : d - radius;
    }

    [[nodiscard]]
    float sq_distance_to(const Edge& e) const noexcept
    {
    const float d = distance_to(e);
    return d * d;
    }

    [[nodiscard]] constexpr bool
        operator==(const Circle& rhs) const noexcept {
        return center == rhs.center && radius == rhs.radius;
    }
};