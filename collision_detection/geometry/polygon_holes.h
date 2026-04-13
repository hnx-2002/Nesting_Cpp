#pragma once

#include <vector>
#include <stdexcept>
#include <optional>
#include <cmath>
#include <limits>

#include "geo_enums.h"
#include "surrogate/sp_surrogate.h"

#include "primitives.h"
#include "simple_polygon.h" 

class Transformation;
struct PolygonWithHoles;
Circle compute_pole(const PolygonWithHoles& shape, const std::vector<Circle>& poles = {});
// A polygon with holes:
// - One outer simple polygon 
// - Zero or more hole polygons 
struct PolygonWithHoles {
    /* ---------------- data ---------------- */

    SPolygon outer;
    std::vector<SPolygon> holes;

    Rect bbox;
    float area;
    float diameter;
    Circle poi;
    std::optional<SPSurrogate> surrogate;
    /*std::vector<SPSurrogate> surrogate;//if recomputed for many times
    bool surrogate_ready = false;*/

    /* ---------------- construction ---------------- */

    static PolygonWithHoles new_polygon(
        SPolygon outer_polygon,
        std::vector<SPolygon> hole_polygons = {}
    ) {
        if (outer_polygon.area <= 0.0f) {
            throw std::runtime_error("Outer polygon must have positive area");
        }

        float total_area = outer_polygon.area;
        // Validate holes
        for (auto& h : hole_polygons) {
            if (h.area <= 0.0f) {
                throw std::runtime_error("Hole polygons must have positive area before orientation fix");
            }
            total_area -= h.area;
            // Ensure holes are clockwise
            //if (SPolygon::calculate_area(h.vertices) > 0.0f) {
                /*std::reverse(h.vertices.begin(), h.vertices.end());
                h.area = -h.area;*/
            //}
        }

        //Rect bb = outer_polygon.bbox;

        if (total_area <= 0.0f) {
            throw std::runtime_error("Polygon-with-holes has zero or negative area");
        }

        Rect bb = outer_polygon.bbox;
        float d = outer_polygon.diameter;
        Circle poi = calculate_poi(outer_polygon, hole_polygons, total_area);
        return PolygonWithHoles{ std::move(outer_polygon), std::move(hole_polygons),
        bb, total_area, d, poi, std::nullopt };
    }

    /* ---------------- access ---------------- */

    std::size_t n_holes() const noexcept {
        return holes.size();
    }

    const SPolygon& hole(std::size_t i) const {
        return holes.at(i);
    }

    /* ---------------- surrogate ---------------- */
    // to change holes surrogate to be constructed like exterior
    void generate_surrogate(const SPSurrogateConfig& config) {
        if (surrogate.has_value() && surrogate->config == config) {
            return;
        }
        surrogate = SPSurrogate(*this, config);
    }

    /*const std::vector<SPSurrogate>& surrogate_ref() const {
        if (!surrogate.has_value()) {
            throw std::runtime_error("surrogate not generated");
        }
        return *surrogate;
    }*/

    /* ---------------- geometry ---------------- */
    std::size_t n_vertices() const noexcept {
        std::size_t sum = outer.n_vertices();
        for (const auto& h : holes) {
            sum += h.n_vertices();
        }
        return sum;
    }

    std::vector<Edge> edge_iter() const {
        std::vector<Edge> edges = outer.edge_iter();
        edges.reserve(n_vertices());
        for (const auto& h : holes) {
            std::vector<Edge> h_edges = h.edge_iter();
            edges.insert(edges.end(), h_edges.begin(), h_edges.end());
        }
        return edges;
    }

    static Circle calculate_poi(const SPolygon& outer,
        const std::vector<SPolygon>& holes,
        float area
    ) {
        // Dummy wrapper to reuse existing pole code
        PolygonWithHoles dummy{
            outer,
            holes,
            outer.bbox,
            area,
            outer.diameter,
            Circle::try_new(Point{
                std::numeric_limits<float>::max(),
                std::numeric_limits<float>::max()
            }, std::numeric_limits<float>::max()),
            std::nullopt
        };
        
        return compute_pole(dummy);
    }

    /* ---------------- transforms ---------------- */

    PolygonWithHoles& transform(const Transformation& t) {
        outer.transform(t);

        for (auto& h : holes) {
            h.transform(t);
        }

        poi.transform(t);

        if (surrogate) {
            surrogate->transform(t);
        }

        bbox = outer.bbox;
        /*for (const auto& h : holes) {
            bbox = Rect::try_new(
                std::min(bbox.x_min, h.bbox.x_min),
                std::min(bbox.y_min, h.bbox.y_min),
                std::max(bbox.x_max, h.bbox.x_max),
                std::max(bbox.y_max, h.bbox.y_max)
            );
        }*/

        return *this;
    }

    PolygonWithHoles transform_clone(const Transformation& t) const noexcept {
        PolygonWithHoles copy = *this;
        copy.transform(t);
        return copy;
    }

    void transform_from(const PolygonWithHoles& ref, const Transformation& t) {
        outer.transform_from(ref.outer, t);
        for (std::size_t i = 0; i < holes.size(); i++) {
            holes[i].transform_from(ref.holes[i], t);
        }
        poi.transform_from(ref.poi, t);

        if (surrogate.has_value() && ref.surrogate.has_value()) {
            const auto& ref_surrogate = *ref.surrogate;//ref.surrogate_ref();
            surrogate->transform_from(ref_surrogate, t);
        }

        bbox = outer.bbox;
    }

    /* ---------------- collisions ---------------- */

    bool collides_with(const Point& point) const noexcept {
        if (!bbox.collides_with(point)) {
            return false;
        }

        if (!outer.collides_with(point)) {
            return false;
        }

        for (const auto& h : holes) {
            if (h.collides_with(point)) {
                return false;
            }
        }

        return true;
    }

    /* ---------------- distances ---------------- */

    float sq_distance_to(const Point& point) const noexcept {//??
        if (!bbox.collides_with(point))
            return outer.sq_distance_to(point);

        // Outside outer polygon
        if (!outer.collides_with(point))
            return outer.sq_distance_to(point);

        // Inside outer ¡ª check holes
        for (const auto& h : holes) {
            if (!h.bbox.collides_with(point))
                continue;
            if (h.collides_with(point)) {
                // inside hole ¡ú distance to hole boundary
                float min_sq = std::numeric_limits<float>::max();
                //for (const auto& e : edge_iter()) {
                const std::size_t n = h.vertices.size();
                for (std::size_t i = 0; i < n; ++i) {
                    const Point& a = h.vertices[i];
                    const Point& b = h.vertices[(i + 1) % n];
                    const Edge e{ a, b };
                    min_sq = std::min(min_sq, e.sq_distance_to(point));
                }
                return min_sq;
            }
        }

        // Inside valid region
        return 0.0f;
    }

    float distance_to(const Point& point) const noexcept {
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
};