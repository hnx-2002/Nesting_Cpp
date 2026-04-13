#pragma once
constexpr std::size_t MAX_POI_TREE_DEPTH = 10;

//#include <array>

#include <deque>
#include <vector>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>
#include <limits>
#include "geometry/primitives.h"
#include "geometry/simple_polygon.h"
#include "geometry/polygon_holes.h"

struct POINode {
    std::size_t level;
    Rect bbox;
    float radius;
    float distance;

    POINode(const Rect& bbox_,
        std::size_t level_,
        const SPolygon& poly,
        const std::vector<Circle>& poles)
        : level(level_), bbox(bbox_), radius(bbox.diameter() / 2.0f)
    {
        const Point center = bbox.centroid();

        const bool centroid_inside =
            poly.collides_with(center) &&
            std::all_of(poles.begin(), poles.end(),
                [&](const Circle& c) {
                    return !c.collides_with(center);
                });

        float distance_to_border = std::numeric_limits<float>::max();

        // distance to polygon edges
        //for (const Edge& e : poly.edge_iter()) {
        const std::size_t n = poly.vertices.size();
        for (std::size_t i = 0; i < n; ++i) {
            const Point& a = poly.vertices[i];
            const Point& b = poly.vertices[(i + 1) % n];
            Edge e{ a, b };
            distance_to_border = std::min(
                distance_to_border,
                e.distance_to(center)
            );
        }

        // distance to existing poles
        for (const Circle& c : poles) {
            auto sep = c.separation_distance(center);
            distance_to_border = std::min(distance_to_border, sep.second);
        }

        distance = centroid_inside ? distance_to_border : -distance_to_border;
    }

    POINode(const Rect& bbox_,
        std::size_t level_,
        const PolygonWithHoles& poly,
        const std::vector<Circle>& poles)
        : level(level_), bbox(bbox_), radius(bbox.diameter() / 2.0f)
    {
        const Point center = bbox.centroid();

        const bool centroid_inside =
            poly.collides_with(center) &&
            std::all_of(poles.begin(), poles.end(),
                [&](const Circle& c) {
                    return !c.collides_with(center);
                });

        float distance_to_border = std::numeric_limits<float>::max();

        // distance to polygon edges
        for (const Edge& e : poly.edge_iter()) {
            distance_to_border = std::min(
                distance_to_border,
                e.distance_to(center)
            );
        }

        // distance to existing poles
        for (const Circle& c : poles) {
            auto sep = c.separation_distance(center);
            distance_to_border = std::min(distance_to_border, sep.second);
        }

        distance = centroid_inside ? distance_to_border : -distance_to_border;
    }
    /*POINode(const Rect&, std::size_t, const SPolygon&, const std::vector<Circle>&);

    POINode(const Rect&, std::size_t, const PolygonWithHoles&, const std::vector<Circle>&);*/

    template <typename Shape>
    bool split(const Shape& poly,
        const std::vector<Circle>& poles,
        std::vector<POINode>& out) const
    {
        if (level == 0) {
            return false;
        }

        auto quads = bbox.quadrants();
        if (quads[0] && quads[1] && quads[2] && quads[3]) {
            out = {POINode(*quads[0], level - 1, poly, poles),
                    POINode(*quads[1], level - 1, poly, poles),
                    POINode(*quads[2], level - 1, poly, poles),
                    POINode(*quads[3], level - 1, poly, poles)
            };
            return true;
        }
        else
            return false;
    }

    float distance_upperbound() const {
        return radius + distance;
    }
};

// Computes the *pole* - the largest circle which is both inside of `shape` while being outside all other `poles`.
//template <typename Shape>
Circle compute_pole(const SPolygon& shape,
    const std::vector<Circle>& poles)
{
    Rect square_bbox = shape.bbox.inflate_to_square();

    //POINode root(square_bbox, MAX_POI_TREE_DEPTH, shape, poles);
    std::deque<POINode> queue;
    queue.emplace_back(square_bbox, MAX_POI_TREE_DEPTH, shape, poles);

    //std::optional<Circle> best;

    /*auto best_distance = [&]() {
        return best ? best->radius : 0.0f;
        };*/
    Circle best{ {0.0f,0.0f}, 0.0f };
    float best_radius = 0.0f;
    bool found = false;

    while (!queue.empty()) {
        const POINode node = std::move(queue.front());
        queue.pop_front();

        //check if better than current best
        if (node.distance > best_radius) {
            best = Circle::try_new(node.bbox.centroid(), node.distance);
            best_radius = node.distance;
            found = true;
        }
        //see if worth it to split
        if (node.distance_upperbound() > best_radius) {
            //std::array<POINode, 4> children;
            std::vector<POINode> children;
            children.reserve(4);
            //auto children = node.split(shape, poles);
            if (node.split(shape, poles, children)) {
                for (const auto& child : children) {
                    queue.push_back(child);
                }
            }
        }
    }

    if (!found) {
        throw std::runtime_error(
            "no pole found with " +
            std::to_string(MAX_POI_TREE_DEPTH) +
            " levels of recursion"
        );
    }

    return best;
}

Circle compute_pole(const PolygonWithHoles& shape,
    const std::vector<Circle>& poles)
{
    Rect square_bbox = shape.bbox.inflate_to_square();

    //POINode root(square_bbox, MAX_POI_TREE_DEPTH, shape, poles);
    std::deque<POINode> queue;
    queue.emplace_back(square_bbox, MAX_POI_TREE_DEPTH, shape, poles);

    //std::optional<Circle> best;

    /*auto best_distance = [&]() {
        return best ? best->radius : 0.0f;
        };*/
    Circle best{ {0.0f,0.0f}, 0.0f };
    float best_radius = 0.0f;
    bool found = false;

    while (!queue.empty()) {
        const POINode node = std::move(queue.front());
        queue.pop_front();

        //check if better than current best
        if (node.distance > best_radius) {
            best = Circle::try_new(node.bbox.centroid(), node.distance);
            best_radius = node.distance;
            found = true;
        }
        //see if worth it to split
        if (node.distance_upperbound() > best_radius) {
            //std::array<POINode, 4> children;
            std::vector<POINode> children;
            children.reserve(4);
            //auto children = node.split(shape, poles);
            if (node.split(shape, poles, children)) {
                for (const auto& child : children) {
                    queue.push_back(child);
                }
            }
        }
    }

    if (!found) {
        throw std::runtime_error(
            "no pole found with " +
            std::to_string(MAX_POI_TREE_DEPTH) +
            " levels of recursion"
        );
    }

    return best;
}

//Generates a set of 'poles' for a shape according to specified coverage limits.
template <typename Shape> std::vector<Circle>
generate_surrogate_poles(const Shape& shape,
    const std::span<const std::pair<std::size_t, float>>& n_pole_limits)
    //const std::vector<std::pair<std::size_t, float>>& n_pole_limits)
{
    std::vector<Circle> all_poles;
    //all_poles.reserve(1000);
    all_poles.push_back(shape.poi);

    float total_pole_area = shape.poi.area();

    //Generate the poles until one of the pole number / coverage limits is reached
    while (true) {
        Circle next = compute_pole(shape, all_poles);

        total_pole_area += next.area();
        all_poles.push_back(next);

        float current_coverage = total_pole_area / shape.area;

        //check if any limit in the number of poles is reached at this coverage
        std::size_t active_limit =
            std::numeric_limits<std::size_t>::max();
        bool has_limit = false;

        for (const auto& [n_poles, coverage_threshold] : n_pole_limits) {
            if (current_coverage > coverage_threshold) {
                active_limit = std::min(active_limit, n_poles);
                has_limit = true;
            }
        }

        //stop generating if we are above the limit
        if (has_limit && all_poles.size() >= active_limit) {
            break;
        }

        if (all_poles.size() >= 1000) {
            throw std::runtime_error(
                "More than 1000 poles were generated, please check configuration"
            );
        }
    }

    return all_poles;
}

//template <typename Shape>
//Circle compute_pole(const Shape&, const std::vector<Circle>&);
//
//template <typename Shape> std::vector<Circle>
//generate_surrogate_poles(const Shape&,
//    const std::span<const std::pair<std::size_t, float>>&);