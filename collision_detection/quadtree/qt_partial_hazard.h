#pragma once

#include <vector>
#include <cassert>
#include <limits>
#include <algorithm>

#include "geometry/primitives.h"
#include "geometry/simple_polygon.h"
#include "geometry/polygon_holes.h"

/// Defines a set of edges from a hazard that is partially active in a quadtree node.
class QTHazPartial {
public:
    /// The edges that are active in the quadtree-node
    std::vector<Edge> edges;

    /// A bounding box that guarantees all edges are contained within it (used for fail fast)
    Rect ff_bbox;

public:
    QTHazPartial() noexcept = default;

    QTHazPartial(std::vector<Edge> edges_, const Rect& bbox)
        : edges(std::move(edges_)), ff_bbox(bbox) {
    }

    /// Construct from the entire polygon shape
    static QTHazPartial from_entire_shape(const SPolygon& shape) noexcept {
        std::vector<Edge> edges;
        const std::size_t n = shape.n_vertices();
        edges.reserve(n);
        for (std::size_t i = 0; i < n; ++i) {
            std::size_t j = (i + 1 == n) ? 0 : i + 1;
            edges.emplace_back(shape.vertices[i], shape.vertices[j]);
        }

        return QTHazPartial(std::move(edges), shape.bbox);
    }

    static QTHazPartial from_entire_shape(const PolygonWithHoles& shape) noexcept {
        std::vector<Edge> edges;
        const std::size_t n = shape.n_vertices();
        edges.reserve(n); 
        const std::size_t n_outer = shape.outer.n_vertices();
        for (std::size_t i = 0; i < n_outer; ++i) {
            std::size_t j = (i + 1 == n_outer) ? 0 : i + 1;
            edges.emplace_back(shape.outer.vertices[i], shape.outer.vertices[j]);
        }
        for (const auto& h : shape.holes) {
            const std::size_t n_hole = h.n_vertices();
            for (std::size_t i = 0; i < n_hole; ++i) {
                std::size_t j = (i + 1 == n_hole) ? 0 : i + 1;
                edges.emplace_back(h.vertices[i], h.vertices[j]);
            }
        }

        return QTHazPartial(std::move(edges), shape.bbox);
    }

    /// Construct a child partial hazard from a parent with restricted edges
    static QTHazPartial from_parent(
        const QTHazPartial& parent,
        std::vector<Edge> restricted_edges
    ) {
#ifndef NDEBUG
        assert(!restricted_edges.empty());
        // Ensure all restricted edges belong to the parent
        for (const Edge& e : restricted_edges) {
            assert(std::find(parent.edges.begin(),
                parent.edges.end(),
                e) != parent.edges.end());
        }
#endif
        // If the edges cover the entire shape, use the shape's bounding box
        Rect bbox = parent.ff_bbox;
        
        if (parent.edges.size() != restricted_edges.size()) {
            // Otherwise, calculate the bounding box from the edges
            float x_min = std::numeric_limits<float>::infinity();
            float y_min = std::numeric_limits<float>::infinity();
            float x_max = -std::numeric_limits<float>::infinity();
            float y_max = -std::numeric_limits<float>::infinity();

            for (const Edge& e : restricted_edges) {
                x_min = std::min({ x_min, e.start.x, e.end.x });
                y_min = std::min({ y_min, e.start.y, e.end.y });
                x_max = std::max({ x_max, e.start.x, e.end.x });
                y_max = std::max({ y_max, e.start.y, e.end.y });
            }

            if (x_min < x_max && y_min < y_max) {
                bbox = Rect{ x_min, y_min, x_max, y_max };
            }
            // If the edges are all aligned to an axis, use the shape's bounding box
        }

        return QTHazPartial(std::move(restricted_edges), bbox);
    }

    /// Number of active edges
    std::size_t n_edges() const noexcept {
        return edges.size();
    }

    bool collides_with(const Edge& edge) const {
        // Fail-fast: bounding box check
        if (!ff_bbox.collides_with(edge)) {
            return false;
        }

        // Precise edge intersection check
        for (const Edge& e : edges) {
            if (edge.collides_with(e)) {
                return true;
            }
        }
        return false;
    }

    template <typename Entity>
    bool collides_with(const Entity& entity) const {
        // Fail-fast: bounding box check
        if (!entity.collides_with(ff_bbox)) {
            return false;
        }

        // Precise edge intersection check
        for (const Edge& e : edges) {
            if (entity.collides_with(e)) {
                return true;
            }
        }
        return false;
    }
};