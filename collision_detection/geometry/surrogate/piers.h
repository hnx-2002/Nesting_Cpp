#pragma once

#include <vector>
#include <cmath>
#include <algorithm>
#include <stdexcept>
#include <span>
#include <limits>
#include <iostream>
#include <numbers>

#include "geometry/primitives.h"
#include "geometry/simple_polygon.h"
#include "geometry/polygon_holes.h"
#include "geometry/transformation.h"

// =======================
// Tunable constants
// =======================

#ifdef NDEBUG
static constexpr std::size_t RAYS_PER_ANGLE = 200;
static constexpr std::size_t N_ANGLES = 90;
static constexpr std::size_t N_POINTS_PER_DIMENSION = 100;
#else
static constexpr std::size_t RAYS_PER_ANGLE = 10;
static constexpr std::size_t N_ANGLES = 4;
static constexpr std::size_t N_POINTS_PER_DIMENSION = 10;
#endif

static constexpr float CLIPPING_TRIM = 0.999f;
static constexpr float ACTION_RADIUS_RATIO = 0.10f;

inline float sqr(float x) { return x * x; }

inline std::vector<float>
min_distances_to_poles(
    const std::vector<Point>& points,
    const std::span<const Circle>& poles,
    float forfeit_distance
) {
    std::vector<float> result(points.size(), forfeit_distance);

    for (std::size_t i = 0; i < points.size(); ++i) {
        for (const auto& c : poles) {
            if (result[i] == 0.0f) break;//added
            result[i] = std::min(result[i], c.sq_distance_to(points[i]));
        }
    }

    return result;
}

//every point in the grid gets a certain score, sum of all these scores is the loss function
//the score depends on how close it is to being "represented" by either a pole or a ray
//rays have a certain radius of influence, outside which they don't count. Poles have no such radius
//the score is the squared distance to the closest ray or pole
inline float
loss_function(
    const Edge& new_ray,
    const std::vector<Point>& points,
    const std::vector<float>& min_dist_rays,
    const std::vector<float>& min_dist_poles,
    float radius_of_ray_influence
) {
    float loss = 0.0f;

    for (std::size_t i = 0; i < points.size(); ++i) {
        const float d_new = new_ray.sq_distance_to(points[i]);
        const float d_ray = std::min(min_dist_rays[i], d_new);

        float d;
        if (d_ray < radius_of_ray_influence) {
            d = std::min(min_dist_poles[i], d_ray);
        }
        else {
            d = min_dist_poles[i];
        }

        loss += d;
    }

    return loss;
}

inline std::vector<Transformation> generate_ray_transformations(
    const Rect& bbox,
    std::size_t rays_per_angle,
    std::size_t n_angles
) {
    std::vector<Transformation> translations;

    const float dx = bbox.width() / static_cast<float>(rays_per_angle);
    for (std::size_t i = 0; i < rays_per_angle; ++i) {
        const float x = bbox.x_min + dx * static_cast<float>(i);
        translations.emplace_back(1.0f, 0.0f, x, 0.0f);
    }
    //rotate the translations by each angle
    std::vector<Transformation> result;
    result.reserve(rays_per_angle * n_angles);

    for (std::size_t i = 0; i < n_angles; ++i) {
        const float angle =
            static_cast<float>(i) * std::numbers::pi_v<float> /
            static_cast<float>(n_angles);

        for (auto& t : translations) {
            result.push_back(t.rotate(angle));
        }
    }

    return result;
}

//clips a ray against the border of a polygon, potentially creating multiple "clips"
inline std::vector<Edge>
clip(const SPolygon& shape, const Edge& ray) {
    // Ray endpoints must be outside polygon
    if (shape.collides_with(ray.start) ||
        shape.collides_with(ray.end)) {
        throw std::logic_error("ray endpoints must be outside shape");
    }
    //collect all intersections of the ray with the shape, sorted by distance to the ray's start
    std::vector<Point> intersections;

    //for (const auto& edge : shape.edge_iter()) {
    const std::size_t n = shape.vertices.size();
    for (std::size_t i = 0; i < n; ++i) {
        const Point& a = shape.vertices[i];
        const Point& b = shape.vertices[(i + 1) % n];
        Edge e{ a, b };
        if (auto ip = e.collides_at(ray)) {
            intersections.push_back(*ip);
        }
    }

    std::sort(intersections.begin(), intersections.end(),
        [&](const Point& a, const Point& b) {
            return ray.start.sq_distance_to(a) <
                ray.start.sq_distance_to(b);
        });

    //every pair of (sorted) intersections defines a clipped line
    std::vector<Edge> result;
    for (std::size_t i = 0; i + 1 < intersections.size(); i += 2) {
        const Point& s = intersections[i];
        const Point& e = intersections[i + 1];

        if (s != e) {
            result.push_back(
                Edge::try_new(s, e).scale(CLIPPING_TRIM)
            );
        }
    }

    return result;
}

inline std::vector<Edge> clip(const PolygonWithHoles& shape, const Edge& ray) {
    // Ray endpoints must be outside polygon
    if (shape.collides_with(ray.start) ||
        shape.collides_with(ray.end)) {
        throw std::logic_error("ray endpoints must be outside shape");
    }
    //collect all intersections of the ray with the shape, sorted by distance to the ray's start
    std::vector<Point> intersections;

    for (const auto& edge : shape.edge_iter()) {
        if (auto ip = edge.collides_at(ray)) {
            intersections.push_back(*ip);
        }
    }

    std::sort(intersections.begin(), intersections.end(),
        [&](const Point& a, const Point& b) {
            return ray.start.sq_distance_to(a) <
                ray.start.sq_distance_to(b);
        });

    //every pair of (sorted) intersections defines a clipped line
    std::vector<Edge> result;
    for (std::size_t i = 0; i + 1 < intersections.size(); i += 2) {
        const Point& s = intersections[i];
        const Point& e = intersections[i + 1];

        if (s != e) {
            result.push_back(
                Edge::try_new(s, e).scale(CLIPPING_TRIM)
            );
        }
    }

    return result;
}

inline std::vector<Point>
generate_unrepresented_point_grid(
    const Rect& bbox,
    const SPolygon& shape,
    const std::span<const Circle>& poles,
    std::size_t n_points_per_dimension
) {
    std::vector<Point> result;

    for (std::size_t ix = 0; ix < n_points_per_dimension; ++ix) {
        const float x =
            bbox.x_min +
            (bbox.x_max - bbox.x_min) *
            static_cast<float>(ix) /
            static_cast<float>(n_points_per_dimension - 1);

        for (std::size_t iy = 0; iy < n_points_per_dimension; ++iy) {
            const float y =
                bbox.y_min +
                (bbox.y_max - bbox.y_min) *
                static_cast<float>(iy) /
                static_cast<float>(n_points_per_dimension - 1);

            Point p{ x, y };
            //select the points inside the shape
            if (!shape.collides_with(p)) continue;
            //points should not be inside any pole
            bool covered = false;
            for (const auto& c : poles) {
                if (c.collides_with(p)) {
                    covered = true;
                    break;
                }
            }

            if (!covered) {
                result.push_back(p);
            }
        }
    }

    return result;
}

inline std::vector<Point>
generate_unrepresented_point_grid(
    const Rect& bbox,
    const PolygonWithHoles& shape,
    const std::span<const Circle>& poles,
    std::size_t n_points_per_dimension
) {
    std::vector<Point> result;

    for (std::size_t ix = 0; ix < n_points_per_dimension; ++ix) {
        const float x =
            bbox.x_min +
            (bbox.x_max - bbox.x_min) *
            static_cast<float>(ix) /
            static_cast<float>(n_points_per_dimension - 1);

        for (std::size_t iy = 0; iy < n_points_per_dimension; ++iy) {
            const float y =
                bbox.y_min +
                (bbox.y_max - bbox.y_min) *
                static_cast<float>(iy) /
                static_cast<float>(n_points_per_dimension - 1);

            Point p{ x, y };
            //select the points inside the shape
            if (!shape.collides_with(p)) continue;
            //points should not be inside any pole
            bool covered = false;
            for (const auto& c : poles) {
                if (c.collides_with(p)) {
                    covered = true;
                    break;
                }
            }

            if (!covered) {
                result.push_back(p);
            }
        }
    }

    return result;
}

// Generates a set of `n` *piers* - line segments fully contained within `shape`.
/// This function generates them in such a way as to *cover* areas of the `shape` that are
/// poorly represented by `poles` as well as possible.
inline std::vector<Edge> generate_piers(
    const SPolygon& shape,
    std::size_t n,
    const std::span<const Circle>& poles
) {
    if (n == 0) {
        return {};
    }
    //Start by creating a set of N_TESTS_PER_ANGLE vertical lines across the bounding box
    const Rect bbox = shape.bbox;
    const Rect expanded_bbox = bbox.inflate_to_square();
    const Point centroid = shape.centroid();

    // Base vertical ray through centroid
    const Edge base_ray = Edge::try_new(
        Point(centroid.x, centroid.y - 2.0f * expanded_bbox.height()),
        Point(centroid.x, centroid.y + 2.0f * expanded_bbox.height())
    );

    const std::vector<Transformation> transformations =
        generate_ray_transformations(expanded_bbox, RAYS_PER_ANGLE, N_ANGLES);

    // Transform the base edge by each transformation
    std::vector<Edge> rays;
    rays.reserve(transformations.size());
    for (const auto& t : transformations) {
        rays.push_back(base_ray.transform_clone(t));
    }

    // Clip rays to polygon
    std::vector<Edge> clipped_rays;
    for (const auto& r : rays) {
        auto clips = clip(shape, r);
        clipped_rays.insert(clipped_rays.end(), clips.begin(), clips.end());
    }

    const auto grid =
        generate_unrepresented_point_grid(
            expanded_bbox,
            shape,
            poles,
            N_POINTS_PER_DIMENSION
        );

    std::vector<Edge> selected_piers;
    selected_piers.reserve(n);

    const float radius_of_ray_influence =
        sqr(ACTION_RADIUS_RATIO * expanded_bbox.width());

    const float forfeit_distance =
        sqr(bbox.width()) + sqr(bbox.height());

    std::vector<float> min_dist_poles =
        min_distances_to_poles(grid, poles, forfeit_distance);

    std::vector<float> min_dist_rays(grid.size(), forfeit_distance);
    std::vector<std::size_t> best_index_prev;
    best_index_prev.reserve(n);
    best_index_prev.push_back(clipped_rays.size());

    for (std::size_t iter = 0; iter < n; ++iter) {
        float best_loss = std::numeric_limits<float>::infinity();
        //const Edge* best_ray = nullptr;
        std::size_t best_index = clipped_rays.size();

        for (std::size_t i = 0; i < clipped_rays.size(); ++i) {
            float loss = loss_function(
                clipped_rays[i],
                grid,
                min_dist_rays,
                min_dist_poles,
                radius_of_ray_influence
            );

            if (loss < best_loss) {
                best_loss = loss;
                best_index = i;
            }
        }

        if (best_index == clipped_rays.size()) {
            throw std::runtime_error("no ray found");
        }
        if (std::any_of(best_index_prev.begin(), best_index_prev.end(),
            [&](std::size_t x) { return x == best_index; })) break;
        best_index_prev.push_back(best_index);
        const Edge& best_ray = clipped_rays[best_index];
        selected_piers.push_back(best_ray);
        // Incremental update 
        for (std::size_t i = 0; i < grid.size(); ++i) {
            min_dist_rays[i] = std::min(min_dist_rays[i],
                best_ray.sq_distance_to(grid[i]));
        }
#ifndef NDEBUG
        std::cout << "[piers] selected pier " << iter
            << ", loss = " << best_loss << "\n";
#endif
    }

    return selected_piers;
}

// Generates a set of `n` *piers* - line segments fully contained within `shape`.
/// This function generates them in such a way as to *cover* areas of the `shape` that are
/// poorly represented by `poles` as well as possible.
inline std::vector<Edge> generate_piers(
    const PolygonWithHoles& shape,
    std::size_t n,
    const std::span<const Circle>& poles
) {
    if (n == 0) {
        return {};
    }
    //Start by creating a set of N_TESTS_PER_ANGLE vertical lines across the bounding box
    const Rect bbox = shape.bbox;
    const Rect expanded_bbox = bbox.inflate_to_square();
    const Point centroid = shape.outer.centroid();

    // Base vertical ray through centroid
    const Edge base_ray = Edge::try_new(
        Point(centroid.x, centroid.y - 2.0f * expanded_bbox.height()),
        Point(centroid.x, centroid.y + 2.0f * expanded_bbox.height())
    );

    const std::vector<Transformation> transformations =
        generate_ray_transformations(expanded_bbox, RAYS_PER_ANGLE, N_ANGLES);

    // Transform the base edge by each transformation
    std::vector<Edge> rays;
    rays.reserve(transformations.size());
    for (const auto& t : transformations) {
        rays.push_back(base_ray.transform_clone(t));
    }

    // Clip rays to polygon
    std::vector<Edge> clipped_rays;
    for (const auto& r : rays) {
        auto clips = clip(shape, r);
        clipped_rays.insert(clipped_rays.end(), clips.begin(), clips.end());
    }

    const auto grid =
        generate_unrepresented_point_grid(
            expanded_bbox,
            shape,
            poles,
            N_POINTS_PER_DIMENSION
        );

    std::vector<Edge> selected_piers;
    selected_piers.reserve(n);

    const float radius_of_ray_influence =
        sqr(ACTION_RADIUS_RATIO * expanded_bbox.width());

    const float forfeit_distance =
        sqr(bbox.width()) + sqr(bbox.height());

    std::vector<float> min_dist_poles =
        min_distances_to_poles(grid, poles, forfeit_distance);

    std::vector<float> min_dist_rays(grid.size(), forfeit_distance);
    std::vector<std::size_t> best_index_prev;
    best_index_prev.reserve(n);
    best_index_prev.push_back(clipped_rays.size());

    for (std::size_t iter = 0; iter < n; ++iter) {
        float best_loss = std::numeric_limits<float>::infinity();
        //const Edge* best_ray = nullptr;
        std::size_t best_index = clipped_rays.size();
        
        for (std::size_t i = 0; i < clipped_rays.size(); ++i) {
            float loss = loss_function(
                clipped_rays[i],
                grid,
                min_dist_rays,
                min_dist_poles,
                radius_of_ray_influence
            );

            if (loss < best_loss) {
                best_loss = loss;
                best_index = i;
            }
        }

        if (best_index == clipped_rays.size()) {
            throw std::runtime_error("no ray found");
        }
        if (std::any_of(best_index_prev.begin(), best_index_prev.end(),
            [&](std::size_t x) { return x == best_index; })) break;
        best_index_prev.push_back(best_index);
        
        const Edge& best_ray = clipped_rays[best_index];
        selected_piers.push_back(best_ray);
        // Incremental update 
        for (std::size_t i = 0; i < grid.size(); ++i) {
            min_dist_rays[i] = std::min(min_dist_rays[i],
                best_ray.sq_distance_to(grid[i]));
        }
        
#ifndef NDEBUG
        std::cout << "[piers] selected pier " << iter
            << ", loss = " << best_loss << "\n";
#endif
    }

    return selected_piers;
}








