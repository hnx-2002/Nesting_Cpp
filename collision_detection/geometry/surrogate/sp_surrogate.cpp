#pragma once
#include "geometry/simple_polygon.h"
#include "geometry/polygon_holes.h"
#include "geometry/surrogate/sp_surrogate.h"
#include "geometry/surrogate/piers.h"
#include "geometry/surrogate/pole.h"

SPSurrogate::SPSurrogate(const SPolygon& simple_poly, const SPSurrogateConfig& cfg) : config(cfg) {
    //SPSurrogate result;
    // --- Convex hull ---
    convex_hull_indices = simple_poly.convex_hull_to_indices();

    std::vector<Point> hull_points;
    hull_points.reserve(convex_hull_indices.size());

    for (std::size_t idx : convex_hull_indices) {
        hull_points.push_back(simple_poly.vertices[idx]);
    }

    convex_hull_area = SPolygon::calculate_area(hull_points);

    // --- Poles ---
    poles = //auto poles_res =
        generate_surrogate_poles(simple_poly, std::span(cfg.n_pole_limits));
            /*std::vector<std::pair<std::size_t, float>>(
                cfg.n_pole_limits.begin(),
                cfg.n_pole_limits.end()
            ));*/

    /*if (!poles_res)
        return std::unexpected(poles_res.error());*/

        //result.poles = std::move(*poles_res);

        // --- Piers ---
    const std::size_t n_ff_poles =
        std::min(cfg.n_ff_poles, poles.size());

    /*std::vector<Circle> relevant_poles(
        poles.begin(),
        poles.begin() + n_ff_poles
    );*/
    std::span<const Circle> relevant_poles(
        poles.data(), n_ff_poles
    );

    piers = generate_piers(simple_poly,
        cfg.n_ff_piers,
        relevant_poles);

    /*if (!piers_res)
        return std::unexpected(piers_res.error());

    result.piers = std::move(*piers_res);*/
}

SPSurrogate::SPSurrogate(const PolygonWithHoles& poly, const SPSurrogateConfig& cfg) : config(cfg) {
    // --- Convex hull ---
    convex_hull_indices = poly.outer.convex_hull_to_indices();

    std::vector<Point> hull_points;
    hull_points.reserve(convex_hull_indices.size());

    for (std::size_t idx : convex_hull_indices) {
        hull_points.push_back(poly.outer.vertices[idx]);
    }

    convex_hull_area = SPolygon::calculate_area(hull_points);

    // --- Poles ---
    poles = generate_surrogate_poles(poly,
        std::span(cfg.n_pole_limits));

    // --- Piers ---
    const std::size_t n_ff_poles = std::min(cfg.n_ff_poles, poles.size());

    std::vector<Circle> relevant_poles(
        poles.begin(),
        poles.begin() + n_ff_poles
    );

    piers = generate_piers(poly,
        cfg.n_ff_piers,
        relevant_poles);
}