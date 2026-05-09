#pragma once

#include <vector>
#include <optional>
#include <stdexcept>
#include <cmath>
#include <algorithm>
#include <numbers> 
#include <unordered_set>

#include <spdlog/spdlog.h>

#include "quadtree/cd_engine.h"
#include "entities/item.h"
#include "entities/container.h"
#include "geometry/original_shape.h"
#include "geometry/geo_enums.h"
#include "geometry/primitives.h"
#include "geometry/simple_polygon.h"
#include "geometry/polygon_holes.h"
#include "geometry/shape_modification.h"
#include "geometry/transformation.h"
#include "io/ext_repr.h"
#include "util/fpa.h"

struct Importer
{
    ShapeModifyConfig shape_modify_config;
    CDEConfig cde_config;

    // Creates a new instance with the given configuration.
    ///
    /// * `cde_config` - Configuration for the CDE (Collision Detection Engine).
    /// * `simplify_tolerance` - See [`ShapeModifyConfig`].
    /// * `min_item_separation` - Optional minimum separation distance between items and any other hazard. 
    /// If enabled, every hazard is inflated/deflated by half this value. See [`ShapeModifyConfig`].
    /// * `narrow_concavity_cutoff` - Optional definition for closing narrow concavities. 
    /// If enabled, the shapes are modified to close "narrow" concavities. See [`ShapeModifyConfig`].
    Importer(
        const CDEConfig& cde_config,
        std::optional<float> simplify_tolerance,
        std::optional<float> min_item_separation,
        std::optional<float> container_sep,
        std::optional<std::pair<float, float>> narrow_concavity_cutoff)
        : cde_config(cde_config)
    {
        shape_modify_config.offset =
            min_item_separation ? std::optional<float>(*min_item_separation / 2.0f)
            : std::nullopt;
        shape_modify_config.cont_offset = container_sep;
        shape_modify_config.simplify_tolerance = simplify_tolerance;
        shape_modify_config.narrow_concavity_cutoff = narrow_concavity_cutoff;
    }

    static bool is_180_symmetric_spoly(const ExtSPolygon& poly, Point center) {
        for (const auto& v : poly.vertices) {
            Point target{ 2.0f * center.x - v.first, 2.0f * center.y - v.second };

            // Check if target exists in the vertex list
            auto it = std::find_if(poly.vertices.begin(), poly.vertices.end(),
                [&target](const std::pair<float, float>& p) {
                    return std::abs(p.first-target.x) < 1e-3f &&
                        std::abs(p.second - target.y) < 1e-3f;
                });

            if (it == poly.vertices.end()) 
                return false;
        }
        return true;
    }

    Item import_item(const ExtItem& ext_item) const
    {
        spdlog::debug("[IMPORT] starting item {}", ext_item.id);
        float symmetry_period = 360.0f;
        PolygonWithHoles shape = std::visit([&](const auto& v)->PolygonWithHoles {
            using T = std::decay_t<decltype(v)>;

            if constexpr (std::is_same_v<T, ExtRectangle>) {
                std::optional<Rect> rect = Rect::try_new(
                    v.x_min,
                    v.y_min,
                    v.x_min + v.width,
                    v.y_min + v.height
                );
                if (rect) {
                    if (FPA(v.width) == FPA(v.height))
                        symmetry_period = 90.0f;
                    else
                        symmetry_period = 180.0f;
                    return PolygonWithHoles::new_polygon(SPolygon::from_rect(*rect));
                }
                else
                    throw std::runtime_error("Rectangle is not valid.");
            }
            else if constexpr (std::is_same_v<T, ExtSPolygon>) {
                float sum_x = 0, sum_y = 0;
                for (const auto& vert : v.vertices) {
                    sum_x += vert.first;
                    sum_y += vert.second;
                }
                Point center{ sum_x / v.vertices.size(), sum_y / v.vertices.size() };
                if (is_180_symmetric_spoly(v, center)) symmetry_period = 180.0f;
                return PolygonWithHoles::new_polygon(import_simple_polygon(v));
            }
            
            else if constexpr (std::is_same_v<T, ExtPolygon>){
                float sum_x = 0, sum_y = 0;
                for (const auto& vert : v.outer.vertices) {
                    sum_x += vert.first;
                    sum_y += vert.second;
                }
                Point center{ sum_x / v.outer.vertices.size(), sum_y / v.outer.vertices.size() };
                if (is_180_symmetric_spoly(v.outer, center)) {
                    for (const auto& hole : v.inner) {
                        if (!is_180_symmetric_spoly(hole, center))
                            return import_polygon_holes(v);
                    }
                    symmetry_period = 180.0f;
                }
                return import_polygon_holes(v);
            }
            else
                throw std::runtime_error("No support for multipolygons yet");

            }, ext_item.shape);

        DTransformation pre = centering_transformation(shape);

        OriginalShapeHoles original_shape(
            std::move(shape), pre,
            ShapeModifyMode::Inflate, shape_modify_config);

        RotationRange allowed_orientations = RotationRange::none();

        if (!ext_item.allowed_orientations)
        {
            allowed_orientations = RotationRange::continuous();
        }
        else
        {
            const auto& a_o = *ext_item.allowed_orientations;

            if (a_o.size() > 1 || (a_o.size() == 1 && a_o[0] != 0.0f)) {
                std::vector <float> angles;
                angles.reserve(a_o.size());
                constexpr float deg2rad =
                    std::numbers::pi_v<float> / 180.0f;
                if (symmetry_period != 360.0f) {
                    for (const float a : a_o) {
                        if (a < symmetry_period) {
                            angles.push_back(a * deg2rad);
                        }
                        else {
                            float norm = std::fmod(a, symmetry_period);
                            auto it = std::find_if(a_o.begin(), a_o.end(),
                                [norm](float existing) { return FPA(existing) == FPA(norm); });

                            if (it == a_o.end()) {
                                angles.push_back(norm * deg2rad);
                            }
                        }
                    } 
                }
                else {
                    for (const float a : a_o)
                        angles.push_back(a * deg2rad);
                }
                allowed_orientations = RotationRange::discrete(std::move(angles));
            }
        }

        spdlog::debug("Item {} has the symmetry period {:.1f}", ext_item.id, symmetry_period);

        return Item::create(
            ext_item.id,
            std::move(original_shape),
            allowed_orientations,
            ext_item.min_quality,
            cde_config.item_surrogate_config,
            (symmetry_period != 360.0f)
        );
    }

    Container import_container(const ExtContainer& ext_cont) const
    {
        // Validate quality indices
        for (const auto& zone : ext_cont.zones)
        {
            if (zone.quality >= N_QUALITIES)
            {
                throw std::runtime_error(
                    "All quality zones must have lower quality than N_QUALITIES"
                );
            }
        }

        auto to_spolygon = [&](const auto& shape_variant) -> SPolygon {
            return std::visit([&](const auto& v) -> SPolygon {
                using T = std::decay_t<decltype(v)>;
                if constexpr (std::is_same_v<T, ExtRectangle>) {
                    auto rect = Rect::try_new(v.x_min, v.y_min, v.x_min + v.width, v.y_min + v.height);
                    if (!rect) throw std::runtime_error("Invalid Rectangle");
                    return SPolygon::from_rect(*rect);
                }
                else if constexpr (std::is_same_v<T, ExtSPolygon>) {
                    return import_simple_polygon(v);
                }
                else if constexpr (std::is_same_v<T, ExtPolygon>) {
                    // For zones, we usually expect simple polygons. 
                    // For the outer shape, this branch is handled separately below to extract holes.
                    return import_simple_polygon(v.outer);
                }
                else {
                    throw std::runtime_error("Unsupported shape type (MultiPolygon)");
                }
                }, shape_variant);
            };

        // ---- Outer shape ----
        std::vector<SPolygon> holes; 
        SPolygon outer = to_spolygon(ext_cont.shape);
        if (const auto* poly = std::get_if<ExtPolygon>(&ext_cont.shape)) {
            holes.reserve(poly->inner.size());
            for (const auto& h : poly->inner) {
                holes.push_back(import_simple_polygon(h));
            }
        }
        OriginalShape original_outer(std::move(outer), DTransformation(), 
            ShapeModifyMode::Deflate, shape_modify_config); 

        // ---- Inferior quality zones (grouped by quality) ----
        std::vector<std::vector<SPolygon>> shapes_inferior_qzones(N_QUALITIES);
        if (!holes.empty()) {
            const std::size_t qzone_size = shapes_inferior_qzones[0].size();
            shapes_inferior_qzones[0].reserve(qzone_size + holes.size());
            for (auto& h : holes) {
                shapes_inferior_qzones[0].push_back(std::move(h));
            }
        }
        for (const auto& zone : ext_cont.zones)
        {
            if (std::holds_alternative<ExtPolygon>(zone.shape)) {
                throw std::runtime_error("Quality zones must be simple polygons.");
            }
            shapes_inferior_qzones[zone.quality].push_back(to_spolygon(zone.shape));
        }

        // ---- Convert to InferiorQualityZone ----
        std::vector<InferiorQualityZone> quality_zones;
        quality_zones.reserve(N_QUALITIES);

        for (int q = 0; q < N_QUALITIES; ++q)
        {
            auto& src = shapes_inferior_qzones[q];

            std::vector<OriginalShape> original_shapes;
            original_shapes.reserve(src.size());

            for (auto& s : src)
                original_shapes.emplace_back(std::move(s), DTransformation(), 
                    ShapeModifyMode::Inflate, shape_modify_config);

            quality_zones.emplace_back(q, std::move(original_shapes));
        }

        // ---- Final container ----
        return Container(
            ext_cont.id,
            std::move(original_outer),
            std::move(quality_zones),
            cde_config
            );
    }

    static SPolygon import_simple_polygon(const ExtSPolygon& sp)
    {
        std::vector<Point> points;
        points.reserve(sp.vertices.size());

        for (const auto& [x, y] : sp.vertices)
            points.emplace_back(x, y);

        // Strip the last vertex if it is the same as the first one
        if (points.size() > 1 && points.front() == points.back())
            points.pop_back();
        //Remove duplicates that are consecutive (e.g. [1, 2, 2, 3] -> [1, 2, 3])
        eliminate_degenerate_vertices(points);
        // check duplicates
        //struct PointEqual {
        //    bool operator()(const Point& a, const Point& b) const {
        //        const float eps = 1e-5f; 
        //        return std::abs(a.x - b.x) < eps && std::abs(a.y - b.y) < eps;
        //    }
        //};
        //std::unordered_set<Point, PointHash, PointEqual>
        std::unordered_set<Point, PointHash> hashes;
        //Throw if there are any non-consecutive duplicates.
        for (const auto& p : points)
        {
            if (!hashes.insert(p).second)
                throw std::runtime_error(
                    "Simple polygon has non-consecutive duplicate vertices"
                );
        }

        return SPolygon::new_polygon(points);
    }

    static PolygonWithHoles import_polygon_holes(const ExtPolygon& sp)
    {
        SPolygon outer = import_simple_polygon(sp.outer);
        std::vector<SPolygon> holes;
        holes.reserve(sp.inner.size());
        for (const auto& h : sp.inner)
        {
            holes.push_back(import_simple_polygon(h));
        }

        return PolygonWithHoles::new_polygon(std::move(outer), std::move(holes));
    }

    static DTransformation centering_transformation(const SPolygon& shape)
    {
        Point c = shape.centroid();
        return DTransformation(0.0f, -c.x, -c.y);
    }

    static DTransformation centering_transformation(const PolygonWithHoles& shape)
    {
        Point c = shape.outer.centroid();
        return DTransformation(0.0f, -c.x, -c.y);
    }

    /// Converts an external transformation (applicable to the original shapes) 
    /// to an internal transformation (used within CDE).
///
/// * `ext_transf` - The external transformation.
/// * `pre_transf` - The transformation that was applied to the original shape 
/// to derive the internal representation.
    static DTransformation ext_to_int_transformation(
        const DTransformation& ext_transf,
        const DTransformation& pre_transf)
    {
        return DTransformation::decompose(
            pre_transf.compose().inverse().transform(ext_transf.compose()));
    }

    static void eliminate_degenerate_vertices(std::vector<Point>& points)
    {
        if (points.size() < 2) return;
        // 1. Remove consecutive duplicates
        auto it = std::unique(points.begin(), points.end(), [](const Point& a, const Point& b) {
            return FPA(a.x) == FPA(b.x) && FPA(a.y) == FPA(b.y);
            });
        if (it != points.end()) {
            spdlog::debug(
                "[IMPORT] {} degenerate vertex/vertices eliminated ",
                static_cast<size_t>(points.end() - it));
            points.erase(it, points.end());
        }
        
        // 2. Handle the wrap-around case (last vs first)
        if (points.size() > 1) {
            if (FPA(points.front().x) == FPA(points.back().x) &&
                FPA(points.front().y) == FPA(points.back().y)) {
                points.pop_back();
            }
        }
    }
};