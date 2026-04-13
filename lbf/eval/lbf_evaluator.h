#pragma once
#include <optional>
#include <algorithm>
#include <vector>
#include <limits>

#include "entities/layout.h"
#include "geometry/transformation.h"
#include "quadtree/cd_engine.h"
#include "entities/item.h"
#include "geometry/simple_polygon.h"
#include "geometry/polygon_holes.h"
#include "geometry/primitives.h"
#include "eval/sample_eval.h"
#include "quadtree/filter.h"

constexpr float X_MULTIPLIER = 10.0f;
constexpr float Y_MULTIPLIER = 1.0f;

/**
    * Simple evaluator for the Left-Bottom-Fill constructor.
    * either returns [SampleEval::Invalid] in case of any collision
    * or [SampleEval::Clear] with a loss value
    * Rewards placements closer to the left-bottom corner of the container.
    */
class LBFEvaluator {
private:
    const Layout& layout;
    const Item& item;
    PolygonWithHoles shape_buff;
public:
    size_t n_evals = 0;

    LBFEvaluator(const Layout& layout, const Item& item)
        : layout(layout),
        item(item),
        shape_buff(*item.shape_cd){
    }

    template<class HazardFilterT = NoFilter>
    SampleEval evaluate_sample(DTransformation dt, std::optional<SampleEval> upper_bound = std::nullopt,
        const HazardFilterT& filter = NoFilter{}) {
        n_evals++;

        const auto& cde = layout.get_cde();
        // Calculate Loss-related points without full poly transform
        auto transf = dt.compose(); 
        
        // 1. Surrogate collision check
        if (cde.detect_surrogate_collision(*item.shape_cd->surrogate, transf, filter)) {
            return SampleEval::Invalid();
        }

        // 2. Exact shape collision check
        // Transform the buffer shape based on the original item shape and current transformation
        shape_buff.transform_from(*item.shape_cd, transf);

        if (cde.detect_poly_collision(shape_buff, filter)) {
            return SampleEval::Invalid();
        }

        // 3. Calculate Loss (No collisions)
        const auto& poi_center = shape_buff.poi.center;
        const auto& bbox_corner = shape_buff.bbox.corners()[0];

        float loss = X_MULTIPLIER * (poi_center.x + bbox_corner.x) +
            Y_MULTIPLIER * (poi_center.y + bbox_corner.y);

        return SampleEval::Clear(loss);
    }

    template<class HazardFilterT = NoFilter>
    SampleEval evaluate_sample_hole(DTransformation dt, const SPolygon& hole, std::optional<SampleEval> upper_bound = std::nullopt,
        const HazardFilterT& filter = NoFilter{}) {
        n_evals++;
        //check if the hole contains dt.translation
        if (!hole.collides_with({ dt.translation_x, dt.translation_y }))
            return SampleEval::Invalid();
        const auto& cde = layout.get_cde();
        // Calculate Loss-related points without full poly transform
        auto transf = dt.compose();

        // 1. Surrogate collision check
        if (cde.detect_surrogate_collision(*item.shape_cd->surrogate, transf, filter)) {
            return SampleEval::Invalid();
        }

        // 2. Exact shape collision check
        // Transform the buffer shape based on the original item shape and current transformation
        shape_buff.transform_from(*item.shape_cd, transf);

        if (cde.detect_poly_collision(shape_buff, filter)) {
            return SampleEval::Invalid();
        }
        // 3. Calculate Loss (No collisions)
        const auto& poi_center = shape_buff.poi.center;
        const auto& bbox_corner = shape_buff.bbox.corners()[0];

        float loss = X_MULTIPLIER * (poi_center.x + bbox_corner.x) +
            Y_MULTIPLIER * (poi_center.y + bbox_corner.y);

        return SampleEval::Clear(loss);
    }
};