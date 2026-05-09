#pragma once

#include <optional>
#include <utility>
#include <vector>
#include <algorithm>

#include "eval/sample_eval.h"
#include "samplers/uniform_sampler.h"
#include "samplers/coord_descent.h"
#include "samplers/best_sample.h"
#include "consts.h"
#include "samplers/sample_config.h"
#include "entities/item.h"
#include "geometry/primitives.h"
#include "entities/placed_item.h"
#include "entities/layout.h"

inline CDConfig prerefine_cd_config(const Item& item, float item_min_dim) {
    bool wiggle = (item.allowed_rotation.kind() == RotationRange::Kind::Continuous);

    return CDConfig{
        item_min_dim * PRE_REFINE_CD_TL_RATIOS.initial,
        item_min_dim * PRE_REFINE_CD_TL_RATIOS.limit,
        PRE_REFINE_CD_R_STEPS.initial,
        PRE_REFINE_CD_R_STEPS.limit,
        wiggle
    };
}

inline CDConfig final_refine_cd_config(const Item& item, float item_min_dim) {
    bool wiggle = (item.allowed_rotation.kind() == RotationRange::Kind::Continuous);

    return CDConfig{
        item_min_dim * SND_REFINE_CD_TL_RATIOS.initial,
        std::max(0.1f, item_min_dim * SND_REFINE_CD_TL_RATIOS.limit),//item_min_dim * SND_REFINE_CD_TL_RATIOS.limit,//std::min(0.1f, item_min_dim * SND_REFINE_CD_TL_RATIOS.limit),
        SND_REFINE_CD_R_STEPS.initial,
        SND_REFINE_CD_R_STEPS.limit,
        wiggle
    };
}

// --------------------------------------------
// search_placement
// --------------------------------------------
template<typename Evaluator, typename RNG, class HazardFilterT = NoFilter>
std::pair<
    std::optional<std::pair<DTransformation, SampleEval>>,
    std::size_t
>
search_placement(
    const Layout& layout,
    const Item& item,
    std::optional<PItemKey> ref_pk,
    Evaluator& evaluator,
    const SampleConfig& cfg,
    RNG& rng,
    const HazardFilterT& filter = NoFilter{})
{
    float item_min_dim = std::min(
        item.shape_cd->bbox.width(),
        item.shape_cd->bbox.height()
    );

    BestSamples best_samples(
        cfg.n_coord_descents,
        item_min_dim * UNIQUE_SAMPLE_THRESHOLD
    );

    //Create two uniform samplers, one focussed around the reference placement, one for the whole container
    std::optional<UniformBBoxSampler> focussed_sampler;
    const Rect& container_bbox = layout.container.outer_cd->bbox;
    if (ref_pk.has_value()) {
        //Add the current placement (and evaluation) as a candidate
        const auto placed = layout.placed_items.get(*ref_pk);

        const DTransformation& dt = placed->d_transf;

        SampleEval eval = evaluator.evaluate_sample(
            dt,
            best_samples.upper_bound(),
            filter
        );

        best_samples.report(dt, eval);
        //Create a uniform sampler focussed around the current placement
        focussed_sampler = UniformBBoxSampler::create(
            placed->shape.bbox,
            item,
            container_bbox
        );
    }
    
    // Focused sampling
    if (focussed_sampler) {
        for (std::size_t i = 0; i < cfg.n_focussed_samples; ++i) {
            DTransformation dt = focussed_sampler->sample(rng);

            SampleEval eval = evaluator.evaluate_sample(
                dt,
                best_samples.upper_bound(),
                filter
            );

            best_samples.report(dt, eval);
        }
    }

    auto container_sampler = UniformBBoxSampler::create(
        container_bbox,
        item);
    //    container_bbox
    //);

    // Container-wide sampling
    if (container_sampler) {
        for (std::size_t i = 0; i < cfg.n_container_samples; ++i) {
            DTransformation dt = container_sampler->sample(rng);

            SampleEval eval = evaluator.evaluate_sample(
                dt,
                best_samples.upper_bound(),
                filter
            );

            best_samples.report(dt, eval);
        }
    }

    //Refine some of the best random samples to a local minimum in two steps:
    // First refinement of all 'best samples' (coordinate descent)
    const std::vector<std::pair<DTransformation, SampleEval>> seeds = best_samples.samples;
    const CDConfig pre_cfg = prerefine_cd_config(item, item_min_dim);
    for (const auto& start : seeds) {
        auto descended = refine_coord_desc(
            start,
            evaluator,
            pre_cfg,
            rng,
            filter
        );

        best_samples.report(descended.first, descended.second);
    }

    // ----------------------------------------
    // Final refinement (best only)
    // ----------------------------------------
    std::optional<std::pair<DTransformation, SampleEval>> final_sample;

    if (auto best = best_samples.best()) {
        final_sample = refine_coord_desc(
            *best,
            evaluator,
            final_refine_cd_config(item, item_min_dim),
            rng,
            filter
        );
    }

    return { final_sample, evaluator.n_evals };
}

template<typename Evaluator, typename RNG, class HazardFilterT = NoFilter>
std::pair<
    std::optional<std::pair<DTransformation, SampleEval>>,
    std::size_t
>
search_placement_holes(
    const Layout& layout,
    const Item& item,
    //const Rect& hole_bbox,
    const SPolygon& hole,
    Evaluator& evaluator,
    const SampleConfig& cfg,
    RNG& rng,
    const HazardFilterT& filter = NoFilter{})
{
    float item_min_dim = std::min(
        item.shape_cd->bbox.width(),
        item.shape_cd->bbox.height()
    );

    BestSamples best_samples(
        cfg.n_coord_descents,
        item_min_dim * UNIQUE_SAMPLE_THRESHOLD
    );

    //Create a uniform sampler for the hole bounding box
    auto hole_sampler = UniformBBoxSampler::create(hole.bbox, item);

    if (hole_sampler) {
        for (std::size_t i = 0; i < cfg.n_container_samples; ++i) {
            DTransformation dt = hole_sampler->sample(rng);
            SampleEval eval = evaluator.evaluate_sample_hole(
                dt,
                hole,
                best_samples.upper_bound(),
                filter
            );
            best_samples.report(dt, eval);
        }
    }
    std::optional<std::pair<DTransformation, SampleEval>> final_sample;
    //Refine the best sample found in this hole
    if (auto best = best_samples.best()) {
        auto refined = refine_coord_desc(
            *best,
            evaluator,
            prerefine_cd_config(item, item_min_dim),
            rng,
            filter
        );
        if (refined.second.is_clear()) {
            final_sample = refine_coord_desc(
                refined,
                evaluator,
                final_refine_cd_config(item, item_min_dim),
                rng,
                filter
            );
        }
    }
    // First refinement of all 'best samples' (coordinate descent)
    //const std::vector<std::pair<DTransformation, SampleEval>> seeds = best_samples.samples;
    //const CDConfig pre_cfg = prerefine_cd_config(item, item_min_dim);
    //for (const auto& start : seeds) {
    //    auto descended = refine_coord_desc(
    //        start,
    //        evaluator,
    //        pre_cfg,
    //        rng,
    //        filter
    //    );

    //    best_samples.report(descended.first, descended.second);
    //}

    //// ----------------------------------------
    //// Final refinement (best only)
    //// ----------------------------------------
    //std::optional<std::pair<DTransformation, SampleEval>> final_sample;

    //if (auto best = best_samples.best()) {
    //    final_sample = refine_coord_desc(
    //        *best,
    //        evaluator,
    //        final_refine_cd_config(item, item_min_dim),
    //        rng,
    //        filter
    //    );
    //}

    return { final_sample, evaluator.n_evals };
}

/// Determine item placement order.
/// Items are sorted by descending diameter.
inline std::vector<std::size_t>
item_placement_order (const Instance& instance)
{
    std::vector<const Item*> items = instance.items();

    std::sort(
        items.begin(),
        items.end(),
        [](const Item* a, const Item* b)
        {
            //return a->shape_cd->outer.diameter >
            //    b->shape_cd->outer.diameter;
            return a->shape_cd->surrogate->convex_hull_area * a->shape_cd->outer.diameter >
                b->shape_cd->surrogate->convex_hull_area * b->shape_cd->outer.diameter;
        });

    std::vector<std::size_t> result;
    result.reserve(items.size());

    for (const Item* item : items)
        result.push_back(item->id);

    return result;
}