#pragma once

#include <optional>
#include <vector>
#include <algorithm>
#include <cstddef>

#include "config.h"
#include "opt/loss.h"
#include "samplers/ls_sampler.h"
#include "samplers/uniform_rect_sampler.h"
//#include "samplers/rotation_distr.h"

#include "quadtree/cd_engine.h"

#include "entities/instance.h"
#include "entities/item.h"

#include "geometry/transformation.h"

struct SPSurrogate;

/// Search the layout (i.e. CDE) for a valid placement of the item, with minimal loss.
template<class RNG, class HazardFilterT> 
std::optional<DTransformation> search(
    const CDEngine& cde, 
    const Item& item, 
    const LBFConfig& config, 
    RNG& rng, 
    std::size_t& sample_counter, 
    const HazardFilterT& filter) 
{
    const SPSurrogate& surrogate = *item.shape_cd->surrogate;
    // clone buffer shape to apply the transformations
    PolygonWithHoles buffer = *item.shape_cd; 
    buffer.surrogate = std::nullopt; // remove surrogate for faster transforms
    const auto& shape = *item.shape_cd;
    //std::optional<std::pair<DTransformation, LBFLoss>> best; 
    bool has_best = false; 
    DTransformation best_sample;
    LBFLoss best_cost;

    //calculate the number of uniform and local search samples
    std::size_t ls_sample_budget = static_cast<std::size_t>(config.n_samples * config.ls_frac);
    std::size_t uni_sample_budget = config.n_samples - ls_sample_budget;
    const Rect& box = cde.bbox(); 
    UniformRectSampler bin_sampler(box, item);

    // UNIFORM SAMPLING
    for (std::size_t i = 0; i < uni_sample_budget; ++i)
    {
        auto d_transf = bin_sampler.sample(rng);
        auto transf = d_transf.compose();
        if (!cde.detect_surrogate_collision(surrogate, transf, filter))
        {
            //if no collision is detected on the surrogate, apply the transformation
            buffer.transform_from(shape, transf);
            LBFLoss cost = LBFLoss::from_shape(buffer);
            //only validate the sample if it possibly can replace the current best
            bool worth_testing = !has_best || cost < best_cost;

            if (worth_testing && !cde.detect_poly_collision(buffer, filter))
            {
                // better sample found
                best_sample = d_transf;
                best_cost = cost;
                has_best = true;
                float tightened_xmax = cost.tighten_sample_xmax(bin_sampler.uniform_x.b());
                bin_sampler.uniform_x.param(
                    std::uniform_real_distribution<float>::param_type(bin_sampler.uniform_x.a(), tightened_xmax));
            }
        }
    }

    sample_counter += uni_sample_budget;
    // if no valid sample found
    if (!has_best)
        return std::nullopt;
    //if a valid sample was found during the uniform sampling, perform local search around it

    /*
    The local search samples in a normal distribution.
    Throughout the course of the local search, the mean of the distribution is updated to the best found sample.
    And the standard deviation tightens, to focus the search around the best sample.
     */
    LSSampler ls_sampler =
        LSSampler::from_defaults(item, best_sample, box);

    float inv_budget = 1.0f / static_cast<float>(ls_sample_budget);

    for (std::size_t i = 0; i < ls_sample_budget; ++i)
    {
        auto d_transf = ls_sampler.sample(rng);
        if (d_transf.translation_x < box.x_min ||
            d_transf.translation_x > box.x_max ||
            d_transf.translation_y < box.y_min ||
            d_transf.translation_y > box.y_max)
            continue;//?? skip the sample if not valid
        auto transf = d_transf.compose();

        if (!cde.detect_surrogate_collision(surrogate, transf, filter))
        {
            buffer.transform_from(shape, transf);

            LBFLoss cost = LBFLoss::from_shape(buffer);

            bool worth_testing = cost < best_cost;

            if (worth_testing &&
                !cde.detect_poly_collision(buffer, filter))
            {
                ls_sampler.shift_mean(d_transf);

                best_sample = d_transf;
                best_cost = cost;
            }
        }

        float progress_pct = i * inv_budget;

        ls_sampler.decay_stddev(progress_pct);
    }

    sample_counter += ls_sampler.n_samples;

    return best_sample;
}

//uniform sampling uses a batch version
template<class RNG, class HazardFilterT>
std::optional<DTransformation> search_batch(
    const CDEngine& cde,
    const Item& item,
    const LBFConfig& config,
    RNG& rng,
    std::size_t& sample_counter,
    const HazardFilterT& filter)
{
    constexpr std::size_t BATCH = 32;
    const SPSurrogate& surrogate = *item.shape_cd->surrogate;
    // clone buffer shape to apply the transformations
    PolygonWithHoles buffer = *item.shape_cd;
    buffer.surrogate = std::nullopt;   // remove surrogate for faster transforms
    const auto& shape = *item.shape_cd;
    //std::optional<std::pair<DTransformation, LBFLoss>> best;
    bool has_best = false;
    DTransformation best_sample;
    LBFLoss best_cost;

    //calculate the number of uniform and local search samples
    std::size_t ls_sample_budget =
        static_cast<std::size_t>(config.n_samples * config.ls_frac);

    std::size_t uni_sample_budget =
        config.n_samples - ls_sample_budget;
    const Rect& box = cde.bbox();
    UniformRectSampler bin_sampler(box, item);

    /*struct Candidate
    {
        Transformation t;
        LBFLoss loss;
    };*/

    Transformation batch[BATCH];

    // -----------------------------
    // UNIFORM SAMPLING
    // -----------------------------
    std::size_t processed = 0;
    while (processed < uni_sample_budget)
    {
        std::size_t batch_size =
            std::min<std::size_t>(BATCH, uni_sample_budget - processed);
        // ---- vectorized RNG sampling ----

        for (std::size_t j = 0; j < batch_size; ++j)
        {
            batch[j] = bin_sampler.sample(rng).compose();
        }
        //auto d_transf = bin_sampler.sample(rng);
        // ---- evaluate batch ----
        std::size_t survivors1 = 0;
        for (std::size_t j = 0; j < batch_size; ++j)
        {
            if (!cde.detect_surrogate_collision(surrogate, batch[j], filter))
            {
                batch[survivors1++] = batch[j];
            }
        }
        for (std::size_t j = 0; j < survivors1; ++j)
        {
            //if no collision is detected on the surrogate, apply the transformation
            buffer.transform_from(shape, batch[j]);
            LBFLoss current_loss = LBFLoss::from_shape(buffer);
            //only validate the sample if it possibly can replace the current best
            if (has_best && !(current_loss < best_cost)) {
                continue;
            }
            if (!cde.detect_poly_collision(buffer, filter))
            {
                // better sample found
                best_sample = DTransformation::decompose(batch[j]);
                best_cost = current_loss;
                has_best = true;
            }
        }
        if (has_best) {
            float tightened_xmax = best_cost.tighten_sample_xmax(bin_sampler.uniform_x.b());
            bin_sampler.uniform_x.param(std::uniform_real_distribution<float>::param_type(
                bin_sampler.uniform_x.a(), tightened_xmax));
        }
        processed += batch_size;
    }

    sample_counter += uni_sample_budget;

    // if no valid sample found
    if (!has_best)
        return std::nullopt;
    //if a valid sample was found during the uniform sampling, perform local search around it

    /*
    The local search samples in a normal distribution.
    Throughout the course of the local search, the mean of the distribution is updated to the best found sample.
    And the standard deviation tightens, to focus the search around the best sample.
     */
    LSSampler ls_sampler =
        LSSampler::from_defaults(item, best_sample, box);

    float inv_budget = 1.0f / static_cast<float>(ls_sample_budget);

    for (std::size_t i = 0; i < ls_sample_budget; ++i)
    {
        auto d_transf = ls_sampler.sample(rng);
        if (d_transf.translation_x < box.x_min ||
            d_transf.translation_x > box.x_max ||
            d_transf.translation_y < box.y_min ||
            d_transf.translation_y > box.y_max)
            continue;//?? skip the sample if not valid
        auto transf = d_transf.compose();

        if (!cde.detect_surrogate_collision(surrogate, transf, filter))
        {
            buffer.transform_from(shape, transf);

            LBFLoss cost = LBFLoss::from_shape(buffer);

            bool worth_testing = cost < best_cost;

            if (worth_testing &&
                !cde.detect_poly_collision(buffer, filter))
            {
                ls_sampler.shift_mean(d_transf);

                best_sample = d_transf;
                best_cost = cost;
            }
        }

        float progress_pct = i * inv_budget;

        ls_sampler.decay_stddev(progress_pct);
    }

    sample_counter += ls_sampler.n_samples;

    return best_sample;
}

inline constexpr std::size_t PATIENCE = 1000;
//with patience parameter, stop early if no improvement
template<class RNG, class HazardFilterT>
std::optional<DTransformation> search_patience(
    const CDEngine& cde,
    const Item& item,
    const LBFConfig& config,
    RNG& rng,
    std::size_t& sample_counter,
    const HazardFilterT& filter)
{
    const SPSurrogate& surrogate = *item.shape_cd->surrogate;
    // clone buffer shape to apply the transformations
    PolygonWithHoles buffer = *item.shape_cd;
    buffer.surrogate = std::nullopt; // remove surrogate for faster transforms
    const auto& shape = *item.shape_cd;
    //std::optional<std::pair<DTransformation, LBFLoss>> best; 
    bool has_best = false;
    DTransformation best_sample;
    LBFLoss best_cost;

    //calculate the number of uniform and local search samples
    std::size_t ls_sample_budget = static_cast<std::size_t>(config.n_samples * config.ls_frac);
    std::size_t uni_sample_budget = config.n_samples - ls_sample_budget;
    const Rect& box = cde.bbox();
    UniformRectSampler bin_sampler(box, item);
    std::size_t no_improve_counter = 0;
    // UNIFORM SAMPLING
    std::size_t i = 0;
    for (; i < uni_sample_budget; ++i)
    {
        auto d_transf = bin_sampler.sample(rng);
        auto transf = d_transf.compose();
        if (!cde.detect_surrogate_collision(surrogate, transf, filter))
        {
            //if no collision is detected on the surrogate, apply the transformation
            buffer.transform_from(shape, transf);
            LBFLoss cost = LBFLoss::from_shape(buffer);
            //only validate the sample if it possibly can replace the current best
            bool worth_testing = !has_best || cost < best_cost;

            if (worth_testing && !cde.detect_poly_collision(buffer, filter))
            {
                // better sample found
                best_sample = d_transf;
                best_cost = cost;
                has_best = true;
                no_improve_counter = 0;
                float tightened_xmax = cost.tighten_sample_xmax(bin_sampler.uniform_x.b());
                bin_sampler.uniform_x.param(
                    std::uniform_real_distribution<float>::param_type(bin_sampler.uniform_x.a(), tightened_xmax));
            }
            else {
                no_improve_counter++;
            }
        }
        //Adaptive Stop
        if (has_best && no_improve_counter > PATIENCE)
            break;
    }

    sample_counter += i;
    // if no valid sample found
    if (!has_best)
        return std::nullopt;
    //if a valid sample was found during the uniform sampling, perform local search around it

    /*
    The local search samples in a normal distribution.
    Throughout the course of the local search, the mean of the distribution is updated to the best found sample.
    And the standard deviation tightens, to focus the search around the best sample.
     */
    LSSampler ls_sampler =
        LSSampler::from_defaults(item, best_sample, box);

    float inv_budget = 1.0f / static_cast<float>(ls_sample_budget);
    no_improve_counter = 0;
    i = 0;
    for (; i < ls_sample_budget; ++i)
    {
        auto d_transf = ls_sampler.sample(rng);
        if (d_transf.translation_x < box.x_min ||
            d_transf.translation_x > box.x_max ||
            d_transf.translation_y < box.y_min ||
            d_transf.translation_y > box.y_max)
            continue;//?? skip the sample if not valid
        auto transf = d_transf.compose();

        if (!cde.detect_surrogate_collision(surrogate, transf, filter))
        {
            buffer.transform_from(shape, transf);

            LBFLoss cost = LBFLoss::from_shape(buffer);

            if (cost < best_cost &&
                !cde.detect_poly_collision(buffer, filter))
            {
                ls_sampler.shift_mean(d_transf);

                best_sample = d_transf;
                best_cost = cost;
                no_improve_counter = 0;
            }
            else {
                no_improve_counter++;
            }
        }

        float progress_pct = i * inv_budget;

        ls_sampler.decay_stddev(progress_pct);

        if (no_improve_counter > PATIENCE/2)
            break;
    }

    sample_counter += i;

    return best_sample;
}


