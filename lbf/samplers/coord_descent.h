#pragma once

#include <array>
#include <optional>
#include <utility>
#include <cmath>
#include <cassert>
#include <random>

#include "eval/sample_eval.h"
#include "geometry/transformation.h"
#include "consts.h"

struct CDConfig {
    float t_step_init;// Initial step size for the coordinate descent
    float t_step_limit;// Limit for the step size, below which no more candidates are generated
    float r_step_init;// Initial step size for the rotation wiggle axis
    float r_step_limit;// Limit for the rotation wiggle step size, below which no more candidates are generated
    bool  wiggle;// Defines whether the wiggle axis (rotation) is enabled
};

enum class CDAxis {
    Horizontal,// Left and right
    Vertical,// Up and down
    ForwardDiag,// Up-right and down-left
    BackwardDiag,// Up-left and down-right
    Wiggle// Wiggle left and right (if allowed)
};

template<typename RNG>
CDAxis random_axis(RNG& rng, bool allow_wiggle) {
    std::uniform_int_distribution<int> dist(0, allow_wiggle ? 5 : 3);
    int v = dist(rng);
    switch (v) {
    case 0: return CDAxis::Horizontal;
    case 1: return CDAxis::Vertical;
    case 2: return CDAxis::ForwardDiag;
    case 3: return CDAxis::BackwardDiag;
    default: return CDAxis::Wiggle;
    }
}

struct CoordinateDescent {
    DTransformation pos;// The current position in the coordinate descent
    SampleEval eval;// The current evaluation of the position

    CDAxis axis;// The current axis on which new candidates are generated
    // The current step size for x and y axes
    float step_x;
    float step_y;
    // The current step size for the rotation wiggle axis
    float step_r;
    // The limit for the step size, below which no more candidates are generated
    float t_step_limit;
    // The limit for the rotation wiggle step size, below which no more candidates are generated
    float r_step_limit;
    // Defines whether the wiggle axis is enabled
    bool wiggle;

    // Directions for axes: {dx, dy}
    //static constexpr std::array<std::pair<float, float>, 4> directions = { {
    //    {1.0f, 0.0f},  // Horizontal
    //    {0.0f, 1.0f},  // Vertical
    //    {0.707f, 0.707f}, // ForwardDiag (normalized), or {1.0f, 1.0f}
    //    {-0.707f, 0.707f} // BackwardDiag, or {-1.0f, 1.0f}
    //} };

    std::optional<std::array<DTransformation, 2>> ask() const {
        // Stop generating candidates if both steps have reached the limit
        if (step_x < t_step_limit &&
            step_y < t_step_limit &&
            (!wiggle || step_r < r_step_limit)) {
            return std::nullopt;
        }
        // Generate two candidates on either side of the current position, according to the active axis.
        float tx = pos.translation_x;
        float ty = pos.translation_y;
        float r = pos.rotation;

        switch (axis) {
        case CDAxis::Horizontal:
            return { {DTransformation(r, tx + step_x, ty),
                DTransformation(r, tx - step_x, ty)} };
            
        case CDAxis::Vertical:
            return { {DTransformation(r, tx, ty + step_y),
                DTransformation(r, tx, ty - step_y)} };
            
        case CDAxis::ForwardDiag:
            return { {DTransformation(r, tx + step_x, ty + step_y),
                DTransformation(r, tx - step_x, ty - step_y)} };
            
        case CDAxis::BackwardDiag:
            return { {DTransformation(r, tx - step_x, ty + step_y),
                DTransformation(r, tx + step_x, ty - step_y)} };
            
        case CDAxis::Wiggle:
            return { {DTransformation(r + step_r, tx, ty),
                    DTransformation(r - step_r, tx, ty)} };
        }
    }

    // Updates the coordinate descent state with the new position and evaluation.
    template<typename RNG>
    void tell(const DTransformation& new_pos, const SampleEval& new_eval, RNG& rng) {
        // Check if the reported evaluation is better or worse than the current one.
        bool better = new_eval < eval;
        bool worse = new_eval > eval;

        if (!worse) {
            // Update the current position if not worse
            pos = new_pos;
            eval = new_eval;
        }
        // Determine the step size multiplier depending on whether the new evaluation is better or worse.
        float m = better ? CD_STEP_SUCCESS : CD_STEP_FAIL;
        // Apply the step size multiplier to the relevant steps for the current axis
        switch (axis) {
        case CDAxis::Horizontal:
            step_x *= m;
            break;

        case CDAxis::Vertical:
            step_y *= m;
            break;

        case CDAxis::ForwardDiag:
        case CDAxis::BackwardDiag: {
            float s = better ? CD_STEP_SUCCESS_SQRT : CD_STEP_FAIL_SQRT;
            step_x *= s;
            step_y *= s;
            break;
        }

        case CDAxis::Wiggle:
            step_r *= m;
            break;
        }
        // Every time a state is not improved, the axis gets changed to a new random one.
        if (!better) {
            axis = random_axis(rng, wiggle);
        }
    }
};

// Refines an initial 'sample' (transformation and evaluation) into a local minimum using a coordinate descent inspired algorithm.
template<typename Evaluator, typename RNG, class HazardFilterT>
std::pair<DTransformation, SampleEval>
refine_coord_desc(
    const std::pair<DTransformation, SampleEval>& init,
    Evaluator& evaluator,
    const CDConfig& cfg,
    RNG& rng,
    const HazardFilterT& filter)
{
    std::size_t n_evals_init = evaluator.n_evals;
    // Initialize the coordinate descent
    CoordinateDescent cd{
        init.first,
        init.second,
        random_axis(rng, cfg.wiggle),
        cfg.t_step_init,
        cfg.t_step_init,
        cfg.r_step_init,
        cfg.t_step_limit,
        cfg.r_step_limit,
        cfg.wiggle
    };
    // From the CD state, ask for candidate positions to evaluate. If none provided, stop.
    while (auto candidates = cd.ask()) {
        // Evaluate candidates
        SampleEval best_eval;
        DTransformation best_dt;
        bool first = true;

        for (const auto& c : *candidates) {
            SampleEval e = evaluator.evaluate_sample(c, cd.eval, filter);

            if (first || e < best_eval) {
                best_eval = e;
                best_dt = c;
                first = false;
            }
        }

        cd.tell(best_dt, best_eval, rng);
#ifndef NDEBUG
        assert(evaluator.n_evals - n_evals_init < 1000 &&
            "coordinate descent exceeded 1000 evals");
#endif
    }

    return { cd.pos, cd.eval };
}