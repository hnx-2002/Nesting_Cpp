#pragma once

#include <optional>
#include <utility>
#include <cstddef>
#include <vector>

#include "quadtree/cd_engine.h"
#include "geometry/surrogate/sp_surrogate.h"
#include "samplers/sample_config.h"
#include "consts.h"
//#include "io/svg/svg_draw_options.h"

enum class ShrinkDecayType {
    /// The shrink ratio decays linearly with time
    TimeBased,
    /// The shrink ratio decays by a fixed ratio every time it fails 
    /// to compress into a feasible solution
    FailureBased
};

struct ShrinkDecayStrategy {
    ShrinkDecayType type;
    std::optional<float> failure_ratio; // Used if type is FailureBased

    static ShrinkDecayStrategy TimeBased() { return { ShrinkDecayType::TimeBased, std::nullopt }; }
    static ShrinkDecayStrategy FailureBased(float ratio) { return { ShrinkDecayType::FailureBased, ratio }; }
};

struct SeparatorConfig {
    std::size_t iter_no_imprv_limit;
    std::size_t strike_limit;
    std::size_t n_workers;
    LogLevel log_level;
    SampleConfig sample_config;
};

struct ExplorationConfig {
    float shrink_step;
    std::chrono::seconds time_limit;
    std::optional<size_t> max_conseq_failed_attempts;
    float solution_pool_distribution_stddev;
    SeparatorConfig separator_config;
    float large_item_ch_area_cutoff_percentile;
};

struct CompressionConfig {
    std::pair<float, float> shrink_range;
    std::chrono::seconds time_limit;
    ShrinkDecayStrategy shrink_decay;
    SeparatorConfig separator_config;
};

struct SparrowConfig {
    std::optional<size_t> rng_seed;
    ExplorationConfig expl_cfg;
    CompressionConfig cmpr_cfg;
    CDEConfig cde_config;
    /// Defines the polygon simplification tolerance: maximum allowable inflation of items when simplifying their shape.
    /// Disabled if `None`.
    std::optional<float> poly_simpl_tolerance;
    /// Defines the minimum distance between items and other hazards.
    /// Disabled if `None`.
    std::optional<float> min_item_separation;
    // minimum distance between the container and items
    std::optional<float> container_sep;
    /// Defines a maximum distance and area of a concavity to be considered "narrow" (which will be closed).
    /// Disabled if `None`.
    std::optional<std::pair<float, float>> narrow_concavity_cutoff_ratio;
};

const SparrowConfig DEFAULT_SPARROW_CONFIG = {
    /* rng_seed */ std::nullopt,
    /* expl_cfg */ {
        0.001f,                                     // shrink_step
        std::chrono::minutes(9),                    // time_limit
        std::nullopt,                               // max_conseq_failed_attempts
        0.25f,                                      // solution_pool_distribution_stddev
        {                                           // separator_config
            200,                                    // iter_no_imprv_limit
            3,                                      // strike_limit
            3,                                      // n_workers
            LogLevel::Info,                         // log_level
            {50, 25, 3}                             // sample_config
        },
        0.75f                                       // large_item_ch_area_cutoff_percentile
    },
    /* cmpr_cfg */ {
        {0.0005f, 0.00001f},                        // shrink_range
        std::chrono::seconds(60),                   // time_limit
        ShrinkDecayStrategy::TimeBased(),           // shrink_decay
        {                                           // separator_config
            100,
            5,
            3,
            LogLevel::Debug,
            {50, 25, 3}
        }
    },
    /* cde_config */ {
        4,                                          // quadtree_depth
        16,                                         // cd_threshold
        {                                           // item_surrogate_config
            {std::make_pair(static_cast<std::size_t>(64),0.0f),
                std::make_pair(static_cast<std::size_t>(16),0.8f),
                std::make_pair(static_cast<std::size_t>(8),0.9f)},    // n_pole_limits
            1,                                      // n_ff_poles
            0                                       // n_ff_piers
        }
    },
    /* poly_simpl_tolerance */ 0.001f,
    /* min_item_separation */ 5.0f, //std::nullopt,
    /* container_sep */ 3.0f, 
    /* narrow_concavity_cutoff_ratio */ std::make_pair(0.01f, 0.01f)
};

/// Configuration for the LBF optimizer
struct LBFConfig
{
    /// Configuration of the Collision Detection Engine
    CDEConfig cde_config;

    /// Max deviation from the original polygon area as a fraction.
    /// If undefined, the algorithm runs without simplification.
    std::optional<float> poly_simpl_tolerance;

    /// Definition of what is considered a narrow concavity that will be closed.
    std::optional<std::pair<float, float>> narrow_concavity_cutoff;

    /// Minimum distance between items and other hazards.
    std::optional<float> min_item_separation;

    /// Seed for the PRNG. If undefined, entropy is used.
    std::optional<std::uint64_t> prng_seed;

    /// Total budget of samples per item per layout
    std::size_t n_samples;

    /// Fraction used for local search sampling
    float ls_frac;

    /// Optional SVG drawing options
    //SvgDrawOptions svg_draw_options;

public:

    LBFConfig()
        : cde_config{
            5,      // quadtree_depth
            16,     // cd_threshold
            SPSurrogateConfig{
                { std::make_pair(static_cast<std::size_t>(100),0.0f), 
                std::make_pair(static_cast<std::size_t>(20),0.75f), 
                std::make_pair(static_cast<std::size_t>(10),0.90f) },
                2,
                0
            }
        },
        poly_simpl_tolerance(0.001f),
        narrow_concavity_cutoff(std::make_pair(0.01f, 0.01f)),
        min_item_separation(std::nullopt),
        prng_seed(std::nullopt),
        n_samples(5000),
        ls_frac(0.2f)
        //svg_draw_options(SvgDrawOptions::default_options())
    {
    }
};

