#pragma once

#include <cmath>
#include <numbers>
#include <cstdint>

// Assuming these headers exist based on your Rust imports
#include "io/svg/svg_util.h"
#include "samplers/sample_config.h"

// --- General Constants ---
constexpr float GLS_WEIGHT_MAX_INC_RATIO = 2.0f;
constexpr float GLS_WEIGHT_MIN_INC_RATIO = 1.2f;
constexpr float GLS_WEIGHT_DECAY = 0.95f;
constexpr float OVERLAP_PROXY_EPSILON_DIAM_RATIO = 0.01f;

/// Coordinate descent step multiplier on success
constexpr float CD_STEP_SUCCESS = 1.1f;
/// Coordinate descent step multiplier on failure
constexpr float CD_STEP_FAIL = 0.5f;
inline const float CD_STEP_SUCCESS_SQRT = std::sqrt(CD_STEP_SUCCESS);
inline const float CD_STEP_FAIL_SQRT = std::sqrt(CD_STEP_FAIL);

// Using structs for Rust tuples to provide named context
struct StepRatio { float initial; float limit; };
struct StepRadians { float initial; float limit; };

// Helper to convert degrees to radians at compile time
constexpr float to_radians(float deg) {
    return deg * (std::numbers::pi_v<float> / 180.0f);
}

// Ratio of the item's min dimension to be used as initial and limit step size for the first refinement
constexpr StepRatio PRE_REFINE_CD_TL_RATIOS = { 0.25f, 0.02f };
/// Step sizes for rotation in the first refinement
constexpr StepRadians PRE_REFINE_CD_R_STEPS = { to_radians(5.0f), to_radians(1.0f) };

/// Ratio of the item's min dimension to be used as initial and limit step size for the second (final) refinement
constexpr StepRatio SND_REFINE_CD_TL_RATIOS = { 0.01f, 0.001f };
/// Step sizes for rotation in the second (final) refinement
constexpr StepRadians SND_REFINE_CD_R_STEPS = { to_radians(0.5f), to_radians(0.1f) };//to_radians(0.05f) };

/// If two samples are closer than this ratio of the item's min dimension, they are considered duplicates
constexpr float UNIQUE_SAMPLE_THRESHOLD = 0.05f;

// --- Timing and Logic ---
constexpr float DEFAULT_EXPLORE_TIME_RATIO = 0.8f;
constexpr float DEFAULT_COMPRESS_TIME_RATIO = 0.2f;

constexpr std::size_t DEFAULT_MAX_CONSEQ_FAILS_EXPL = 10;
constexpr float DEFAULT_FAIL_DECAY_RATIO_CMPR = 0.9f;

// --- Logging ---
enum class LogLevel { Info, Debug };
constexpr LogLevel LOG_LEVEL_FILTER_RELEASE = LogLevel::Info;
constexpr LogLevel LOG_LEVEL_FILTER_DEBUG = LogLevel::Debug;

// --- Complex Struct Initialization ---
// 'inline' is necessary here if this is in a header file to prevent ODR violations
inline constexpr SvgDrawOptions DRAW_OPTIONS = {
    .theme = SvgLayoutTheme::default_theme(),//SvgLayoutTheme::GRAY(),
    .quadtree = false,
    .surrogate = false,
    .highlight_collisions = true,
    .draw_cd_shapes = false,
    .highlight_cd_shapes = true
};

inline constexpr SampleConfig LBF_SAMPLE_CONFIG = {
    .n_container_samples = 1000,//2000,//2500,//3000,//1500,//1000,
    .n_focussed_samples = 0,
    .n_coord_descents = 3
};

