#pragma once

#include <vector>
#include <optional>
#include <cmath>
#include <algorithm>
#include <numbers>
#include <random>
#include <limits>
#include <array>

#include "entities/item.h"
#include "geometry/transformation.h"
#include "geometry/geo_enums.h"
#include "geometry/primitives.h"
#include "samplers/xoshiro.h"

// --------------------------------------------
// Constants
// --------------------------------------------
constexpr size_t ROT_N_SAMPLES = 16;//increase??
// number of rotations to sample for continuous rotation

// --------------------------------------------
// Range helper
// --------------------------------------------
struct RangeF {
    float min;
    float max;

    bool empty() const noexcept {
        return min >= max;
    }
};

inline RangeF intersect_range(const RangeF& a, const RangeF& b) {
    return {
        std::max(a.min, b.min),
        std::min(a.max, b.max)
    };
}

// --------------------------------------------
// RotEntry
// --------------------------------------------
struct RotEntry {
    float r;
    RangeF x_range;
    RangeF y_range;
};

struct RotationMath {
    float angle;
    float cos_val;
    float sin_val;
};

/// A sampler that creates uniform samples for an item within a bounding box
class UniformBBoxSampler {
private:
    /// The list of possible rotations and their corresponding x and y ranges
    std::vector<RotEntry> rot_entries;

public:
    UniformBBoxSampler() = default;

    static inline const std::array<RotationMath, ROT_N_SAMPLES> rot_arr = []() {
        std::array<RotationMath, ROT_N_SAMPLES> arr{};
        constexpr float pi = std::numbers::pi_v<float>;
        constexpr float step = 2.0f * pi / static_cast<float>(ROT_N_SAMPLES);

        for (size_t i = 0; i < ROT_N_SAMPLES; ++i) {
            float r = static_cast<float>(i) * step;
            arr[i] = { r, std::cos(r), std::sin(r) };
        }
        return arr;
        }();

    static std::optional<UniformBBoxSampler> create(
        const Rect& sample_bbox,
        const Item& item,
        const Rect& container_bbox)
    {
        std::vector<RotEntry> rot_entries;
        // for each possible rotation, calculate the sample ranges (x and y)
        // where the item resides fully inside the container and is within the sample bounding box
        const RangeF sample_x_range{ sample_bbox.x_min, sample_bbox.x_max };
        const RangeF sample_y_range{ sample_bbox.y_min, sample_bbox.y_max };

        auto process_rotation = [&](const RotationMath& rm) {
            // Fast BBox calculation for rotated points
            float x_min = std::numeric_limits<float>::max();
            float x_max = -std::numeric_limits<float>::max();
            float y_min = std::numeric_limits<float>::max();
            float y_max = -std::numeric_limits<float>::max();

            for (const auto& id : item.shape_cd->surrogate->convex_hull_indices) {
                const Point& p = item.shape_cd->outer.vertices[id];
                float tx = p.x * rm.cos_val - p.y * rm.sin_val;
                float ty = p.x * rm.sin_val + p.y * rm.cos_val;
                x_min = std::min(x_min, tx); x_max = std::max(x_max, tx);
                y_min = std::min(y_min, ty); y_max = std::max(y_max, ty);
            }

            //narrow the container range to account for the rotated shape
            RangeF cont_x{ container_bbox.x_min - x_min, container_bbox.x_max - x_max };
            RangeF cont_y{ container_bbox.y_min - y_min, container_bbox.y_max - y_max };
            if (!cont_x.empty() && !cont_y.empty()) {
                // Intersect with sample bbox
                RangeF final_x = intersect_range(cont_x, sample_x_range);
                RangeF final_y = intersect_range(cont_y, sample_y_range);
                if (!final_x.empty() && !final_y.empty()) {
                    rot_entries.emplace_back(rm.angle, final_x, final_y);
                }
            }
            };
        // ---- Handle rotation modes
        const auto& rot_logic = item.allowed_rotation;
        switch (rot_logic.kind()) {
        case RotationRange::Kind::None:
            process_rotation({ 0.0f, 1.0f, 0.0f });
            break;

        case RotationRange::Kind::Discrete:
            rot_entries.reserve(rot_logic.values().size());
            for (float r : rot_logic.values()) {
                process_rotation({ r, std::cos(r), std::sin(r) });
            }
            break;

        case RotationRange::Kind::Continuous: {
            // for continuous rotation, we sample a set of rotations spaced evenly
            if (item.sym_180) {
                size_t n = static_cast<size_t>(ROT_N_SAMPLES / 2);
                rot_entries.reserve(n);
                for (int i = 0; i < n; ++i) {
                    process_rotation(rot_arr[i]);
                }
            }
            else {
                rot_entries.reserve(ROT_N_SAMPLES);
                for (const auto& rm : rot_arr) {
                    process_rotation(rm);
                }
            }
            break;
        }
        }

        if (rot_entries.empty()) {
            return std::nullopt;
        }

        UniformBBoxSampler sampler;
        sampler.rot_entries = std::move(rot_entries);

        return sampler;
    }

    //sample inside the sample_bbox
    static std::optional<UniformBBoxSampler> create(
        const Rect& sample_bbox,
        const Item& item)
    {
        std::vector<RotEntry> rot_entries;
        auto process_rotation = [&](const RotationMath& rm) {
            float x_min = std::numeric_limits<float>::max();
            float x_max = -std::numeric_limits<float>::max();
            float y_min = std::numeric_limits<float>::max();
            float y_max = -std::numeric_limits<float>::max();

            for (const auto& id : item.shape_cd->surrogate->convex_hull_indices) {
                const Point& p = item.shape_cd->outer.vertices[id];
                // Use precomputed trig values
                float tx = p.x * rm.cos_val - p.y * rm.sin_val;
                float ty = p.x * rm.sin_val + p.y * rm.cos_val;
                x_min = std::min(x_min, tx); x_max = std::max(x_max, tx);
                y_min = std::min(y_min, ty); y_max = std::max(y_max, ty);
            }

            RangeF cont_x{ sample_bbox.x_min - x_min, sample_bbox.x_max - x_max };
            RangeF cont_y{ sample_bbox.y_min - y_min, sample_bbox.y_max - y_max };

            if (!cont_x.empty() && !cont_y.empty()) {
                rot_entries.emplace_back(rm.angle, cont_x, cont_y);
            }
            };
        // ---- Handle rotation modes
        const auto& rot_logic = item.allowed_rotation;
        switch (rot_logic.kind()) {
        case RotationRange::Kind::None:
            process_rotation({ 0.0f, 1.0f, 0.0f });
            break;

        case RotationRange::Kind::Discrete:
            for (float r : rot_logic.values()) {
                process_rotation({ r, std::cos(r), std::sin(r) });
            }
            break;

        case RotationRange::Kind::Continuous: {
            // for continuous rotation, we sample a set of rotations spaced evenly
            if (item.sym_180) {
                size_t n = static_cast<size_t>(ROT_N_SAMPLES / 2);
                rot_entries.reserve(n);
                for (int i = 0; i < n; ++i) {
                    process_rotation(rot_arr[i]);
                }
            }
            else {
                rot_entries.reserve(ROT_N_SAMPLES);
                for (const auto& rm : rot_arr) {
                    process_rotation(rm);
                }
            }
            break;
        }
        }
        if (rot_entries.empty()) {
            return std::nullopt;
        }

        UniformBBoxSampler sampler;
        sampler.rot_entries = std::move(rot_entries);

        return sampler;
    }

    // ----------------------------------------
    // Sampling
    // ----------------------------------------
    template<typename RNG>
    DTransformation sample(RNG& rng) const {
        // randomly select a rotation
        std::uniform_int_distribution<size_t> dist(0, rot_entries.size() - 1);
        const RotEntry& entry = rot_entries[dist(rng)];
        // sample a random x and y value within the valid range
        float x = entry.x_range.min +
            (entry.x_range.max - entry.x_range.min) * static_cast<float>(rng.next_double());

        float y = entry.y_range.min +
            (entry.y_range.max - entry.y_range.min) * static_cast<float>(rng.next_double());

        return DTransformation(entry.r, x, y);
    }
};

// Converts a sample transformation to the closest feasible transformation. 
// (for now just mapping rotation to the closest allowed one)
inline DTransformation convert_sample_to_closest_feasible(
    const DTransformation& dt,
    const Item& item)
{
    float feasible_rotation = 0.0f;

    switch (item.allowed_rotation.kind()) {
    case RotationRange::Kind::None:
        feasible_rotation = 0.0f;
        break;

    case RotationRange::Kind::Discrete: {
        const auto& rotation_v = item.allowed_rotation.values();
        float best_r = rotation_v[0];
        float best_dist = std::numeric_limits<float>::max();

        for (float r : rotation_v) {
            float delta = DTransformation::normalize_rotation(dt.rotation - r);
            float dist = std::abs(delta);

            if (dist < best_dist) {
                best_dist = dist;
                best_r = r;
            }
        }

        feasible_rotation = best_r;
        break;
    }

    case RotationRange::Kind::Continuous:
        // for continuous rotation, we can just use the sample rotation
        feasible_rotation = dt.rotation;
        break;
    }

    return DTransformation(feasible_rotation, dt.translation_x, dt.translation_y);
}