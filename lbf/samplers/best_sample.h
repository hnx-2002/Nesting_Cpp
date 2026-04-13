#pragma once

#include <vector>
#include <algorithm>
#include <cmath>
#include <optional>
#include <numbers>
#include <utility>

#include "geometry/transformation.h"
#include "eval/sample_eval.h"

inline bool dtransfs_are_similar(
    const DTransformation& dt1,
    const DTransformation& dt2,
    float pos_threshold,
    float angle_threshold_rad
) {
    if (std::abs(dt1.translation_x - dt2.translation_x) < pos_threshold 
        && std::abs(dt1.translation_y - dt2.translation_y) < pos_threshold) {
        //shortest distance between two angles on a circle.
        float diff = std::abs(dt1.rotation - dt2.rotation);
        float two_pi = 2.0f * std::numbers::pi_v<float>;
        diff = std::fmod(diff, two_pi);
        if (diff > std::numbers::pi_v<float>) {
            diff = two_pi - diff;
        }

        // 1.0f degree in radians
        return diff < angle_threshold_rad;
    }
    return false;
}

inline constexpr float angle_thresh = std::numbers::pi_v<float> / 180.0f;
// --- Main Class ---

class BestSamples {
public:
    const size_t size;
    std::vector<std::pair<DTransformation, SampleEval>> samples;
    const float unique_thresh;
public:
    BestSamples(size_t size, float unique_thresh)
        : size(size), unique_thresh(unique_thresh) {
        samples.reserve(size);
    }

    SampleEval upper_bound() const {
        if (samples.size() >= size) {
            return samples.back().second;
        }
        return SampleEval::Invalid();
    }

    bool report(DTransformation dt, SampleEval eval) {
        // 1. Early exit if the sample is worse than our worst stored sample
        if (eval >= upper_bound()) {
            return false;
        }
        // find if we should reject the new sample 
        // OR if the new sample should replace existing similar ones.
        for (auto it = samples.begin(); it != samples.end(); ) {
            if (dtransfs_are_similar(it->first, dt, unique_thresh, angle_thresh)) {
                if (eval >= it->second) {
                    // We already have a similar sample that is better or equal
                    return false;
                }
                else {
                    // The new sample is better than this similar one. 
                    // Remove the old one and keep looking (there might be multiple similar).
                    it = samples.erase(it);
                    continue;
                }
            }
            ++it;
        }
        // 3. Keep within capacity
        if (samples.size() >= size) {
            samples.pop_back();
        }

        // 4. Binary Search Insertion (Maintains Sort in O(N))
        auto insert_pos = std::lower_bound(samples.begin(), samples.end(), eval,
            [](const auto& pair, const SampleEval& val) {
                return pair.second < val;
            });

        samples.insert(insert_pos, { dt, eval });
        return true;
    }

    std::optional<std::pair<DTransformation, SampleEval>> best() const {
        if (samples.empty()) return std::nullopt;
        return samples.front();
    }
};