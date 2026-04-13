#pragma once

#include <random>
#include <algorithm>
#include <cmath>
#include <cassert>
#include <utility>
#include <numbers>

#include "samplers/rotation_distr.h"
#include "geometry/transformation.h"
#include "geometry/primitives.h"

class Item;

/// The stddev of translation starts at 1% and ends at 0.05% of the largest dimension of the bounding box.
constexpr std::pair<float, float> SD_TRANSL = { 0.01f, 0.0005f };

/// The stddev of rotation starts at 2бу and ends at 0.5бу.
constexpr std::pair<float, float> SD_ROT = {
    2.0f * std::numbers::pi_v<float> / 180.0f,
    0.5f * std::numbers::pi_v<float> / 180.0f
};

/// Creates Transformation samples for a given item.
/// Samples are drawn from normal distributions with decaying standard deviations.
/// Each time an improvement is found, the mean is shifted to the new best transformation.
class LSSampler
{
private:

    std::normal_distribution<float> normal_x;
    std::normal_distribution<float> normal_y;
    NormalRotDistr normal_r;

    float sd_transl;
    float sd_rot;

    std::pair<float, float> sd_transl_range;//the first is init, the second is log of end/init
    std::pair<float, float> sd_rot_range;//the first is init, the second is log of end/init

public:

    std::size_t n_samples = 0;

public:

    LSSampler(
        const Item& item,
        const DTransformation& ref_transform,
        std::pair<float, float> sd_transl_range_,
        std::pair<float, float> sd_rot_range_
    )
        : sd_transl(sd_transl_range_.first),
        sd_rot(sd_rot_range_.first),
        normal_x(ref_transform.translation_x, sd_transl),
        normal_y(ref_transform.translation_y, sd_transl),
        normal_r(NormalRotDistr::from_item(item, ref_transform.rotation, sd_rot))
    {
        sd_transl_range.first = sd_transl_range_.first;
        sd_transl_range.second = std::log(sd_transl_range_.second / sd_transl_range_.first);
        sd_rot_range.first = sd_rot_range_.first;
        sd_rot_range.second = std::log(sd_rot_range_.second / sd_rot_range_.first);
    }

    /// Creates a sampler with default ranges.
    static LSSampler from_defaults(
        const Item& item,
        const DTransformation& ref_transform,
        const Rect& bbox
    )
    {
        float max_dim = std::max(bbox.width(), bbox.height());

        std::pair<float, float> sd_transl_range = {
            SD_TRANSL.first * max_dim,
            SD_TRANSL.second * max_dim
        };

        return LSSampler(item, ref_transform, sd_transl_range, SD_ROT);
    }

    /// Shifts the mean of the distributions.
    void shift_mean(const DTransformation& ref_transform)
    {
        normal_x.param(
            std::normal_distribution<float>::param_type{ ref_transform.translation_x, sd_transl });
        normal_y.param(
            std::normal_distribution<float>::param_type{ ref_transform.translation_y, sd_transl }
        );

        normal_r.set_mean(ref_transform.rotation);
    }

    /// Sets the standard deviation.
    void set_stddev(float stddev_transl, float stddev_rot)
    {
        assert(stddev_transl >= 0.0f && stddev_rot >= 0.0f);

        sd_transl = stddev_transl;
        sd_rot = stddev_rot;
        normal_x.param(
            std::normal_distribution<float>::param_type{ normal_x.mean(), sd_transl });
        normal_y.param(
            std::normal_distribution<float>::param_type{ normal_y.mean(), sd_transl }
        );

        normal_r.set_stddev(sd_rot);
    }

    /// Exponential decay of stddev. progress_pct should be in [0,1]
    void decay_stddev(float progress_pct)
    {
        auto calc_stddev =
            [](std::pair<float, float> range, float pct)
            {
                return range.first * std::exp(range.second * pct);
            };

        set_stddev(
            calc_stddev(sd_transl_range, progress_pct),
            calc_stddev(sd_rot_range, progress_pct)
        );
    }

    /// Sample a transformation.
    template<class RNG>
    DTransformation sample(RNG& rng)
    {
        ++n_samples;

        float r = normal_r.sample(rng);
        float x = normal_x(rng);
        float y = normal_y(rng);

        return DTransformation(r, x, y);
    }
};