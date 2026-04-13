#pragma once

#include <random>

#include "samplers/rotation_distr.h"
#include "geometry/transformation.h"
#include "geometry/primitives.h"

class Item;

/// Samples a DTransformation uniformly at random in a given Rect and UniformRotDistr.
class UniformRectSampler
{
public:
    std::uniform_real_distribution<float> uniform_x;
    std::uniform_real_distribution<float> uniform_y;

    UniformRotDistr uniform_r;

public:

    UniformRectSampler(const Rect& bbox, const Item& item)
        : uniform_x(bbox.x_min, bbox.x_max),
        uniform_y(bbox.y_min, bbox.y_max),
        uniform_r(UniformRotDistr::from_item(item))
    {
    }

    template<class RNG>
    DTransformation sample(RNG& rng) 
    {
        return DTransformation(uniform_r.sample(rng), uniform_x(rng), uniform_y(rng));
    }
};