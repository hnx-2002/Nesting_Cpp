#pragma once

#include <algorithm>

#include "geometry/primitives.h"
//#include "geometry/simple_polygon.h"

/// Horizontal dimension importance multiplier
inline constexpr float X_MULTIPLIER = 10.0f;

/// The loss LBF assigned to a placing option.
/// Weighted sum of the x_max and y_max of the shape.
/// Horizontal dimension is more important.
struct LBFLoss
{
public:

    /*float x_max{};
    float y_max{};*/
    float cost_value{};

    LBFLoss() = default;

    LBFLoss(float x_max, float y_max)
        : cost_value(x_max* X_MULTIPLIER + y_max) {
        //x_max(x_max), y_max(y_max),
    }

    static LBFLoss from_bbox(const Rect& bbox)
    {
        return LBFLoss(bbox.x_max, bbox.y_max);
    }

    template <typename Shape>
    static LBFLoss from_shape(const Shape& shape)
    {
        return from_bbox(shape.bbox);
    }

    /// Tightens a sampling Rect to eliminate regions
    /// which would never produce a lower loss.
    float tighten_sample_xmax(float x_max) const
    {
        return std::min(x_max, cost_value / X_MULTIPLIER);
    }

    bool operator==(const LBFLoss& other) const = default;

    bool operator<(const LBFLoss& other) const
    {
        return cost_value < other.cost_value;
    }
};