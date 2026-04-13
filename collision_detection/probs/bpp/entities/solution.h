#pragma once
#include <chrono>

#include "entities/layout.h"
#include "entities/placed_item.h"
#include "probs/bpp/entities/instance.h"

using Instant = std::chrono::steady_clock::time_point;

class BPSolution {
public:
    // A map of the layout snapshots, identified by the same keys as in the problem
    SecondaryMap<LayKey, LayoutSnapshot> layout_snapshots;
    // Instant the solution was created
    Instant time_stamp;

    float density(const BPInstance& instance) const
    {
        float total_bin_area = 0.0f;
        float total_item_area = 0.0f;

        layout_snapshots.for_each_value(
            [&](const LayoutSnapshot& ls)
            {
                total_bin_area += ls.container.area();
                total_item_area += ls.placed_item_area(instance);
            });

        return total_item_area / total_bin_area;
    }

    std::uint64_t cost(const BPInstance& instance) const
    {
        std::uint64_t total = 0;

        layout_snapshots.for_each_value(
            [&](const LayoutSnapshot& ls)
            {
                std::size_t id = ls.container.id;
                total += instance.bins_[id].cost;
            });

        return total;
    }
};