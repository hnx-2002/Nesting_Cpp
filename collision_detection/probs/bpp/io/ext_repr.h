#pragma once

#include <string>
#include <vector>
#include <cstdint>

#include "io/ext_repr.h" 

/// Item with a demand
struct ExtBPItem {
    /// External representation of the item in the base library
    /// In C++, we use composition to mimic #[serde(flatten)]
    ExtItem base;

    /// Amount of times this item has to be produced
    uint64_t demand;
};
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(ExtBPItem, base, demand)

/// Bin with a stock quantity and cost
struct ExtBin {
    ExtContainer base;

    /// The number of copies of this bin available to be used
    size_t stock;

    /// The cost of using a bin of this type
    uint64_t cost;
};
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(ExtBin, base, stock, cost)

/// Bin Packing Problem instance
struct ExtBPInstance {
    /// The name of the instance
    std::string name;

    /// Set of items to be produced
    std::vector<ExtBPItem> items;

    /// Set of bins to be used
    std::vector<ExtBin> bins;
};
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(ExtBPInstance, name, items, bins)

/// Bin Packing Problem solution
struct ExtBPSolution {
    /// Total cost of all the bins used in the solution
    uint64_t cost;

    /// Layouts which compose the solution
    std::vector<ExtLayout> layouts;

    /// Sum of the area of the produced items divided by the sum of the area of the containers
    float density;

    /// The time it took to generate the solution in seconds
    uint64_t run_time_sec;
};
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(ExtBPSolution, cost, layouts, density, run_time_sec)
