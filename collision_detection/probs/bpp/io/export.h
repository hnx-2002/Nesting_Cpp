#include <vector>
#include <chrono>
#include <algorithm>
#include <iterator>

// Assuming these types exist in your project namespace
#include "probs/bpp/entities/solution.h"
#include "probs/bpp/io/ext_repr.h"
#include "io/export.h"

class BPInstance;
/**
 * Exports a solution out of the library
 */
ExtBPSolution export_solution(
    const BPInstance& instance,
    const BPSolution& solution,
    std::chrono::steady_clock::time_point epoch
) {
    // 1. Calculate duration and convert to seconds
    auto duration = solution.time_stamp - epoch;
    auto run_time_sec = std::chrono::duration_cast<std::chrono::seconds>(duration).count();

    std::vector<ExtLayout> exported_layouts;
    exported_layouts.reserve(solution.layout_snapshots.len());
    solution.layout_snapshots.for_each_value([&](const LayoutSnapshot& l)
        {
            exported_layouts.push_back(export_layout_snapshot(l, instance));
        });

    // 3. Construct and return the ExtBPSolution
    return ExtBPSolution{
        solution.cost(instance),
        std::move(exported_layouts),
        solution.density(instance),
        static_cast<uint64_t>(run_time_sec)
    };
}