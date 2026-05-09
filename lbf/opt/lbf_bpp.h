#pragma once

#include <optional>
#include <limits>
#include <utility>
#include <chrono>
#include <format>
#include <spdlog/spdlog.h>
#include <vector>
#include <algorithm>

#include "entities/instance.h"
#include "entities/item.h"
#include "entities/placed_item.h"
#include "entities/layout.h"
#include "entities/container.h"
#include "quadtree/cd_engine.h"

#include "quadtree/filter.h"

#include "probs/bpp/entities/instance.h"
#include "probs/bpp/entities/problem.h"
#include "probs/bpp/entities/solution.h"
#include "eval/lbf_evaluator.h"
#include "samplers/sample_config.h"
#include "samplers/search.h"
#include "eval/sample_eval.h"
class Xoshiro256PlusPlus;

//maxmimum number of unsuccessful placements in holes
constexpr std::size_t MAX_PLACE_HOLES = 5;

//constexpr std::size_t ITEM_LIMIT = std::numeric_limits<std::size_t>::max();

/// Search layouts for a valid placement
template<class RNG>
std::optional<BPPlacement> search_layouts(
    const BPProblem& problem,
    const Item& item,
    const SampleConfig& config,
    RNG& rng,
    size_t& sample_counter)
{
    // search open layouts
    std::pair<
        std::optional<std::pair<DTransformation, SampleEval>>,
        std::size_t
    > placement;
    float item_area = item.area();
    float item_d = item.shape_cd->diameter;
    const auto& slots = problem.layouts.raw_slots();
    for (std::size_t i = 0; i < slots.size(); ++i) {
        const auto& slot = slots[i];
        if (!slot.value) continue;
        const Layout& layout = *slot.value;

        if (item_area > layout.container.area() - layout.used_area
            || item_d > layout.container.outer_cd->diameter)
            continue;
        LBFEvaluator evaluator(layout, item);

        auto placement = [&] {
            if (!item.min_quality) {
                return search_placement(layout, item, std::nullopt, evaluator, config, rng);
            }
            else {
                return search_placement(layout, item, std::nullopt, evaluator, config, rng,
                    HazKeyFilter::from_irrelevant_qzones(*item.min_quality, layout.get_cde().hazards_map));
            }
            }();
        
        sample_counter += placement.second;
        if (placement.first)
            return BPPlacement{
                .layout_id = BPLayoutType::open(LayKey{ static_cast<uint32_t>(i), slot.generation }),
                .item_id = item.id,
                .d_transf = placement.first->first
        };
    }

    // search bins with remaining stock
    for (std::size_t bin_id = 0; bin_id < problem.bin_stock_qtys.size(); ++bin_id)
    {
        if (problem.bin_stock_qtys[bin_id] == 0)
            continue;
        const Container& cont = problem.instance.container(bin_id);
        if (item_area > cont.area() || 
            item_d > cont.outer_cd->diameter)
            continue;
        const Layout layout(cont);
        LBFEvaluator evaluator(layout, item);
        //const CDEngine& cde =
        //    *problem.instance.container(bin_id).base_cde;
        auto placement = [&] {
            if (!item.min_quality) {
                return search_placement(layout, item, std::nullopt, evaluator, config, rng);
                }
            else {
                return search_placement(layout, item, std::nullopt, evaluator, config, rng,
                    HazKeyFilter::from_irrelevant_qzones(*item.min_quality, layout.get_cde().hazards_map));
            }
            }();
        
        sample_counter += placement.second;
        if (placement.first)
            return BPPlacement{
                .layout_id = BPLayoutType::closed(bin_id),
                .item_id = item.id,
                .d_transf = placement.first->first
        };
    }

    return std::nullopt;
}

template<class RNG>
bool search_layouts_holes(
    BPProblem& problem,
    const Item& item,
    const SampleConfig& config,
    RNG& rng,
    size_t& sample_counter)
{
    float item_area = item.area();
    if (item_area > problem.hole_pool[0].rem_area)
        return false;
    float item_d = item.shape_cd->diameter;
    bool iter_first = true;
    std::pair<LayKey, PItemKey> last_parent;
    std::size_t n = 0;
    for (auto& h : problem.hole_pool) {
        if (h.rem_area < item_area || n >= MAX_PLACE_HOLES)
            break;
        if (h.diameter < item_d)
            continue;
        if (!iter_first) {
            //skip the same parent shape's holes
            if (last_parent.first == h.l_key
                && last_parent.second == h.parent_key)
                continue;
        }
        else {
            iter_first = false;
        }
        Layout* layout = problem.layouts.get(h.l_key);
        LBFEvaluator evaluator(*layout, item);

        // hole filling
        auto h_parent = layout->placed_items.get(h.parent_key);
        //const Rect& h_bbox = h_parent->shape.holes[h.hole_index].bbox;
        const SPolygon& hole = h_parent->shape.holes[h.hole_index];
        auto hole_placement = [&] {
            if (!item.min_quality) {
                return search_placement_holes(*layout, item, hole, evaluator, config, rng);
            }
            else {
                return search_placement_holes(*layout, item, hole, evaluator, config, rng,
                    HazKeyFilter::from_irrelevant_qzones(*item.min_quality, layout->get_cde().hazards_map));
            }
            }();
        sample_counter += hole_placement.second;
        if (hole_placement.first) {
            h.rem_area -= item_area;

            PItemKey pk = layout->place_item_holes(item, hole_placement.first->first,
                problem.instance.min_item_area, h.parent_key);
            layout->placed_items.get(h.parent_key)->nested_children.push_back(pk);
            problem.place_item_holes(layout, h.l_key, pk);
            problem.item_demand_qtys[item.id]--;
            return true;
        }
        else {
            n++;
        }
        last_parent = { h.l_key, h.parent_key };
    }
    return false;
}

template<class RNG>
std::optional<BPPlacement> search_layouts_sort(
    const BPProblem& problem,
    const Item& item,
    const SampleConfig& config,
    RNG& rng,
    size_t sample_counter)
{
    // search open layouts
    std::pair<
        std::optional<std::pair<DTransformation, SampleEval>>,
        std::size_t
    > placement;
    float item_area = item.area();
    float item_d = item.shape_cd->diameter;
    if (!problem.sorted_layout_keys.empty()) {
        const auto& slots = problem.layouts.raw_slots();
        for (const auto& key : problem.sorted_layout_keys) {
            const Layout& layout = *slots[key.index].value;

            if (item_area > layout.container.area() - layout.used_area
                || item_d > layout.container.outer_cd->diameter)
                continue;
            LBFEvaluator evaluator(layout, item);

            if (!item.min_quality)
            {
                placement = search_placement(layout, item, std::nullopt, evaluator,
                    config, rng);
            }
            else
            {
                placement = search_placement(layout, item, std::nullopt, evaluator,
                    config, rng, HazKeyFilter::from_irrelevant_qzones(
                        *item.min_quality,
                        layout.get_cde().hazards_map));
            }

            sample_counter += placement.second;
            if (placement.first)
                return BPPlacement{
                    .layout_id = BPLayoutType::open(key),
                    .item_id = item.id,
                    .d_transf = (*placement.first).first
            };
        }
    }

    // search bins with remaining stock
    for (std::size_t bin_id = 0; bin_id < problem.bin_stock_qtys.size(); ++bin_id)
    {
        if (problem.bin_stock_qtys[bin_id] == 0)
            continue;
        const Container& cont = problem.instance.container(bin_id);
        if (item_area > cont.area() ||
            item_d > cont.outer_cd->diameter)
            continue;
        const Layout layout(cont);
        LBFEvaluator evaluator(layout, item);
        //const CDEngine& cde =
        //    *problem.instance.container(bin_id).base_cde;

        if (!item.min_quality)
        {
            placement = search_placement(layout, item, std::nullopt, evaluator,
                config, rng);
        }
        else
        {
            placement = search_placement(layout, item, std::nullopt, evaluator,
                config, rng, HazKeyFilter::from_irrelevant_qzones(
                    *item.min_quality,
                    layout.get_cde().hazards_map));
        }

        sample_counter += placement.second;
        if (placement.first)
            return BPPlacement{
                .layout_id = BPLayoutType::closed(bin_id),
                .item_id = item.id,
                .d_transf = (*placement.first).first
        };
    }

    return std::nullopt;
}

/// Left-Bottom-Fill optimizer for Bin Packing problems.
class LBFOptimizerBP
{
public:
    //BPInstance instance;
    BPProblem problem;
    SampleConfig config; 

    /// fast non-cryptographic RNG
    Xoshiro256PlusPlus& rng;

    size_t sample_counter = 0;

public:

    LBFOptimizerBP(
        const BPInstance& instance,
        const SampleConfig& config,
        Xoshiro256PlusPlus& rng)
        : problem(instance),
        config(config),
        rng(rng)
    {
    }

    BPSolution solve()
    {
        auto start = std::chrono::steady_clock::now();
        std::size_t placed = 0;
        const BPInstance& instance = problem.instance;
        const auto order = item_placement_order(instance);
        for (const std::size_t item_id : order)
        {
            const Item& item = instance.item(item_id);

            while (problem.item_demand_qtys[item_id] > 0)
            {
                //hole filling
                if (!problem.hole_pool.empty() && search_layouts_holes(problem, item, config, rng, sample_counter)) {
                    placed++;
                    continue;
                }

                auto placement = search_layouts(problem, item, config, rng, sample_counter);

                if (!placement) {
                    spdlog::info("Item {} is not placed.", item_id);
                    break;
                }

                problem.place_item(*placement);

                // log placement
                placed++;
                if (placement->layout_id.type == BPLayoutType::Type::Open)
                    spdlog::info("[LBF] placing item with id {} in Layout {}", item_id, placement->layout_id.lkey.index);
                else
                    spdlog::info("[LBF] placing item with id {} in a new Layout {}", item_id, placement->layout_id.bin_id);

                //if (placed >= ITEM_LIMIT)
                //    break;
            }
        }

        problem.update_min_item_area();

        BPSolution solution = problem.save();

        auto end = std::chrono::steady_clock::now();

        double elapsed_ms =
            std::chrono::duration<double, std::milli>(end - start).count();

        spdlog::info("[LBF] optimization finished in {:.3f}ms ({} samples)", elapsed_ms, sample_counter);

        std::size_t total_items = 0;
        float total_used_area = 0;
        float total_area = 0;
        std::size_t i = 0;
        solution.layout_snapshots.for_each_value([&](const LayoutSnapshot& ls)
            {
                total_items += ls.placed_items.size();
                float width = 0.0f;
                ls.placed_items.for_each_value([&](const PlacedItem& pi) {
                    width = std::max(width, pi.shape.bbox.x_max); });
                spdlog::info("[LBF] the width of placed items in Layout {} is {:.2f}", i,
                    width);
                total_used_area += ls.used_area;
                const float a = ls.container.area();
                total_area += a;
                spdlog::info("[LBF] the average density of solution Layout {} is {:.2}%", i,
                    (ls.used_area / a) * 100.0f);
                ++i;
            });
        //should calculate density incrementally when placing items
        float density = total_used_area / total_area * 100.0f;
        spdlog::info("[LBF] solution contains {} items with an average density of {:.2}%", total_items,
            density);

        return solution;
    }
};
