#pragma once

#include <vector>
#include <optional>
#include <algorithm>
#include <numeric>
#include <iostream>
#include <chrono>

#include "eval/lbf_evaluator.h"
#include "eval/sample_eval.h"
#include "samplers/search.h"
#include "samplers/xoshiro.h"
//#include "assertions.h"

// Assume these exist
// SPInstance, SPProblem, SPPlacement, SampleConfig
// Xoshiro256PlusPlus

class LBFBuilder {
public:
    SPProblem prob;
    Xoshiro256PlusPlus& rng;
    SampleConfig sample_config;

public:
    LBFBuilder(
        const SPInstance& instance_,
        Xoshiro256PlusPlus& rng_,
        const SampleConfig& sample_config_)
        : prob(instance_),  
        rng(rng_),
        sample_config(sample_config_)
    {
    }

    LBFBuilder& construct() {
        auto start = std::chrono::high_resolution_clock::now();

        const std::size_t n_items = prob.instance.items.size();

        // ---- Step 1: compute sort keys (cached)
        struct ItemKey {
            std::size_t id;
            float key;
        };

        std::vector<ItemKey> keys;
        keys.reserve(n_items);

        for (std::size_t id = 0; id < n_items; ++id) {
            const auto& item_shape = prob.instance.item(id).shape_cd;
            const float convex_hull_area = item_shape->surrogate().convex_hull_area;
            const float diameter = item_shape->diameter;

            keys.emplace_back(id, convex_hull_area * diameter);
        }

        // ---- Step 2: sort descending 
        std::sort(keys.begin(), keys.end(),
            [](const ItemKey& a, const ItemKey& b) {
                return a.key > b.key;
            });

        // ---- Step 3: expand by demand quantity
        std::vector<std::size_t> sorted_item_indices;
        sorted_item_indices.reserve(prob.instance.total_item_qty());
        for (const auto& k : keys) {
            std::size_t qty = prob.item_demand_qtys[k.id];
            for (std::size_t i = 0; i < qty; ++i) {
                sorted_item_indices.push_back(k.id);
            }
        }

#ifndef NDEBUG
        std::cout << "[CONSTR] placing items in order: ";
        for (auto id : sorted_item_indices) std::cout << id << " ";
        std::cout << "\n";
#endif

        // ---- Step 4: place items
        for (auto item_id : sorted_item_indices) {
            place_item(item_id);
        }

        prob.fit_strip();

        auto end = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double> elapsed = end - start;

#ifndef NDEBUG
        std::cout << "[CONSTR] placed all items in width: "
            << prob.strip_width()
            << " (in " << elapsed.count() << "s)\n";
#endif
        return *this;
    }

private:
    void place_item(std::size_t item_id) {
        while (true) {
            auto placement = find_placement(item_id);

            if (placement.has_value()) {
                prob.place_item(*placement);
#ifndef NDEBUG
                std::cout << "[CONSTR] placing item "
                    << prob.layout.placed_items.size() << "/"
                    << prob.instance.total_item_qty()
                    << " with id " << placement->item_id
                    << " at [" << placement->d_transf.rotation 
                    << ", (" <<placement->d_transf.translation_x
                    <<", " << placement->d_transf.translation_y << ")]\n";
#endif
                return;
            }

            // Failed → expand strip
#ifndef NDEBUG
            std::cout << "[CONSTR] failed to place item with id "
                << item_id << ", expanding strip width\n";
#endif

            prob.change_strip_width(prob.strip_width() * 1.2);

            //if (!assertions::strip_width_is_in_check(prob)) {
            //    throw std::runtime_error(
            //        "strip-width is running away, item does not fit");
            //}
        }
    }

    std::optional<SPPlacement> find_placement(std::size_t item_id) {
        const auto& layout = prob.layout;
        const auto& item = prob.instance.item(item_id);

        LBFEvaluator evaluator(layout, item);

        auto result = search_placement(
            layout,
            item,
            std::nullopt,
            evaluator,
            sample_config,
            rng
        );

        auto& best_sample = result.first;

        if (best_sample.has_value()) {
            const auto& [d_transf, eval] = *best_sample;

            if (std::holds_alternative<SampleEval::Clear>(eval)) {
                return SPPlacement{ item_id, d_transf };
            }
        }

        return std::nullopt;
    }
};