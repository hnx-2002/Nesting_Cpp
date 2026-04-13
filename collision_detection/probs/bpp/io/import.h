#include <vector>
#include <algorithm>
#include <execution>
#include <stdexcept>
#include <string>
#include <numeric>
#include <format>

#include "entities/item.h"
#include "io/import.h"
#include "probs/bpp/entities/instance.h"
#include "probs/bpp/entities/bin.h"
#include "probs/bpp/entities/solution.h"
#include "probs/bpp/entities/problem.h"
#include "probs/bpp/io/ext_repr.h"
#include "entities/layout.h"

//Imports an instance into the library.
BPInstance import_instance(const Importer& importer, const ExtBPInstance& ext_instance) {

    // --- Process Items ---
    /*std::vector<std::pair<Item, size_t>> items;
    items.reserve(ext_instance.items.size());
    for (const auto& ext_item : ext_instance.items) {
        if (ext_item.demand <= 0) continue;
        Item item = importer.import_item(ext_item.base);
        items.emplace_back(std::move(item), static_cast<size_t>(ext_item.demand));
    }*/
    std::vector<const ExtBPItem*> filtered;
    filtered.reserve(ext_instance.items.size());

    for (const auto& ext_item : ext_instance.items) {
        if (ext_item.demand > 0)
            filtered.push_back(&ext_item);
    }

    // Now fully parallel transform
    std::vector<std::pair<Item, size_t>> items(filtered.size());

    std::transform(std::execution::par,
        filtered.begin(), filtered.end(),
        items.begin(),
        [&](const ExtBPItem* ext_item) {
            Item item = importer.import_item(ext_item->base);
            return std::make_pair(std::move(item),
                static_cast<size_t>(ext_item->demand));
        });

    if (items.empty()) {
        throw std::runtime_error("ExtBPInstance must have at least one item with positive demand");
    }

    // Sort by ID
    std::sort(items.begin(), items.end(), [](const auto& a, const auto& b) noexcept {
        return a.first.id < b.first.id;
        });

    // Validation (ensure!)
    for (size_t i = 0; i < items.size(); ++i) {
        if (items[i].first.id != i) {
            throw std::runtime_error("All items should have consecutive IDs starting from 0.");
        }
    }

    // --- Process Bins ---
    std::vector<Bin> bins;
    bins.reserve(ext_instance.bins.size());

    for (const auto& ext_bin : ext_instance.bins) {
        if (ext_bin.stock <= 0) continue;
        auto container = importer.import_container(ext_bin.base);
        bins.emplace_back(std::move(container), ext_bin.stock, ext_bin.cost);
    }

    if (bins.empty()) {
        throw std::runtime_error("ExtBPInstance must have at least one bin with positive stock");
    }

    std::sort(bins.begin(), bins.end(), [](const Bin& a, const Bin& b) {
        return a.id < b.id;
        });

    for (size_t i = 0; i < bins.size(); ++i) {
        if (bins[i].id != i) {
            throw std::runtime_error("All bins should have consecutive IDs starting from 0.");
        }
    }

    return BPInstance(std::move(items), std::move(bins));
}

/**
    * Imports a solution into the library.
    */
BPSolution import_solution(const BPInstance& instance, const ExtBPSolution& ext_solution) {
    BPProblem prob(instance);
    for (const auto& layout: ext_solution.layouts) {
        const auto& container = instance.container(static_cast<size_t>(layout.container_id));
        LayKey k = prob.register_layout(Layout(container));
        for (const auto& ext_placement : layout.placed_items) {
            const size_t item_id = static_cast<size_t>(ext_placement.item_id);
            const auto& item = instance.item(item_id);
            DTransformation d_transf = Importer::ext_to_int_transformation(
                ext_placement.transformation.to_DT(),
                item.shape_orig->pre_transform);
            // Place the item into the problem context
            prob.place_item(BPPlacement{ BPLayoutType::open(k), item_id, d_transf });
        }
    }

    return prob.save();
}
