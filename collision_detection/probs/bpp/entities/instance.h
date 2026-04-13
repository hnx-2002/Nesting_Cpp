#pragma once
#include <vector>
#include <cassert>
#include <utility>
#include <ranges>
#include <algorithm>

#include "entities/instance.h"
#include "entities/container.h"
#include "entities/item.h"
#include "geometry/original_shape.h"
#include "probs/bpp/entities/bin.h"

/// Instance of the Bin Packing Problem.
class BPInstance : public Instance {
public:
    // The items to be packed and their demands (item, quantity)
    std::vector<std::pair<Item, std::size_t>> items_;  
    std::vector<Bin> bins_; // Set of bins available to pack the items

    float min_item_area;

    BPInstance() = default;

    BPInstance(std::vector<std::pair<Item, std::size_t>> items,
        std::vector<Bin> bins)
        : items_(std::move(items)),
        bins_(std::move(bins))
    {
        auto min_it = std::ranges::min_element(items, {}, [](const auto& pair) {
            return pair.first.area();
            });

        if (min_it != items.end()) {
            min_item_area = min_it->first.area();
        }
        //assert(instance_item_bin_ids_correct(items_, bins_));
    }

    // ---- utility functions ----

    float item_area() const
    {
        float sum = 0.0f;

        for (const auto& [item, qty] : items_) {
            sum += item.shape_orig->area() * static_cast<float>(qty);
        }

        return sum;
    }

    std::size_t item_qty(std::size_t id) const
    {
        return items_.at(id).second;
    }

    /*const std::vector<Bin>& bins() const
    {
        return bins_;
    }*/

    std::size_t bin_qty(std::size_t id) const
    {
        return bins_.at(id).stock;
    }

    std::size_t total_item_qty() const
    {
        std::size_t total = 0;

        for (const auto& item_pair : items_)
            total += item_pair.second;

        return total;
    }

    // ---- Instance interface ----

    std::vector<const Item*> items() const override
    {
        std::vector<const Item*> result;
        result.reserve(items_.size());

        for (const auto& [item, _] : items_)
            result.push_back(&item);

        return result;
    }

    std::vector<const Container*> containers() const override
    {
        std::vector<const Container*> result;
        result.reserve(bins_.size());

        for (const auto& bin : bins_)
            result.push_back(&bin.container);

        return result;
    }

    const Item& item(std::size_t id) const override
    {
        return items_.at(id).first;
    }

    const Container& container(std::size_t id) const override
    {
        return bins_.at(id).container;
    }
};