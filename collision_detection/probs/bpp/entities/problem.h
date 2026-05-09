#pragma once

#include <vector>
#include <cstdint>
#include <chrono>
#include <cassert>
#include <utility>
#include <limits>
#include <algorithm>
#include <cmath>

#include "entities/layout.h"
#include "entities/placed_item.h"
#include "geometry/transformation.h"
#include "probs/bpp/entities/instance.h"
#include "probs/bpp/entities/solution.h"
//#include "probs/bpp/util/assertions.h"

/// Enum to distinguish between already existing [`Layout`]s and new ones.
struct BPLayoutType {
    enum Type { Open, Closed } type;
    // An existing layout, identified by its key
    LayKey lkey{};
    // A layout that does not yet exist, but can be created by 'opening' a new bin
    size_t bin_id{};

    static BPLayoutType open(LayKey k) {
        return { Open, k, {} };
    }

    static BPLayoutType closed(size_t id) {
        /*BPLayoutType t;
        t.type = Closed;
        t.bin_id = id;*/
        return { Closed, {}, id };
    }
};

// Encapsulates all required information to place an [`Item`](entities::Item) in a [`BPProblem`].
struct BPPlacement {
    BPLayoutType layout_id;
    size_t item_id;
    DTransformation d_transf;// The transformation to apply to the item when placing it

    static BPPlacement fromPlacedItem(
        BPLayoutType layout_id,
        const PlacedItem& placed_item)
    {
        return BPPlacement{
            layout_id,
            placed_item.item_id,
            placed_item.d_transf
        };
    }
};

struct HoleEntry {
    LayKey l_key; // The layout this hole belongs to
    PItemKey parent_key;  // The item this hole belongs to
    size_t hole_index;    // Index in the parent's hole vector
    //Rect bbox;
    float rem_area; //remaining area of the hole
    float diameter;
};

// Dynamic counterpart of [`BPInstance`].
class BPProblem {
public:

    BPInstance instance;

    SlotMap<LayKey, Layout> layouts;

    std::vector<std::size_t> item_demand_qtys;
    std::vector<std::size_t> bin_stock_qtys;

    std::vector<LayKey> sorted_layout_keys;
    std::vector<HoleEntry> hole_pool;

public:

    BPProblem(BPInstance instance_)
        : instance(std::move(instance_)) 
    {
        item_demand_qtys.reserve(instance.items_.size());
        for (const auto& it : instance.items_)
            item_demand_qtys.push_back(it.second);

        bin_stock_qtys.reserve(instance.bins_.size());
        std::size_t total_stock = 0;
        float total_area = 0;
        for (const auto& bin : instance.bins_) {
            bin_stock_qtys.push_back(bin.stock);
            total_stock += bin.stock;
            total_area += bin.container.area() * bin.stock;
        }
        //reserve the capacity for sorted_layout_keys
        std::size_t cap = static_cast<std::size_t>(std::ceil(instance.item_area() * total_stock / total_area));
        sorted_layout_keys.reserve(cap);
        //hole_pool.reserve(16);cap
    }

    void deregister_layout(LayKey key)
    {
        auto layout = layouts.get(key);
        assert(layout && "layout key not present");

        close_bin(layout->container.id);
        layout->placed_items.for_each_value([&](const PlacedItem& pi) {
            deregister_included_item(pi.item_id);
            });

        layouts.remove(key);
    }

    /// Removes a layout from the problem. The bin used by the layout will be closed and all items placed inside it will be deregistered.
    void remove_layout(LayKey key)
    {
        deregister_layout(key);
    }

    bool compare_layouts(LayKey a, LayKey b) const {
        const auto* layout_a = layouts.get(a);
        const auto* layout_b = layouts.get(b);
        // Example: Sort by remaining area (Ascending for Best-Fit) or density (Descending)
        return layout_a->container.area() - layout_a->used_area < 
            layout_b->container.area() - layout_b->used_area;
    }

    /// Places an item according to the provided [`BPPlacement`] in the problem.
    std::pair<LayKey, PItemKey> place_item(const BPPlacement& placement)
    {
        LayKey lkey;

        if (placement.layout_id.type == BPLayoutType::Open) {
            lkey = placement.layout_id.lkey;
        }
        else {
            const auto& bin = instance.bins_[placement.layout_id.bin_id];
            lkey = register_layout(Layout(bin.container));
        }
        auto layout = layouts.get(lkey);
        const auto& item = instance.item(placement.item_id);
        PlacedItem pi(item, placement.d_transf);
        PItemKey pik = layout->place_item(pi, instance.min_item_area);
        std::vector<SPolygon>& holes = pi.shape.holes;
        //register holes
        if (!holes.empty()) {
            std::size_t n_holes = holes.size();
            std::size_t old_size = hole_pool.size();
            hole_pool.reserve(old_size + n_holes);
            auto hole_cmp = [](const HoleEntry& a, const HoleEntry& b) {
                return a.rem_area > b.rem_area; };
            if (n_holes == 1) {
                auto it = std::lower_bound(hole_pool.begin(), hole_pool.end(), holes[0],
                    [](const HoleEntry& a, const SPolygon& b) {
                        return a.rem_area > b.area; });
                hole_pool.insert(it, { lkey, pik, 0, holes[0].area, holes[0].diameter });
            }
            else if (old_size < 50) {
                for (size_t i = 0; i < n_holes; ++i) {
                    hole_pool.emplace_back(lkey, pik, i, holes[i].area, holes[i].diameter);
                }
                std::sort(hole_pool.begin(), hole_pool.end(), hole_cmp);
            }
            else {
                for (size_t i = 0; i < n_holes; ++i) {
                    hole_pool.emplace_back(lkey, pik, i, holes[i].area, holes[i].diameter);
                }
                auto middle = hole_pool.begin() + old_size;
                std::sort(middle, hole_pool.end(), hole_cmp);
                std::inplace_merge(hole_pool.begin(), middle, hole_pool.end(), hole_cmp);
            }
        }

        register_included_item(placement.item_id);
        return { lkey, pik };
    }

    void place_item_holes(Layout* layout, LayKey& lkey, PItemKey& pk)
    {
        std::vector<SPolygon>& holes = layout->placed_items.get(pk)->shape.holes;
        //register holes
        if (!holes.empty()) {
            std::size_t n_holes = holes.size();
            hole_pool.reserve(hole_pool.size() + n_holes);
            for (size_t i = 0; i < n_holes; ++i) {
                hole_pool.emplace_back(lkey, pk, i, holes[i].area, holes[i].diameter);
            }
        }
        std::sort(hole_pool.begin(), hole_pool.end(), [](const HoleEntry& a, const HoleEntry& b) {
            return a.rem_area > b.rem_area; });
    }
    
    std::pair<LayKey, PItemKey> place_item_sort(const BPPlacement& placement)
    {
        LayKey lkey;
        bool is_new_layout = false;

        if (placement.layout_id.type == BPLayoutType::Open) {
            lkey = placement.layout_id.lkey;
        }
        else {
            const auto& bin = instance.bins_[placement.layout_id.bin_id];
            lkey = register_layout(Layout(bin.container));
            is_new_layout = true;
        }

        auto layout = layouts.get(lkey);
        const auto& item = instance.item(placement.item_id);

        PlacedItem pi(item, placement.d_transf);
        PItemKey pik = layout->place_item(pi, instance.min_item_area);
        std::vector<SPolygon>& holes = pi.shape.holes;
        //register holes
        if (!holes.empty()) {
            std::size_t n_holes = holes.size();
            std::size_t old_size = hole_pool.size();
            hole_pool.reserve(old_size + n_holes);
            auto hole_cmp = [](const HoleEntry& a, const HoleEntry& b) {
                return a.rem_area > b.rem_area; };
            if (n_holes == 1) {
                auto it = std::lower_bound(hole_pool.begin(), hole_pool.end(), holes[0],
                    [](const HoleEntry& a, const SPolygon& b) {
                        return a.rem_area > b.area; });
                hole_pool.insert(it, { lkey, pik, 0, holes[0].area, holes[0].diameter });
            }
            else if (old_size < 50) {
                for (size_t i = 0; i < n_holes; ++i) {
                    hole_pool.emplace_back(lkey, pik, i, holes[i].area, holes[i].diameter);
                }
                std::sort(hole_pool.begin(), hole_pool.end(), hole_cmp);
            }
            else {
                for (size_t i = 0; i < n_holes; ++i) {
                    hole_pool.emplace_back(lkey, pik, i, holes[i].area, holes[i].diameter);
                }
                auto middle = hole_pool.begin() + old_size;
                std::sort(middle, hole_pool.end(), hole_cmp);
                std::inplace_merge(hole_pool.begin(), middle, hole_pool.end(), hole_cmp);
            }
        }
        register_included_item(placement.item_id);

        // 3. Efficiently maintain the sorted list
        if (is_new_layout) {
            // For a new layout, find its correct spot in O(N)
            auto it = std::lower_bound(sorted_layout_keys.begin(), sorted_layout_keys.end(), lkey,
                [this](LayKey a, LayKey b) { return compare_layouts(a, b); });
            sorted_layout_keys.insert(it, lkey);
        }
        else {
            // For an existing layout, its "score" changed. 
            // Since only one element is out of order, std::sort is extremely fast
            std::sort(sorted_layout_keys.begin(), sorted_layout_keys.end(),
                [this](LayKey a, LayKey b) { return compare_layouts(a, b); });
        }
        return { lkey, pik };
    }

    void update_min_item_area() {
        const auto& slots = layouts.raw_slots();
        float min_area = std::numeric_limits<float>::max();
        for (std::size_t i = 0; i < slots.size(); ++i) {
            const auto& slot = slots[i];
            if (!slot.value) continue;
            const Layout& layout = *slot.value;
            layout.placed_items.for_each_value([&](const PlacedItem& pi) {
                if (!pi.is_nested) {
                    min_area = std::min(min_area, pi.shape.area);
                }
                });
        }
        instance.min_item_area = min_area;
            //auto min_it = std::min_element(placed_items.begin(), placed_items.end(),
            //    [](const Item& a, const Item& b) {
            //        return a.area() < b.area();
            //    });

            //return min_it->area();
    }

    //BPPlacement remove_item(LayKey lkey, PItemKey pik)
    void remove_item(LayKey lkey, PItemKey pik)
    {
        auto layout = layouts.get(lkey);
        auto pi = layout->remove_item(pik);
        //deregister holes
        if (!pi.shape.holes.empty())
            std::erase_if(hole_pool, [lkey, pik](HoleEntry& x) {return x.l_key == lkey && x.parent_key == pik; });
        deregister_included_item(pi.item_id);

        if (layout->is_empty()) {
            size_t bin_id = layout->container.id;
            //deregister_layout(lkey);
            close_bin(bin_id);
            layouts.remove(lkey);
            return;
            //return BPPlacement::fromPlacedItem(
            //    BPLayoutType::closed(bin_id),
            //    pi
            //);
        }
        return;
        //return BPPlacement::fromPlacedItem(
        //    BPLayoutType::open(lkey),
        //    pi
        //);
    }

    // Creates a snapshot of the current state of the problem as a [`BPSolution`].
    BPSolution save() const
    {
        SecondaryMap<LayKey, LayoutSnapshot> layout_snapshots;
        layouts.for_each(
            [&](const LayKey& k, const Layout& l)
            {
                layout_snapshots.insert(k, l.save());
            });
        //assert(problem_matches_solution(*this, solution));

        return BPSolution{ std::move(layout_snapshots), std::chrono::steady_clock::now() };
    }

    // Restores the state of the problem to the given [`BPSolution`].
    /// Returns `true` if any of the layout keys changed (i.e., layouts were added or removed).
    bool restore(const BPSolution& solution)
    {
        bool layout_keys_changed = false;

        std::vector<LayKey> layouts_to_remove;
        //Check which layouts from the problem are also present in the solution.
        //If a layout is present we might be able to do a (partial) restore instead of fully rebuilding everything.
        layouts.for_each([&](LayKey lkey, Layout& layout) {
            auto it = solution.layout_snapshots.get(lkey);

            if (it) {
                const auto& ls = *it;

                if (layout.container.id == ls.container.id)
                    layout.restore(ls);
                else
                    layouts_to_remove.push_back(lkey);
            }
            else {
                layouts_to_remove.push_back(lkey);
            }
            }); 
        //Remove all layouts that were not present in the solution (or have a different bin)
        for (auto& k : layouts_to_remove) {
            layout_keys_changed = true;
            layouts.remove(k);
        }
        //Create new layouts for all keys present in solution but not in problem
        solution.layout_snapshots.for_each([&](LayKey lkey, const LayoutSnapshot& ls) {
            if (!layouts.get(lkey)) {
                layouts.emplace(lkey, Layout::from_snapshot(ls));
                layout_keys_changed = true;
            }
            });
        //Restore the item demands and bin stocks
        for (size_t i = 0; i < item_demand_qtys.size(); ++i)
            item_demand_qtys[i] = instance.item_qty(i);

        for (size_t i = 0; i < bin_stock_qtys.size(); ++i)
            bin_stock_qtys[i] = instance.bin_qty(i);

        layouts.for_each([&](LayKey k, const Layout& layout) {
            bin_stock_qtys[layout.container.id]--;

            layout.placed_items.for_each_value([&](const PlacedItem& pi) {
                item_demand_qtys[pi.item_id]--;
                });
            });

        //assert(problem_matches_solution(*this, solution));

        return layout_keys_changed;
    }

    float density() const
    {
        float total_bin_area = 0;
        float total_item_area = 0;

        layouts.for_each([&](LayKey, const Layout& l) {
            total_bin_area += l.container.area();
            total_item_area += l.placed_item_area(instance);
            });

        return total_item_area / total_bin_area;
    }

    std::vector<size_t> item_placed_qtys() const
    {
        std::vector<size_t> result;
        result.reserve(item_demand_qtys.size());

        for (size_t i = 0; i < item_demand_qtys.size(); ++i)
            result.push_back(instance.item_qty(i) - item_demand_qtys[i]);

        return result;
    }

    size_t item_placed_qty(size_t id) const
    {
        return instance.item_qty(id) - item_demand_qtys[id];
    }

    size_t bin_used_qty(size_t id) const
    {
        return instance.bin_qty(id) - bin_stock_qtys[id];
    }

    std::vector<size_t> bin_used_qtys() const
    {
        std::vector<size_t> result;
        result.reserve(bin_stock_qtys.size());

        for (size_t i = 0; i < bin_stock_qtys.size(); ++i)
            result.push_back(instance.bin_qty(i) - bin_stock_qtys[i]);

        return result;
    }

    uint64_t bin_cost() const
    {
        uint64_t cost = 0;

        for (size_t i = 0; i < bin_stock_qtys.size(); ++i) {
            std::size_t used = instance.bin_qty(i) - bin_stock_qtys[i];
            cost += instance.bins_[i].cost * used;
        }
        return cost;
    }


    LayKey register_layout(Layout layout)
    {
        open_bin(layout.container.id);
        layout.placed_items.for_each_value([&](const PlacedItem& pi) {
            register_included_item(pi.item_id);
            });

        LayKey key = layouts.insert(std::move(layout));

        return key;
    }
private:
    void register_included_item(size_t item_id)
    {
        item_demand_qtys[item_id]--;
    }

    void deregister_included_item(size_t item_id)
    {
        item_demand_qtys[item_id]++;
    }

    void open_bin(size_t bin_id)
    {
        bin_stock_qtys[bin_id]--;
    }

    void close_bin(size_t bin_id)
    {
        bin_stock_qtys[bin_id]++;
    }

    size_t n_placed_items() const {
        size_t sum = 0;
        layouts.for_each_value([&](const Layout& l)
            {
                sum += l.placed_items.size();
            });
        return sum;
    }
};