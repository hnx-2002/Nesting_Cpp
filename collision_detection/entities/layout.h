#pragma once
//#include <memory>
//#include <unordered_map>
#include <vector>
#include <stdexcept>
#include <cassert>
#include <memory>

#include "quadtree/hazard.h"
#include "quadtree/cd_engine.h"
#include "entities/container.h"
#include "entities/item.h"
#include "entities/placed_item.h"
#include "entities/instance.h"
#include "geometry/simple_polygon.h"

class DTransformation;

/// Immutable and compact representation of a [`Layout`].
/// Can be used to restore a [`Layout`] back to a previous state.
class LayoutSnapshot {
public:
    /// A copy of the container used in the layout
    Container container;//std::shared_ptr<Container> container;

    /// A copy of the placed items in the layout
    //std::unordered_map<PItemKey, PlacedItem> placed_items;
    SlotMap<PItemKey, PlacedItem> placed_items;

    /// Snapshot of the collision detection engine
    CDESnapshot cde_snapshot;

    float used_area;

public:
    /// Equivalent to `Layout::density`
    float density() const {
        return used_area / container.area();
    }

    /// Equivalent to `Layout::placed_item_area`//?? used?
    float placed_item_area(const Instance& instance) const {
        float sum = 0.0f;
        for (std::size_t i = 0; i < placed_items.slot_count(); ++i) {
            const PlacedItem* pi = placed_items.get_by_index(i);
            if (!pi) continue;
            const Item& item = instance.item(pi->item_id);
            sum += item.area();
        }
        return sum;
    }
};
using LayKey = SlotKey<LayoutTag>;

// A [`Layout`] is a dynamic representation of items that have been placed in a container at specific positions.
// Items can be placed and removed. The container can be swapped. 
// Snapshots can be taken and restored to.
// Each layout maintains a [`CDEngine`], which can be used to check for collisions before placing items.

class Layout {
public:
    /// The container used for this layout
    Container container;

    /// All the items that have been placed in this layout, indexed by a unique key
    //std::unordered_map<PItemKey, PlacedItem> placed_items;
    SlotMap<PItemKey, PlacedItem> placed_items;

    float used_area = 0;

private:
    /// The collision detection engine for this layout
    std::unique_ptr<CDEngine> cde;

    //std::size_t next_key = 0;

public:
    Layout(Container container_)
        : container(std::move(container_)), cde(container.base_cde->clone()) {
    }

    static Layout from_snapshot(const LayoutSnapshot& snapshot) {
        Layout layout(snapshot.container);
        layout.restore(snapshot);
        return layout;
    }

    /// Replaces the current container with a new one, 
    //rebuilding the collision detection engine accordingly.
    void swap_container(Container new_container) {
        auto cde_snapshot = cde->save();

        // rebuild the CDE
        container = new_container;
        //cde = std::make_unique<CDEngine>(*container.base_cde);
        cde = container.base_cde->clone();

        for (const auto& hazard : cde_snapshot.dynamic_hazards) {
            // re-register all dynamic hazards from the previous CDE snapshot
            cde->register_hazard(hazard);
        }
    }

    /// Saves the current state of the layout to be potentially restored later
    LayoutSnapshot save() const {
        return LayoutSnapshot{
            container,
            placed_items,
            cde->save(),
            used_area
        };
    }

    /// Restores the layout to a previous state using a snapshot
    void restore(const LayoutSnapshot& snapshot) {
        assert(container.id == snapshot.container.id);

        placed_items = snapshot.placed_items;
        cde->restore(snapshot.cde_snapshot);
        used_area = snapshot.used_area;

        /*assert(assertions::layout_qt_matches_fresh_qt(*this));
        assert(assertions::snapshot_matches_layout(*this, snapshot));*/
    }

    // Only changes the transformation of one item
    void change_item(PItemKey pk, DTransformation d_transf) {
        PlacedItem* pi = placed_items.get(pk);
        // Update the collision detection engine
        cde->deregister_hazard_by_entity(HazardEntity::from(pk, pi));
        auto old_parent_transf = pi->d_transf;
        pi->d_transf = d_transf;
        DTransformation inverse_d(0.0f, -old_parent_transf.translation_x, -old_parent_transf.translation_y);
        Transformation inverse_t(1.0f, 0.0f, -old_parent_transf.translation_x, -old_parent_transf.translation_y);
        Transformation delta_t = DTransformation(d_transf.rotation - old_parent_transf.rotation, d_transf.translation_x, d_transf.translation_y).compose();
        pi->shape.transform(inverse_t).transform(delta_t);
        Hazard hazard(HazardEntity::from(pk, pi), pi->shape, true);
        cde->register_hazard(hazard);
        // transform all items inside the holes
        for (auto child : pi->nested_children) {
            PlacedItem* pi_child = placed_items.get(child);
            cde->deregister_hazard_by_entity(HazardEntity::from(child, pi_child));
            DTransformation delta_child = pi_child->d_transf + inverse_d;
            pi_child->d_transf = DTransformation::decompose(delta_child.compose().transform(delta_t));
            pi_child->shape.transform(inverse_t).transform(delta_t);
            Hazard hazard(HazardEntity::from(child, pi_child), pi_child->shape, true);
            cde->register_hazard(hazard);
        }
    }

    /// Places an item in the layout at a specific position by applying a transformation.
    PItemKey place_item(PlacedItem& pi, float min_item_area) {
        //PItemKey pk{ next_key++ };  // Creating a new key
        //auto [it, inserted] = emplace
        
        PItemKey pk = placed_items.insert(pi);
        /*if (!inserted) {
            throw std::runtime_error("Failed to insert placed item");
        }*/
        //PlacedItem& pi = it->second;
        std::vector<SPolygon>& holes = pi.shape.holes;
        // Remove holes that are smaller than min_item_area
        holes.erase(
            std::remove_if(holes.begin(), holes.end(),
                [min_item_area](const SPolygon& h) {
                    return h.area < min_item_area;
                }),
            holes.end()
        );
        // Now pi.shape only contains the large holes
        Hazard hazard(HazardEntity::from(pk, pi), pi.shape, true);
        cde->register_hazard(hazard);

        used_area += pi.shape.area;
        
        //assert(assertions::layout_qt_matches_fresh_qt(*this));

        return pk;
    }

    PItemKey place_item_holes(const Item& item, const DTransformation& d_transformation, 
        float min_item_area, PItemKey parent_key) {
        PlacedItem pi(item, d_transformation);
        PItemKey pk = placed_items.insert(pi);
        pi.is_nested = true;
        pi.parent_key = parent_key;
        used_area += pi.shape.area;
        //register holes
        std::vector<SPolygon>& holes = pi.shape.holes;
        // Remove holes that are smaller than min_item_area
        holes.erase(
            std::remove_if(holes.begin(), holes.end(),
                [min_item_area](const SPolygon& h) {
                    return h.area < min_item_area;
                }),
            holes.end()
        );
        // Now pi.shape only contains the large holes
        Hazard hazard(HazardEntity::from(pk, pi), pi.shape, true);
        cde->register_hazard(hazard);
        return pk;
    }

    /// Removes an item from the layout by its unique key and returns the removed `PlacedItem`.
    PlacedItem remove_item(PItemKey pk) {
        /*auto it = placed_items.find(pk);
        if (it == placed_items.end()) {
            throw std::runtime_error("key is not valid anymore");
        }
        PlacedItem pi = it->second;
        placed_items.erase(it);*/
        PlacedItem pi = placed_items.remove(pk);

        // Update the collision detection engine
        cde->deregister_hazard_by_entity(HazardEntity::from(pk, pi));
        used_area -= pi.shape.area;
        //assert(assertions::layout_qt_matches_fresh_qt(*this));

        return pi;
    }

    /// True if no items are placed
    bool is_empty() const {
        return placed_items.is_empty();
    }

    /// The current density of the layout, calculated as the ratio of the placed items area to the container area.
    float density() const {
        return used_area / container.area();
    }

    /// The sum of the areas of the placed items.//?? used?
    float placed_item_area(const Instance& instance) const {
        float sum = 0.0f;
        placed_items.for_each_value([&](const PlacedItem& pi) {
            const Item& item = instance.item(pi.item_id);
            sum += item.area();
            });
        return sum;
    }

    /// Returns the collision detection engine for this layout 
    const CDEngine& get_cde() const {
        return *cde;
    }

    /// Returns true if all the items are placed without colliding
    bool is_feasible() const {
        const auto& slots = placed_items.raw_slots();
        for (std::size_t i = 0; i < slots.size(); ++i)
        {
            const auto& slot = slots[i];

            if (!slot.value)
                continue;

            PItemKey pk{ static_cast<uint32_t>(i), slot.generation };
            const PlacedItem& pi = *slot.value;
            auto hkey = cde->haz_key_from_pi_key(pk);
            if (!hkey || cde->detect_poly_collision(pi.shape,
                HazKeySelfFilter(*hkey)))
                return false;
        }
        return true;
    }
};

