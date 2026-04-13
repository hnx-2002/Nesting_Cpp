#pragma once

#include <vector>
#include <optional>
#include <algorithm>
#include <stdexcept>

#include "quadtree/hazard.h"
#include "quadtree/filter.h"

#include "quadtree/qt_node.h"
#include "quadtree/qt_hazard.h"

#include "geometry/transformation.h"
#include "geometry/surrogate/sp_surrogate.h"
#include "geometry/geo_enums.h"
#include "geometry/primitives.h"
#include "geometry/simple_polygon.h"
#include "geometry/polygon_holes.h"

#include "entities/placed_item.h"
//#include "util/assertions.h"///

// Configuration of the Collision Detection Engine
struct CDEConfig {
    //Maximum depth of the quadtree
    std::uint8_t quadtree_depth = 0;
    // Stop traversing the quadtree and perform collision collection immediately 
    // when the total number of edges in a node falls below this number
    std::uint8_t cd_threshold = 0;
    //Configuration of the surrogate generation for items
    SPSurrogateConfig item_surrogate_config;
};

// Snapshot of the engine state
struct CDESnapshot {
    std::vector<Hazard> dynamic_hazards;
};

class CDEngine {
public:
    QTNode quadtree;
    HazardMap hazards_map;
    CDEConfig config;

private:
    HazKey hkey_exterior;

public:
    CDEngine(Rect bbox,
        const std::vector<Hazard>& static_hazards,
        const CDEConfig& config) : quadtree(QTNode(config.quadtree_depth, bbox, config.cd_threshold)),
        hazards_map(),
        config(config)
    {
        bool found_exterior = false;
        for (const Hazard& haz : static_hazards) {
            HazKey hkey = hazards_map.insert(haz);
            QTHazard qt_haz =
                QTHazard::from_root(quadtree.bbox, haz, hkey);
            quadtree.register_hazard(qt_haz, hazards_map);
            if (haz.entity.scope() == GeoPosition::Exterior) {
                hkey_exterior = hkey;
                found_exterior = true;
            }
        }

        if (!found_exterior) {
            throw std::runtime_error("No exterior hazard registered in the CDE");
        }
    }

    std::unique_ptr<CDEngine> clone() const
    {
        std::vector<Hazard> static_hazards;
        static_hazards.reserve(hazards_map.size());
        hazards_map.for_each_value([&](const Hazard& haz) {
            static_hazards.push_back(haz);
            });
        return std::make_unique<CDEngine>(quadtree.bbox, static_hazards, config);
    }

    void register_hazard(const Hazard& hazard) {
#ifndef NDEBUG
        bool duplicate = false;

        const auto& slots = hazards_map.raw_slots();
        for (std::size_t i = 0; i < slots.size(); ++i)
        {
            const auto& slot = slots[i];

            if (!slot.value)
                continue;

            const Hazard& haz = *slot.value;
            if (haz.entity.matches(hazard.entity))
                throw std::runtime_error(
                    "Hazard with identical entity already registered");
        }
#endif
        HazKey hkey = hazards_map.insert(hazard);
        
        QTHazard qt_haz =
            QTHazard::from_root(bbox(), hazard, hkey);

        quadtree.register_hazard(qt_haz, hazards_map);
//#ifdef DEBUG
//        assert(assertions::qt_contains_no_dangling_hazards(*this));
//#endif
    }

    Hazard deregister_hazard_by_entity(HazardEntity entity) {
        std::optional<HazKey> found;

        const auto& slots = hazards_map.raw_slots();
        for (std::size_t i = 0; i < slots.size(); ++i)
        {
            const auto& slot = slots[i];

            if (!slot.value)
                continue;
            const Hazard& haz = *slot.value;
            if (haz.entity.matches(entity)) {
                found = HazKey{ i, slot.generation };
                break;
            }
        }

        if (!found) {
            throw std::runtime_error("Hazard not registered");
        }

        quadtree.deregister_hazard(*found);
        return hazards_map.remove(*found);
//#ifdef DEBUG
//        assert(assertions::qt_contains_no_dangling_hazards(*this));
//#endif
    }

    Hazard deregister_hazard_by_key(HazKey key) {
        Hazard removed = hazards_map.remove(key);
        quadtree.deregister_hazard(key);
//#ifdef DEBUG
//        assert(assertions::qt_contains_no_dangling_hazards(*this));
//#endif
        return removed;
    }

    CDESnapshot save() const {
        CDESnapshot snap;
        hazards_map.for_each_value([&](const Hazard& haz) {
            if (haz.dynamic)
            {
                snap.dynamic_hazards.push_back(haz);
            }
            });
        return snap;
    }

    void restore(const CDESnapshot& snapshot) {
        //Restore the quadtree, by doing a 'diff' between the current state and the snapshot
        //Only dynamic hazards are considered
        struct RemovalEntry {
            HazKey key;
            HazardEntity entity;
        };
        //Determine which dynamic hazards need to be removed and which need to be added
        std::vector<RemovalEntry> to_remove;
        //std::vector <HazKey> to_remove;
        std::vector<Hazard> to_add;

        hazards_map.for_each([&](HazKey key, const Hazard& haz) {
            if (haz.dynamic)
            {
                bool present = std::any_of(
                    snapshot.dynamic_hazards.begin(),
                    snapshot.dynamic_hazards.end(),
                    [&](const Hazard& h) { return h.entity.matches(haz.entity); });

                if (!present) {
                    to_remove.push_back(RemovalEntry(key, haz.entity));
                }
            }
            });

        for (const Hazard& h : snapshot.dynamic_hazards) {
            auto it = std::find_if(
                to_remove.begin(),
                to_remove.end(),
                [&](const auto& r) { return r.entity.matches(h.entity); }
            );
            if (it != to_remove.end()) {
                to_remove.erase(it);
            }
            else {
                to_add.push_back(h);
            }
        }
        //Remove all hazards currently in the CDE but not in the snapshot
        for (RemovalEntry& k : to_remove) {
            deregister_hazard_by_key(k.key);
        }
        //Add all hazards in the snapshot but not currently in the CDE
        for (const Hazard& h : to_add) {
            register_hazard(h);
        }
#ifndef NDEBUG
        size_t dynamic_count = 0;

        hazards_map.for_each_value([&](const Hazard& haz) {
            if (haz.dynamic)
                dynamic_count++;
            });

        assert(dynamic_count == snapshot.dynamic_hazards.size());
#endif
    }

    /// Returns all hazards in the CDE
    std::vector<const Hazard*> hazards() const {
        std::vector<const Hazard*> out;
        std::vector<HazardMap::Slot> slots = hazards_map.raw_slots();
        out.reserve(slots.size());

        for (const auto& s : slots) {
            if (s.value)
                out.push_back(&*s.value);
        }

        return out;
    }

    // Checks whether a simple polygon collides with any of the (relevant) hazards
    /// # Arguments
    /// * `shape` - The shape (already transformed) to be checked for collisions
    /// * `filter` - Hazard filter to be applied
    bool detect_poly_collision(const SPolygon& shape,
        const HazardFilter& filter) const {
        if (bbox().relation_to(shape.bbox) != GeoRelation::Surrounding) {
            //The CDE does not capture the entire shape, so we can immediately return true
            return true;
        }
        //Instead of each time starting from the quadtree root, we can use the virtual root 
        // (lowest level node which fully surrounds the shape)
        const QTNode& vroot = get_virtual_root(shape.bbox);
        // Check for edge intersections with the shape
        const std::size_t n = shape.n_vertices();
        for (std::size_t i = 0; i < n; ++i) {
            std::size_t j = (i + 1 == n) ? 0 : i + 1;
            if (vroot.collides(Edge{ shape.vertices[i], shape.vertices[j] }, filter) != nullptr) {
                return true;
            }
        }

        // Check for containment of the shape in any of the hazards
        for (const QTHazard& hz : vroot.hazards) {
            if (hz.presence.is_partial()) {
                if (!filter.is_irrelevant(hz.hkey)) {
                    const Hazard& h = *hazards_map.get(hz.hkey);
                    if (detect_containment_collision(
                        shape, h.shape, hz.entity)) {
                        return true;
                    }
                }
            }
        }
        return false;
    }

    bool detect_poly_collision(const PolygonWithHoles& shape,
        const HazardFilter& filter) const {
        if (bbox().relation_to(shape.bbox) != GeoRelation::Surrounding) {
            //The CDE does not capture the entire shape, so we can immediately return true
            return true;
        }
        //Instead of each time starting from the quadtree root, we can use the virtual root 
        // (lowest level node which fully surrounds the shape)
        const QTNode& vroot = get_virtual_root(shape.bbox);
        // Check for edge intersections with the shape
        const std::size_t n = shape.n_vertices();
        const std::size_t n_outer = shape.outer.n_vertices();
        for (std::size_t i = 0; i < n_outer; ++i) {
            std::size_t j = (i + 1 == n_outer) ? 0 : i + 1;
            if (vroot.collides(Edge{ shape.outer.vertices[i], shape.outer.vertices[j] }, filter) != nullptr) {
                return true;
            }
        }
        for (const auto& h : shape.holes) {
            const std::size_t n_hole = h.n_vertices();
            for (std::size_t i = 0; i < n_hole; ++i) {
                std::size_t j = (i + 1 == n_hole) ? 0 : i + 1;
                if (vroot.collides(Edge{ h.vertices[i], h.vertices[j] }, filter) != nullptr) {
                    return true;
                }
            }
        }

        // Check for containment of the shape in any of the hazards
        for (const QTHazard& hz : vroot.hazards) {
            if (hz.presence.is_partial()) {
                if (!filter.is_irrelevant(hz.hkey)) {
                    const Hazard& h = *hazards_map.get(hz.hkey);
                    if (detect_containment_collision(
                        shape, h.shape, hz.entity)) {
                        return true;
                    }
                }
            }
        }
        return false;
    }

    // Checks whether a surrogate collides with any of the (relevant) hazards.
    /// # Arguments
    /// * `base_surrogate` - The (untransformed) surrogate to be checked for collisions
    /// * `transform` - The transformation to be applied to the surrogate (on the fly)
    /// * `filter` - Hazard filter to be applied
    bool detect_surrogate_collision(const SPSurrogate& base_surrogate,
        const Transformation& transform,
        const HazardFilter& filter) const {
        for (const Circle& pole : base_surrogate.poles) {
            if (quadtree.collides(pole.transform_clone(transform), filter)) {
                return true;
            }
        }

        for (const Edge& pier : base_surrogate.piers) {
            if (quadtree.collides(pier.transform_clone(transform), filter)) {
                return true;
            }
        }

        return false;
    }

    // Collects all hazards with which the polygon collides and reports them to the collector.
    /// # Arguments
     //* `shape` - The shape to be checked for collisions
    /// * `collector` - The collector to which the hazards are reported
    void collect_poly_collisions(const SPolygon& shape,
        HazardCollector& collector) const {
        if (bbox().relation_to(shape.bbox) != GeoRelation::Surrounding) {
            collector.insert(hkey_exterior, HazardEntity::exterior());
        }

        const QTNode& vroot = get_virtual_root(shape.bbox);
        //Collect all colliding entities due to edge intersection
        const std::size_t n = shape.n_vertices();
        for (std::size_t i = 0; i < n; ++i) {
            std::size_t j = (i + 1 == n) ? 0 : i + 1;
            vroot.collect_collisions(Edge{ shape.vertices[i], shape.vertices[j] }, collector);
        }

        //Check if there are any other collisions due to containment
        for (const QTHazard& hz : vroot.hazards) {
            if (hz.presence.is_partial() &&
                !collector.contains_key(hz.hkey)) {

                const Hazard& h = *hazards_map.get(hz.hkey);
                if (detect_containment_collision(shape, h.shape, hz.entity)) {
                    collector.insert(hz.hkey, hz.entity);
                }
            }
        }
    }

    void collect_poly_collisions(const PolygonWithHoles& shape,
        HazardCollector& collector) const {
        if (bbox().relation_to(shape.bbox) != GeoRelation::Surrounding) {
            collector.insert(hkey_exterior, HazardEntity::exterior());
        }

        const QTNode& vroot = get_virtual_root(shape.bbox);
        //Collect all colliding entities due to edge intersection
        const std::size_t n = shape.n_vertices();
        const std::size_t n_outer = shape.outer.n_vertices();
        for (std::size_t i = 0; i < n_outer; ++i) {
            std::size_t j = (i + 1 == n_outer) ? 0 : i + 1;
            vroot.collect_collisions(Edge{ shape.outer.vertices[i], shape.outer.vertices[j] }, collector);
        }
        for (const auto& h : shape.holes) {
            const std::size_t n_hole = h.n_vertices();
            for (std::size_t i = 0; i < n_hole; ++i) {
                std::size_t j = (i + 1 == n_hole) ? 0 : i + 1;
                vroot.collect_collisions(Edge{ h.vertices[i], h.vertices[j] }, collector);
            }
        }

        //Check if there are any other collisions due to containment
        for (const QTHazard& hz : vroot.hazards) {
            if (hz.presence.is_partial() &&
                !collector.contains_key(hz.hkey)) {

                const Hazard& h = *hazards_map.get(hz.hkey);
                if (detect_containment_collision(shape, h.shape, hz.entity)) {
                    collector.insert(hz.hkey, hz.entity);
                }
            }
        }
    }

    // Collects all hazards with which the surrogate collides and reports them to the collector.
    /// # Arguments
    /// * `base_surrogate` - The (untransformed) surrogate to be checked for collisions
    /// * `transform` - The transformation to be applied to the surrogate (on the fly)
    /// * `collector` - The collector to which the hazards are reported
    void collect_surrogate_collisions(const SPSurrogate& surrogate,
        const Transformation& transform,
        HazardCollector& collector) const {
        for (const Circle& pole : surrogate.poles) {
            quadtree.collect_collisions(pole.transform_clone(transform), collector);
        }

        for (const Edge& pier : surrogate.piers) {
            quadtree.collect_collisions(pier.transform_clone(transform), collector);
        }
    }

    // Check for collision by containment between a shape and a hazard.
    /// This only guarantees to detect collisions caused by full containment of one shape in another.
    /// # Arguments
    /// * `shape` - The shape to be checked for containment
    /// * `haz_shape` - The shape of the respective hazard
    /// * `haz_entity` - The entity inducing the hazard
    /// T: SPolygon or PolygonWithHoles
    template<typename T>
    bool detect_containment_collision(const T& shape,
        const PolygonWithHoles& haz_shape,
        HazardEntity entity) const {
        //Due to possible fp issues, we check if the bboxes are "almost" related
        GeoRelation rel = haz_shape.bbox.almost_relation_to(shape.bbox);

        bool contained = false;
        //If the bounding boxes are contained, we have to check the actual shapes for containment.
        //This can be done by testing whether a single point of the smaller shape is contained in the larger shape.
        if (rel == GeoRelation::Surrounding) {
            contained = haz_shape.collides_with(shape.poi.center);
        }
        else if (rel == GeoRelation::Enclosed) {
            contained = shape.collides_with(haz_shape.poi.center);
        }

        //Depending on the scope of the hazard this results in a collision or not
        if (entity.scope() == GeoPosition::Interior) {
            return contained;
        }
        else {
            return !contained;
        }
    }

    // Returns the lowest `QTNode` that completely surrounds the given bounding box.
    /// Used to initiate collision checks from lower in the quadtree.
    const QTNode& get_virtual_root(const Rect& bbox) const
    {
        const QTNode* node = &quadtree;
        while (node->children) {
            // Keep going down the tree until we cannot find a child that fully surrounds the shape
            auto it = std::find_if(
                node->children->begin(),
                node->children->end(),
                [&](const QTNode& c) {
                    return c.bbox.relation_to(bbox)
                        == GeoRelation::Surrounding;
                });
            if (it == node->children->end()) break;
            node = &(*it);
        }
        return *node;
    }

    Rect bbox() const
    {
        return quadtree.bbox;
    }

    std::optional<HazKey> haz_key_from_pi_key(PItemKey pik) const
    {
        std::optional<HazKey> result;

        const auto& slots = hazards_map.raw_slots();
        for (std::size_t i = 0; i < slots.size(); ++i)
        {
            const auto& slot = slots[i];

            if (!slot.value)
                continue;
            const Hazard& haz = *slot.value;
            if (const auto* placed = haz.entity.get_placed_item())
            {
                if (placed->pk == pik) {
                    result = HazKey{ i, slot.generation };
                    break;
                }     
            }
        }

        return result;
    }
};

