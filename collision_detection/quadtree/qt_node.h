#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <optional>

#include "quadtree/hazard.h"
#include "quadtree/filter.h"
#include "quadtree/qt_hazard.h"
#include "quadtree/qt_hazard_vec.h"
#include "quadtree/qt_traits.h"
#include "geometry/primitives.h"

class QTNode {
public:
    // Tree level (0 = leaf)
    std::uint8_t level;

    // Node bounding box
    Rect bbox;

    // Children (quadrants), if expanded
    //std::optional<std::array<QTNode, 4>> children;//incomplete type
    std::unique_ptr<std::array<QTNode, 4>> children;

    // Hazards present in this node
    QTHazardVec hazards;

    // Collision-detection threshold
    std::uint8_t cd_threshold;

    // --------------------------------------------------
    // Construction
    // --------------------------------------------------

    QTNode(std::uint8_t lvl, const Rect& box, std::uint8_t threshold)
        : level(lvl),
        bbox(box),
        children(nullptr),
        hazards(),
        cd_threshold(threshold) {
    }

    // --------------------------------------------------
    // Hazard registration
    // --------------------------------------------------

    void register_hazard(
        const QTHazard& new_qt_haz,
        const HazardMap& haz_map
    ) {
        auto constrict_and_register_to_children =
            [&](const QTHazard& qt_hazard, std::array<QTNode, 4>& kids) {
            std::array<Rect*, 4> child_bboxes = { &kids[0].bbox, &kids[1].bbox, &kids[2].bbox, &kids[3].bbox };

            auto child_hazards = qt_hazard.constrict(child_bboxes, haz_map);

            for (std::size_t i = 0; i < 4; ++i) {
                const auto& ch = child_hazards[i];
                if (!ch.presence.is_none()) {
                    kids[i].register_hazard(ch, haz_map);
                }
            }
            };

        // Expand node if needed
        if (level > 0
            && new_qt_haz.presence.is_partial()
            && !children)
        {
            // Generate a child for every quadrant
            auto quads = bbox.quadrants();
            std::uint8_t next_level = static_cast<std::uint8_t>(level - 1);

            children = std::make_unique<std::array<QTNode, 4>>(
                std::array<QTNode, 4>{
                QTNode(next_level, *quads[0], cd_threshold),
                    QTNode(next_level, *quads[1], cd_threshold),
                    QTNode(next_level, *quads[2], cd_threshold),
                    QTNode(next_level, *quads[3], cd_threshold)
            }
            );

            // Register existing hazards into children
            for (const auto& hz : hazards) {
                constrict_and_register_to_children(hz, *children);
            }
        }

        // Register new hazard into children
        if (children) {
            constrict_and_register_to_children(new_qt_haz, *children);
        }

        hazards.add(new_qt_haz);
    }

    // --------------------------------------------------
    // Hazard deregistration
    // --------------------------------------------------

    void deregister_hazard(HazKey hkey) {
        if (!hazards.remove(hkey)) {
            return;
        }

        if (hazards.no_partial_hazards()) {
            children.reset();
        }
        else if (children) {
            for (auto& child : *children) {
                child.deregister_hazard(hkey);
            }
        }
    }

    // --------------------------------------------------
    // Binary collision query
    // Used to detect collisions in a binary fashion: either there is a collision or there isn't.
    /// Returns `None` if no collision between the entity and any hazard is detected,
    /// otherwise the first encountered hazard that collides with the entity is returned.

    template <typename Entity>
    const HazardEntity* collides(
        const Entity& entity,
        const HazardFilter& filter
    ) const {
        const QTHazard* strongest = hazards.strongest(filter);
        if (!strongest) {
            return nullptr;
        }

        switch (strongest->presence.kind()) {
        case QTHazPresence::Type::None:
            return nullptr;

        case QTHazPresence::Type::Entire:
            return &strongest->entity;

        case QTHazPresence::Type::Partial:
            break;
        }

        // Partial hazard
        if (children) {
            std::array<const Rect*, 4> quad_boxes = { 
                &(*children)[0].bbox,&(*children)[1].bbox,&(*children)[2].bbox,&(*children)[3].bbox };

            auto colliding =
                collides_with_quadrants(entity, bbox, quad_boxes);

            for (std::size_t i = 0; i < 4; ++i) {
                if (colliding[i]) {
                    if (const HazardEntity* h =
                        (*children)[i].collides(entity, filter)) {
                        return h;
                    }
                }
            }
            return nullptr;
        }

        // Leaf node: check partial hazards directly
        for (const auto& hz : hazards) {
            if (filter.is_irrelevant(hz.hkey)) {
                continue;
            }

            if (hz.presence.is_partial()) {
                if (hz.presence.partial().collides_with(entity)) {
                    return &hz.entity;
                }
            }
        }

        return nullptr;
    }

    // --------------------------------------------------
    // Collision collection
    // Gathers all hazards that collide with the entity and reports them to the `collector`.
    /// All hazards already present in the `collector` are ignored.

    template <typename Entity>
    void collect_collisions(
        const Entity& entity,
        HazardCollector& collector
    ) const {
        bool perform_cd_now =
            hazards.get_n_active_edges() <= static_cast<std::size_t>(cd_threshold);

        if (!perform_cd_now && children) {
            // Collect collisions from all children that collide with the entity
            std::array<const Rect*, 4> quad_boxes = {
                &(*children)[0].bbox,&(*children)[1].bbox,&(*children)[2].bbox,&(*children)[3].bbox };

            auto colliding =
                collides_with_quadrants(entity, bbox, quad_boxes);

            for (std::size_t i = 0; i < 4; ++i) {
                if (colliding[i]) {
                    (*children)[i].collect_collisions(entity, collector);
                }
            }
            return;
        }

        // Perform collision detection now
        for (const auto& hz : hazards) {
            if (collector.contains_key(hz.hkey)) {
                continue;
            }

            switch (hz.presence.kind()) {
            case QTHazPresence::Type::None:
                break;

            case QTHazPresence::Type::Entire:
                collector.insert(hz.hkey, hz.entity);
                break;

            case QTHazPresence::Type::Partial:
                if (hz.presence.partial().collides_with(entity)) {
                    collector.insert(hz.hkey, hz.entity);
                }
                break;
            }
        }
    }
};