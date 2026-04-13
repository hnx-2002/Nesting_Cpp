#pragma once

#include <array>
#include <optional>
#include <vector>
#include <cassert>

#include "quadtree/hazard.h"              // Hazard, HazardEntity
#include "quadtree/qt_partial_hazard.h"   // QTHazPartial
#include "geometry/primitives.h"
#include "geometry/geo_enums.h"
#include "geometry/polygon_holes.h"

// Forward declaration of hazard map type
// Replace with your actual SlotMap implementation
#include "entities/placed_item.h"
using HazardMap = SlotMap<HazKey, Hazard>;


// ------------------------------
// QTHazPresence
// ------------------------------

class QTHazPresence {
public:
    enum class Type {
        None,
        Partial,
        Entire
    };

    QTHazPresence() : type(Type::None) {}
    static QTHazPresence none() noexcept { return QTHazPresence(Type::None); }
    static QTHazPresence entire() noexcept { return QTHazPresence(Type::Entire); }
    static QTHazPresence partial(QTHazPartial p) {
        QTHazPresence r(Type::Partial);
        r.partial_haz = std::move(p);
        return r;
    }

    Type kind() const { return type; }

    const QTHazPartial& partial() const {
#ifndef NDEBUG
        assert(type == Type::Partial);
#endif
        return *partial_haz;
    }

    QTHazPartial& partial() {
#ifndef NDEBUG
        assert(type == Type::Partial);
#endif
        return *partial_haz;
    }

    bool is_partial() const { return type == Type::Partial; }

    bool is_none() const {return type == Type::None;}

private:
    explicit QTHazPresence(Type t) : type(t) {}

    Type type;
    std::optional<QTHazPartial> partial_haz;
};

class QTHazard {
public:
    Rect qt_bbox;
    HazKey hkey;
    HazardEntity entity;
    QTHazPresence presence;

    // ----------------------------------
    // Factory: from root
    // ----------------------------------
    static QTHazard from_root(
        const Rect& qt_root_bbox,
        const Hazard& haz,
        HazKey hkey
    ) {
        return QTHazard{
            qt_root_bbox,
            hkey,
            haz.entity,
            QTHazPresence::partial(
                QTHazPartial::from_entire_shape(haz.shape)
            )
        };
    }

    /// Returns the resulting QTHazards after constricting to the provided quadrants.
    std::array<QTHazard, 4> constrict(
        const std::array<Rect*, 4>& quadrants,
        const HazardMap& haz_map
    ) const
    {
#ifndef NDEBUG
        // Sanity checks, quadrants should be small enough to be inside qthazard's bbox
        for (const auto& q : quadrants) {
            assert(qt_bbox.relation_to(*q) == GeoRelation::Surrounding);
        }
        //assert!(assertions::quadrants_have_valid_layout(&quadrants));
#endif

        switch (presence.kind()) {
        case QTHazPresence::Type::None:
            assert(false && "QTHazard presence cannot be None");
            std::abort();

        case QTHazPresence::Type::Entire:
            return {// The hazard is entirely present in all quadrants
                *this, *this, *this, *this
            };

        case QTHazPresence::Type::Partial:
            break;
        }
        //If the hazard is partially present, we need to check which type of presence each quadrant has
        const QTHazPartial& partial = presence.partial();
        //const SPolygon& haz_shape = haz_map.at(hkey).shape;
        const Hazard* haz_ptr = haz_map.get(hkey);
        assert(haz_ptr && "Invalid hazard key");
        const PolygonWithHoles& haz_shape = haz_ptr->shape;
        //const PolygonWithHoles& haz_shape = (*haz_map.get(hkey)).shape;

        // ----------------------------------
        // Case 1: hazard fully enclosed in one quadrant
        // ----------------------------------
        for (std::size_t i = 0; i < 4; ++i) {
            if (haz_shape.bbox.relation_to(*quadrants[i]) == GeoRelation::Enclosed) {
                return {
                QTHazard{ *quadrants[0], hkey, entity, (i == 0) ? presence : QTHazPresence::none() },
                QTHazard{ *quadrants[1], hkey, entity, (i == 1) ? presence : QTHazPresence::none() },
                QTHazard{ *quadrants[2], hkey, entity, (i == 2) ? presence : QTHazPresence::none() },
                QTHazard{ *quadrants[3], hkey, entity, (i == 3) ? presence : QTHazPresence::none() }
                };
            }
        }

        // ----------------------------------
        // Case 2: hazard spans multiple quadrants
        // ----------------------------------
        std::array<QTHazPresence, 4> presences;
        std::array<bool, 4> resolved{};
        resolved.fill(false);

        //std::array<std::optional<QTHazard>, 4> tmp;

        // First let's find the quadrants where edges of the partial hazard are colliding with the quadrants.
        // These will also be partially present hazards.
        for (std::size_t i = 0; i < 4; ++i) {
            const Rect& q = *quadrants[i];
            std::vector<Edge> colliding_edges;
            colliding_edges.reserve(partial.n_edges());
            for (const Edge& e : partial.edges) {
                if (q.collides_with(e)) {
                    colliding_edges.push_back(e);
                }
            }
            //If there are relevant edges, create a new QTHazard for this quadrant which is partially present
            if (!colliding_edges.empty()) {
                presences[i] = QTHazPresence::partial(
                    QTHazPartial::from_parent(partial, std::move(colliding_edges))
                );
                resolved[i] = true;
                /*tmp[i] = QTHazard{
                    q,
                    hkey,
                    entity,
                    QTHazPresence::partial(
                        QTHazPartial::from_parent(partial, colliding_edges)
                    )
                };*/
            }
        }

        // Must have at least one active quadrant
#ifndef NDEBUG
        bool any = false;
        for (const bool r : resolved) any |= r;
        assert(any);
#endif

        // ----------------------------------
        // Second pass: resolve None vs Entire
        //At this point, we have resolved all quadrants that have edges colliding with them (i.e. `Partial` presence).
        //What remain are the quadrants without any intersecting edges.
        //These can either have the hazard `Entire` or `None` presence
        for (std::size_t i = 0; i < 4; ++i) {
            if (resolved[i])
                continue;

            const Rect& quadrant = *quadrants[i];
            //One important observation is that `Entire` and `None` present hazards will always be separated by a node with `Partial` presence.
            //If a neighbor is already resolved to `Entire` or `None`, this quadrant will have the same presence.
            //This saves quite a bit of containment checks.
            bool has_none_neighbor = false;
            bool has_entire_neighbor = false;

            for (int n : Rect::QUADRANT_NEIGHBOR_LAYOUT[i]) {
                if (!resolved[n])
                    continue;//temp[n]==nullopt

                auto k = presences[n].kind();
                if (k == QTHazPresence::Type::None)
                    has_none_neighbor = true;
                else if (k == QTHazPresence::Type::Entire)
                    has_entire_neighbor = true;
            }

            if (has_none_neighbor && has_entire_neighbor) {
                assert(false && "Invalid quadrant state");
            }
            else if (has_none_neighbor) {
                presences[i] = QTHazPresence::none();
            }
            else if (has_entire_neighbor) {
                presences[i] = QTHazPresence::entire();
            }
            else {
                bool colliding = haz_shape.collides_with(quadrant.centroid());
                switch (entity.scope()) {
                case GeoPosition::Interior:
                    presences[i] = colliding ? QTHazPresence::entire()
                        : QTHazPresence::none();
                    break;
                case GeoPosition::Exterior:
                    presences[i] = !colliding ? QTHazPresence::entire()
                        : QTHazPresence::none();
                    break;
                }
            }

            resolved[i] = true;
        }
        assert(std::all_of(std::begin(resolved), std::end(resolved), [](bool i) {return i; }));

        return {
        QTHazard{ *quadrants[0], hkey, entity, std::move(presences[0]) },
        QTHazard{ *quadrants[1], hkey, entity, std::move(presences[1]) },
        QTHazard{ *quadrants[2], hkey, entity, std::move(presences[2]) },
        QTHazard{ *quadrants[3], hkey, entity, std::move(presences[3]) }
        };
    }

    // ----------------------------------
    // Number of active edges
    // ----------------------------------
    std::size_t n_edges() const {
        switch (presence.kind()) {
        case QTHazPresence::Type::None:
        case QTHazPresence::Type::Entire:
            return 0;
        case QTHazPresence::Type::Partial:
            return presence.partial().n_edges();
        }
        return 0;
    }
};