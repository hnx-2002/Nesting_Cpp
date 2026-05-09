#pragma once

#include <cstddef>
#include <variant>
//#include <functional>
#include <utility>

#include "entities/placed_item.h"
#include "geometry/transformation.h"
#include "geometry/geo_enums.h"
#include "geometry/polygon_holes.h"

/// Entity inducing a Hazard.
/// All entities are uniquely identified.
class HazardEntity {
public:
    /// PlacedItem variant
    struct PlacedItemEntity {
        std::size_t item_id{};
        DTransformation dt;
        PItemKey pk{};
    };

    struct Exterior {};

    /// Hole variant, Represents a hole in the container.
    struct Hole {
        std::size_t idx{};
    };

    /// Represents a zone in the container with a specific quality level that is inferior to the base quality.
    struct InferiorQualityZone {
        std::size_t quality{};
        std::size_t idx{};
    };

    /// Variant storage (Rust enum equivalent)
    using Variant = std::variant<
        PlacedItemEntity,
        Exterior,          // Exterior
        Hole,
        InferiorQualityZone
    >;

private:
    Variant data;

    explicit HazardEntity(Variant v) : data(std::move(v)) {}

public:
    // --- Constructors ---

    static HazardEntity placed_item(
        std::size_t id,
        DTransformation dt,
        PItemKey pk
    ) {
        return HazardEntity{PlacedItemEntity{ id, std::move(dt), pk }};
    }
    
    static HazardEntity exterior() noexcept
    {
        return HazardEntity{ Exterior{} };
    }

    static HazardEntity hole(std::size_t idx)
    {
        return HazardEntity{ Hole{ idx } };
            
    }

    static HazardEntity inferior_quality_zone(std::size_t quality, std::size_t idx) {
        return HazardEntity{ InferiorQualityZone{ quality, idx } };
    }

    const PlacedItemEntity* get_placed_item() const noexcept {
        return std::get_if<PlacedItemEntity>(&data);
    }

    const InferiorQualityZone* get_quality() const noexcept {
        return std::get_if<InferiorQualityZone>(&data);
    }

    /// Whether the entity induces a hazard within the interior or exterior
    GeoPosition scope() const noexcept {
        return std::visit(
            [](const auto& v) -> GeoPosition
            {
                using T = std::decay_t<decltype(v)>;

                if constexpr (std::is_same_v<T, Exterior>)
                    return GeoPosition::Exterior;
                else
                    return GeoPosition::Interior;
            },
            data
        );
    }
    
    bool is_exterior() const {
        return std::holds_alternative<Exterior>(data);
    }

    //template <typename T>
    static HazardEntity from(PItemKey pk, const PlacedItem& placed_it)
    {
        return placed_item(
            placed_it.item_id,
            placed_it.d_transf,
            pk
        );
    }

    static HazardEntity from(PItemKey pk, const PlacedItem* placed_it)
    {
        return placed_item(
            placed_it->item_id,
            placed_it->d_transf,
            pk
        );
    }

    bool matches(const HazardEntity& other) const noexcept {
        return std::visit(
            [](const auto& a, const auto& b) -> bool
            {
                using A = std::decay_t<decltype(a)>;
                using B = std::decay_t<decltype(b)>;

                if constexpr (!std::is_same_v<A, B>)
                    return false;

                else if constexpr (std::is_same_v<A, PlacedItemEntity>)
                    return a.pk == b.pk;

                else if constexpr (std::is_same_v<A, Exterior>)
                    return true;

                else if constexpr (std::is_same_v<A, Hole>)
                    return a.idx == b.idx;

                else if constexpr (std::is_same_v<A, InferiorQualityZone>)
                    return a.quality == b.quality &&
                    a.idx == b.idx;

                else
                    return false;
            },
            data, other.data
        );
    }
};

/// Any spatial constraint affecting the feasibility of a placement of an Item.
class Hazard {
public:
    /// The entity inducing the hazard
    HazardEntity entity;

    /// The shape of the hazard
    //SPolygon shape;
    PolygonWithHoles shape;

    /// Whether the hazard is dynamic, meaning it can change over time (e.g., moving items)
    bool dynamic{ false };

public:
    Hazard(
        const HazardEntity& entity,
        const PolygonWithHoles& shape, //const SPolygon& shape,
        bool dynamic
    )
        : entity(entity),
        shape(shape),
        dynamic(dynamic)
    {
    }

    Hazard(
        const HazardEntity& entity,
        const SPolygon& sp, //const SPolygon& shape,
        bool dynamic
    )
        : entity(entity),
        shape(PolygonWithHoles::new_polygon(sp)),
        dynamic(dynamic)
    {
    }
};