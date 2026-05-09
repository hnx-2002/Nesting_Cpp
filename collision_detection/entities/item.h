#pragma once

#include <memory>
#include <optional>
#include <cstddef>
#include <utility>

#include "geometry/original_shape.h"
#include "geometry/polygon_holes.h"
#include "geometry/surrogate/sp_surrogate.h"
#include "geometry/geo_enums.h"

// Item to be produced.
class Item {
public:
    using Ptr = std::shared_ptr<Item>;

    std::size_t id;

    /// Original contour of the item as defined in the input
    std::shared_ptr<OriginalShapeHoles> shape_orig;

    /// Contour of the item to be used for collision detection
    std::shared_ptr<PolygonWithHoles> shape_cd;

    /// Allowed rotations in which the item can be placed
    RotationRange allowed_rotation;

    /// The minimum quality the item should be produced out of
    /// If empty, the item requires full quality
    std::optional<std::size_t> min_quality;

    /// Configuration for the surrogate generation
    SPSurrogateConfig surrogate_config;

    //fast check for placement in holes
    //std::pair<float, float> shape_radius;
    bool sym_180 = false;

public:
    Item(
        std::size_t id_,
        std::shared_ptr<OriginalShapeHoles> shape_orig_,
        std::shared_ptr<PolygonWithHoles> shape_cd_,
        RotationRange allowed_rotation_,
        std::optional<std::size_t> min_quality_,
        SPSurrogateConfig surrogate_config_,
        bool sym_180_
    )
        : id(id_),
        shape_orig(std::move(shape_orig_)),
        shape_cd(std::move(shape_cd_)),
        allowed_rotation(std::move(allowed_rotation_)),
        min_quality(min_quality_),
        surrogate_config(std::move(surrogate_config_)),
        sym_180(sym_180_)
    {
    }
    /// Factory-style constructor 
    static Item create(
        std::size_t id,
        OriginalShapeHoles original_shape,
        RotationRange allowed_rotation,
        std::optional<std::size_t> min_quality,
        const SPSurrogateConfig& surrogate_config,
        bool sym_180
    ) {
        auto shape_orig = std::make_shared<OriginalShapeHoles>(std::move(original_shape));

        // Convert to internal representation
        auto shape_int = shape_orig->convert_to_internal(); // may throw

        // Generate surrogate
        shape_int.generate_surrogate(surrogate_config); // may throw

        auto shape_cd = std::make_shared<PolygonWithHoles>(std::move(shape_int));

        return Item{
            id,
            shape_orig,
            shape_cd,
            allowed_rotation,
            min_quality,
            surrogate_config,
            sym_180
        };
    }

    /*Item() {
        id = 0;
        shape_orig = nullptr;
        shape_cd = nullptr;
        allowed_rotation = RotationRange::none();
        min_quality = std::nullopt;
        surrogate_config = SPSurrogateConfig::none();
    }*/
    Item() = default;

    /// Area of the original shape
    float area() const {
        return shape_orig->area();
    }
};