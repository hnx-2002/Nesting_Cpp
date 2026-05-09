#pragma once

#include <optional>
#include <stdexcept>
#include <cassert>

#include "geometry/transformation.h"     
#include "geometry/primitives.h"        
#include "geometry/simple_polygon.h"
#include "geometry/polygon_holes.h"
#include "geometry/shape_modification.h"  

/// An SPolygon exactly as defined in the input file.
/// Also contains all required operations to convert it to a shape
/// that can be used internally (centering, offsetting, simplification, etc.).
struct OriginalShape {
    SPolygon shape;
    DTransformation pre_transform;
    ShapeModifyMode modify_mode;
    ShapeModifyConfig modify_config;

    // --------------------------------------------------
    // Geometry accessors
    // --------------------------------------------------
    [[nodiscard]]
    Point centroid() const noexcept {
        return shape.centroid();
    }

    [[nodiscard]]
    float area() const noexcept {
        return shape.area;
    }

    [[nodiscard]]
    Rect bbox() const noexcept {
        return shape.bbox;
    }

    [[nodiscard]]
    float diameter() const noexcept {
        return shape.diameter;
    }

    SPolygon convert_to_internal() const {
        // Apply the transformation
        SPolygon internal = shape.transform_clone(pre_transform.compose());

        // Offset
        if (modify_config.cont_offset.has_value()) {
            const float cont_offset = *modify_config.cont_offset;
            if (cont_offset != 0.0f) {
                if (modify_config.offset) {
                    const float offset = *modify_config.offset;
                    if (cont_offset >= offset)
                        internal = offset_shape(internal, modify_mode, cont_offset - offset);
                    else
                        internal = offset_shape(internal, ShapeModifyMode::Inflate, offset - cont_offset);
                }
                else {
                    internal = offset_shape(internal, modify_mode, cont_offset);
                }
            }
        }

        // Simplification
        if (modify_config.simplify_tolerance.has_value()) {
            const float tolerance = *modify_config.simplify_tolerance;
#ifndef NDEBUG
            SPolygon pre_simplified = internal;
#endif
            internal = simplify_shape(internal, modify_mode, tolerance);

            if (modify_config.narrow_concavity_cutoff.has_value()) {
                const auto max_concav =
                    *modify_config.narrow_concavity_cutoff;

                internal = close_narrow_concavities(
                    internal, modify_mode, max_concav
                );

                // Second simplification after closing concavities
                internal = simplify_shape(
                    internal, modify_mode, tolerance / 10.0f
                );
            }

#ifndef NDEBUG
            assert(shape_modification_valid(
                pre_simplified,
                internal,
                modify_mode
            ));
#endif
        }

        return internal;
    }
};

struct OriginalShapeHoles {
    PolygonWithHoles shape;
    DTransformation pre_transform;
    ShapeModifyMode modify_mode;
    ShapeModifyConfig modify_config;

    // --------------------------------------------------
    // Geometry accessors
    // --------------------------------------------------

    [[nodiscard]]
    Point centroid() const noexcept{
        return shape.outer.centroid();
    }

    [[nodiscard]]
    float area() const noexcept {
        return shape.area;
    }

    [[nodiscard]]
    Rect bbox() const noexcept {
        return shape.bbox;
    }

    [[nodiscard]]
    float diameter() const noexcept {
        return shape.diameter;
    }

    PolygonWithHoles convert_to_internal() const {
        // Apply the transformation
        PolygonWithHoles internal = shape.transform_clone(pre_transform.compose());

        // Offset
        if (modify_config.offset.has_value()) {
            const float offset = *modify_config.offset;
            if (offset != 0.0f) {
                internal = offset_shape(internal, modify_mode, offset);
            }
        }

        // Simplification
        if (modify_config.simplify_tolerance.has_value()) {
            const float tolerance = *modify_config.simplify_tolerance;
#ifndef NDEBUG
            PolygonWithHoles pre_simplified = internal;
#endif
            internal = simplify_shape(internal, modify_mode, tolerance);

            if (modify_config.narrow_concavity_cutoff.has_value()) {
                const auto max_concav =
                    *modify_config.narrow_concavity_cutoff;

                internal = close_narrow_concavities(
                    internal, modify_mode, max_concav
                );

                // Second simplification after closing concavities
                internal = simplify_shape(
                    internal, modify_mode, tolerance / 10.0f
                );
            }

#ifndef NDEBUG
            assert(shape_modification_valid(
                pre_simplified,
                internal,
                modify_mode
            ));
#endif
        }

        return internal;
    }
};

/// Convert the input shape into an internal representation.
/// Throws std::runtime_error if shape modification fails.
template<typename ShapeT>
ShapeT convert_to_internal(
    const ShapeT& shape,
    const DTransformation& pre_transform,
    ShapeModifyMode mode,
    const ShapeModifyConfig& config) {
    // Apply the transformation
    ShapeT internal = shape.transform_clone(pre_transform.compose());

    // Offset
    if (config.offset.has_value()) {
        const float offset = *config.offset;
        if (offset != 0.0f) {
            internal = offset_shape(internal, mode, offset);
        }
    }

    // Simplification
    if (config.simplify_tolerance.has_value()) {
        const float tolerance = *config.simplify_tolerance;
#ifndef NDEBUG
        ShapeT pre_simplified = internal;
#endif
        internal = simplify_shape(internal, mode, tolerance);

        if (config.narrow_concavity_cutoff.has_value()) {
            const auto max_concav =
                *config.narrow_concavity_cutoff;

            internal = close_narrow_concavities(
                internal, mode, max_concav
            );

            // Second simplification after closing concavities
            internal = simplify_shape(
                internal, mode, tolerance / 10.0f
            );
        }

#ifndef NDEBUG
        assert(shape_modification_valid(
            pre_simplified,
            internal,
            mode
        ));
#endif
    }

    return internal;
}