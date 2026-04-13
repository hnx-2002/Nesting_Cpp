#pragma once
#include <memory>
#include <vector>
#include <array>
#include <unordered_set>
#include <stdexcept>
#include <numeric>
#include <algorithm>
#include <optional>

#include "quadtree/hazard.h"
#include "quadtree/cd_engine.h"
#include "geometry/primitives.h"
#include "geometry/original_shape.h"
#include "geometry/simple_polygon.h"
#include "geometry/polygon_holes.h"

/// Maximum number of qualities that can be used for quality zones in a container.
inline constexpr std::size_t N_QUALITIES = 10;

class InferiorQualityZone {
public:
    /// Quality of this zone. Higher qualities are superior.
    /// A zone with quality 0 is treated as a hole.
    std::size_t quality;

    /// Contours as defined in the input
    std::vector<std::shared_ptr<OriginalShape>> shapes_orig;
    //std::vector<std::shared_ptr<OriginalShapeHoles>> shapes_orig;

    /// Contours used for collision detection
    std::vector<std::shared_ptr<SPolygon>> shapes_cd;
    //std::vector<std::shared_ptr<PolygonWithHoles>> shapes_cd;

public:
    InferiorQualityZone(
        std::size_t quality_,
        std::vector<OriginalShape> original_shapes
    )
        : quality(quality_)
    {
        if (quality >= N_QUALITIES) {
            throw std::runtime_error(
                "Quality must be in range of N_QUALITIES"
            );
        }

        shapes_orig.reserve(original_shapes.size());
        shapes_cd.reserve(original_shapes.size());

        for (const auto& orig : original_shapes) {
            auto internal = orig.convert_to_internal(); // may throw
            shapes_cd.push_back(std::make_shared<SPolygon>(std::move(internal)));
            shapes_orig.push_back(std::make_shared<OriginalShape>(orig));
            /*shapes_cd.push_back(std::make_shared<PolygonWithHoles>(std::move(internal)));
            shapes_orig.push_back(std::make_shared<OriginalShapeHoles>(orig));*/
        }
    }

    void to_hazards(std::vector<Hazard>& hazards) const {
        /*std::vector<Hazard> hazards;
        hazards.reserve(shapes_cd.size());*/

        for (std::size_t idx = 0; idx < shapes_cd.size(); ++idx) {
            if (quality == 0) {
                hazards.emplace_back(HazardEntity::hole(idx), *shapes_cd[idx], false);
            }
            else {
                hazards.emplace_back(HazardEntity::inferior_quality_zone(quality, idx),
                    *shapes_cd[idx], false);
            }
        }

        //return hazards;
    }

    float area() const {
        float sum = 0.0f;
        for (const auto& shape : shapes_orig) {
            sum += shape->area();
        }
        return sum;
    }
};

class Container {
public:
    /// Unique identifier of the container
    std::size_t id;

    /// Original contour of the container
    std::shared_ptr<OriginalShape> outer_orig;//may be changed to OriginalShapeHoles

    /// Contour used for collision detection
    std::shared_ptr<SPolygon> outer_cd;//may be changed to PolygonWithHoles

    /// Zones of different qualities
    std::array<std::optional<InferiorQualityZone>, N_QUALITIES> quality_zones;

    /// Initial state of the collision detection engine (equivalent to an empty layout using this container)
    std::shared_ptr<CDEngine> base_cde;

    Container(
        std::size_t id_,
        OriginalShape original_outer,
        std::vector<InferiorQualityZone>&& qzones,
        const CDEConfig& cde_config
    )
        : id(id_)
    {
        // Convert outer contour
        auto outer_internal = original_outer.convert_to_internal(); // may throw
        outer_cd = std::make_shared<SPolygon>(outer_internal);
        outer_orig = std::make_shared<OriginalShape>(std::move(original_outer));

        std::unordered_set<std::size_t> seen;
        for (const auto& qz : qzones) {
            if (!seen.insert(qz.quality).second) {
                throw std::runtime_error(
                    "Quality zones must have unique qualities"
                );
            }
            if (qz.quality >= N_QUALITIES) {
                throw std::runtime_error(
                    "All quality zones must be below N_QUALITIES"
                );
            }
        }
        std::size_t total = 1;

        quality_zones.fill(std::nullopt);
        for (auto& qz : qzones) {
            total += qz.shapes_cd.size();
            quality_zones[qz.quality] = std::move(qz);
        }
        std::vector<Hazard> hazards;
        hazards.reserve(total);
        // Exterior hazard
        hazards.emplace_back(HazardEntity::exterior(),
            PolygonWithHoles::new_polygon(*outer_cd),
            false);

        // Hazards from quality zones
        for (const auto& opt_qz : quality_zones) {
            if (!opt_qz.has_value()) continue;

            opt_qz->to_hazards(hazards);
        }

        auto bbox = outer_cd->bbox.inflate_to_square();
        base_cde = std::make_shared<CDEngine>(
            bbox,
            std::move(hazards),
            cde_config
        );
    }

    /// Area of the container contour, excluding holes
    float area() const {
        float hole_area = 0.0f;

        if (quality_zones[0].has_value()) {
            hole_area = quality_zones[0]->area();
        }

        return outer_orig->area() - hole_area;
    }
};