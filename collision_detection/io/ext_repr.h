#pragma once

#include <vector>
#include <optional>
#include <variant>
#include <utility>
#include <numbers>
#include <nlohmann/json.hpp>

using json = nlohmann::json;

#include "geometry/transformation.h"   

// --------------------------------------------------
// External representations (serialization-friendly)
// --------------------------------------------------
//
// NOTE:
// These structs are designed to be trivially serializable.
// If you later use nlohmann::json, cereal, protobuf, etc.,
// these map 1:1 to the Rust Serde definitions.
// --------------------------------------------------


// --------------------------------------------------
// ExtSPolygon
// --------------------------------------------------

/// External representation of an SPolygon:
/// a polygon with no holes and no self-intersections.
struct ExtSPolygon {
    std::vector<std::pair<float, float>> vertices;
};
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(ExtSPolygon, vertices)

/// Polygon with an outer boundary and optional holes
struct ExtPolygon {
    ExtSPolygon outer;
    std::vector<ExtSPolygon> inner;  // empty if no holes
};
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(ExtPolygon, outer, inner)


// --------------------------------------------------
// ExtShape
// --------------------------------------------------
//
// Rust equivalent:
//
// #[serde(tag = "type", content = "data")]
// enum ExtShape { ... }
//
// In C++, this is naturally modeled using std::variant.

struct ExtRectangle {
    float x_min;
    float y_min;
    float width;
    float height;
};
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(ExtRectangle, x_min, y_min, width, height)

using ExtShape = std::variant<
    ExtRectangle,               // "rectangle"
    ExtSPolygon,                // "simple_polygon"
    ExtPolygon,                 // "polygon"
    std::vector<ExtPolygon>     // "multi_polygon"
>;
void to_json(nlohmann::json& j, const ExtShape& shape) {
    std::visit([&j](auto&& arg) {
        using T = std::decay_t<decltype(arg)>;
        if constexpr (std::is_same_v<T, ExtRectangle>) j["type"] = "rectangle";
        else if constexpr (std::is_same_v<T, ExtSPolygon>) j["type"] = "simple_polygon";
        else if constexpr (std::is_same_v<T, ExtPolygon>) j["type"] = "polygon";
        else j["type"] = "multi_polygon";

        j["data"] = arg;
        }, shape);
}

void from_json(const nlohmann::json& j, ExtShape& shape) {
    //Handle the variant (Shape)
    // This assumes your JSON looks like: "shape": {"type": "simple_polygon", "data": {...}}
    std::string type = j.at("shape").at("type").get<std::string>();
    auto& data = j.at("shape").at("data");

    if (type == "rectangle") {
        shape = data.get<ExtRectangle>();
    }
    else if (type == "simple_polygon") {
        shape = data.get<ExtSPolygon>();
    }
    else if (type == "polygon") {
        shape = data.get<ExtPolygon>();
    }
    else if (type == "multi_polygon") {
        shape = data.get<std::vector<ExtPolygon>>();
    }
}


/// External representation of an Item
struct ExtItem {
    std::size_t id;// Unique identifier of the item

    /// Allowed orientation angles (degrees).
    /// If std::nullopt ¡ú continuous rotation allowed
    std::optional<std::vector<float>> allowed_orientations;
    // Shape of the item
    ExtShape shape;

    /// Minimum required quality.
    /// If std::nullopt ¡ú maximum quality required
    std::optional<std::size_t> min_quality;
};
template <typename T>
void get_optional(const nlohmann::json& j, const std::string& key, std::optional<T>& var) {
    auto it = j.find(key);
    if (it != j.end() && !it->is_null()) {
        var = it->get<T>();
    }
    else {
        var = std::nullopt;
    }
}

template <typename T>
void to_json(nlohmann::json& j, const std::optional<T>& v) {
    if (v) j = *v; else j = nullptr;
}

// Manual Serialization for ExtItem
void to_json(nlohmann::json& j, const ExtItem& item) {
    j = nlohmann::json{ {"id", item.id}, {"shape", item.shape} };
    if (item.allowed_orientations) j["allowed_orientations"] = *item.allowed_orientations;
    if (item.min_quality) j["min_quality"] = *item.min_quality;
}

// --- Manual Parsing for ExtItem ---
void from_json(const nlohmann::json& j, ExtItem& item) {
    j.at("id").get_to(item.id);
    const auto& shape_node = j.at("shape");
    std::string type = shape_node.at("type").get<std::string>();
    const auto& data = shape_node.at("data");

    if (type == "rectangle") item.shape = data.get<ExtRectangle>();
    else if (type == "simple_polygon") item.shape = data.get<ExtSPolygon>();
    else if (type == "polygon") item.shape = data.get<ExtPolygon>();
    else item.shape = data.get<std::vector<ExtPolygon>>();
    // Handle the optional orientations/min_quality
    get_optional(j, "allowed_orientations", item.allowed_orientations);
    get_optional(j, "min_quality", item.min_quality);
}

/// A zone with a specific quality level
struct ExtQualityZone {
    std::size_t quality;// The quality level of this zone
    ExtShape shape;// The polygon shape of this zone
};
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(ExtQualityZone, quality, shape)

/// External representation of a Container
struct ExtContainer {
    std::size_t id;// Unique identifier of the container
    ExtShape shape;// Shape of the container

    /// Zones within the container with varying quality. Holes in the container shape are treated as zones with quality 0.
    std::vector<ExtQualityZone> zones;  // empty if none
};
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(ExtContainer, id, shape, zones)


/// Rigid transformation: rotation + translation
struct ExtTransformation {
    /// Rotation angle in radians,degrees?
    float rotation;

    /// Translation vector (x, y)
    //std::pair<float, float> translation;
    float translation_x;
    float translation_y;

    ExtTransformation() = default;

    explicit ExtTransformation(const DTransformation& dt)
        : rotation(dt.rotation_deg()),
        translation_x(dt.translation_x), 
        translation_y(dt.translation_y)
    {
    }

    DTransformation to_DT() const {
        return DTransformation(rotation * std::numbers::pi_v<float>/180.0f,
            translation_x, translation_y);
    }
};
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(ExtTransformation, rotation, translation_x, translation_y)


// --------------------------------------------------
// ExtPlacedItem
// --------------------------------------------------

/// An item placed in a container with a transformation
struct ExtPlacedItem {
    std::uint64_t item_id;// The id of the item in the instance
    ExtTransformation transformation;// The transformation applied to the item to place it in the container
};
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(ExtPlacedItem, item_id, transformation)


// --------------------------------------------------
// ExtLayout
// --------------------------------------------------

/// External representation of a Layout
struct ExtLayout {
    std::uint64_t container_id;// The container that was used
    std::vector<ExtPlacedItem> placed_items;// The items placed in the container and where they were placed
    float density;// Some statistics about the layout
};
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(ExtLayout, container_id, placed_items, density)
