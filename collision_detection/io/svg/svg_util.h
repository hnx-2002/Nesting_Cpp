#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <iomanip>
#include <algorithm>
#include <stdexcept>
#include <vector>
#include <utility>

#include "quadtree/qt_hazard.h"
#include "quadtree/qt_node.h"
#include "entities/container.h"
#include "geometry/original_shape.h"
#include "geometry/primitives.h"
#include "geometry/simple_polygon.h"
#include "geometry/polygon_holes.h"
#include "io/svg/svg_builder.h"

class HazardFilter;

template <size_t N>
struct StackStringBuilder {
    char buf[N];
    char* ptr = buf;
    char* end = buf + N;

    void append(std::string_view s) {
        size_t len = std::min(s.size(), static_cast<size_t>(end - ptr));
        if (len > 0) {
            std::memcpy(ptr, s.data(), len);
            ptr += len;
        }
    }

    void append(const char* s) {
        while (*s && ptr < end) *ptr++ = *s++;
    }

    void append_char(char c) {
        if (ptr < end) *ptr++ = c;
    }

    void append_float(float v) {
        auto [p, ec] = std::to_chars(ptr, end, v);
        if (ec == std::errc()) ptr = p;
    }

    void append_sizet(std::size_t v) {
        auto [p, ec] = std::to_chars(ptr, end, v);
        if (ec == std::errc()) ptr = p;
    }

    std::string str() const {
        return std::string(buf, static_cast<size_t>(ptr - buf));
    }

    std::string_view view() const {
        return { buf, static_cast<size_t>(ptr - buf) };
    }

    void reset() { ptr = buf; }
};

// =========================
// Color
// =========================
struct Color
{
    uint8_t r{};
    uint8_t g{};
    uint8_t b{};

    constexpr Color() = default;
    constexpr Color(uint8_t r_, uint8_t g_, uint8_t b_)
        : r(r_), g(g_), b(b_) {
    }

    // "#RRGGBB"
    std::string to_string() const
    {
        char buf[8]; // "#RRGGBB"
        buf[0] = '#';

        auto hex = [](uint8_t v, char* out) {
            constexpr char digits[] = "0123456789ABCDEF";
            out[0] = digits[v >> 4];//pushing the bits 4 places to the right
            out[1] = digits[v & 0xF]; //preserves the last 4 bits
            };

        hex(r, buf + 1);
        hex(g, buf + 3);
        hex(b, buf + 5);

        return std::string(buf, 7);
    }

    // Parse "#RRGGBB" or "RRGGBB"
    static Color from_string(std::string s)
    {
        const char* str = s.c_str();
        if (!s.empty() && s[0] == '#') str++;

        if (std::strlen(str) < 6)
            throw std::invalid_argument("Invalid color string");

        auto hex = [](const char* p) {
            uint8_t v = 0;
            std::from_chars(p, p + 2, v, 16);
            return v;
            };

        return Color(hex(str), hex(str + 2), hex(str + 4));
    }

    bool operator==(const Color&) const = default;
};

// =========================
// Utility functions
// =========================
inline Color change_brightness(Color c, float fraction)
{
    auto scale = [fraction](uint8_t v) -> uint8_t {
        return static_cast<uint8_t>(std::clamp(v * fraction, 0.0f, 255.0f));
        };

    return Color(scale(c.r), scale(c.g), scale(c.b));
}

inline Color blend_colors(Color c1, Color c2)
{
    auto blend = [](uint8_t a, uint8_t b) -> uint8_t {
        return static_cast<uint8_t>((a * 0.5f) + (b * 0.5f));
        };

    return Color(
        blend(c1.r, c2.r),
        blend(c1.g, c2.g),
        blend(c1.b, c2.b)
    );
}

// =========================
// SvgLayoutTheme
// =========================
struct SvgLayoutTheme
{
    float stroke_width_multiplier{};
    Color container_fill;
    Color item_fill;
    Color hole_fill;
    std::array<Color, N_QUALITIES> qz_fill;
    float qz_stroke_opac{};
    Color collision_highlight_color;

    static const SvgLayoutTheme EARTH_TONES;
    static constexpr SvgLayoutTheme GRAY(){
        return SvgLayoutTheme{ 2.5f,
    Color(0xD3, 0xD3, 0xD3),
    Color(0x7A, 0x7A, 0x7A),
    Color(0xFF, 0xFF, 0xFF),
    std::array<Color, N_QUALITIES>{//all GRAY
        Color(0x63, 0x63, 0x63),
        Color(0x63, 0x63, 0x63),
        Color(0x63, 0x63, 0x63),
        Color(0x63, 0x63, 0x63),
        Color(0x63, 0x63, 0x63),
        Color(0x63, 0x63, 0x63),
        Color(0x63, 0x63, 0x63),
        Color(0x63, 0x63, 0x63),
        Color(0x63, 0x63, 0x63),
        Color(0x63, 0x63, 0x63)
    },
    0.9f,
    Color(0xD0, 0x00, 0x00)//LIME
        };
    };

    static constexpr SvgLayoutTheme default_theme()
    {
        return SvgLayoutTheme{ //EARTH_TONES;
            2.0f,
    Color(0xCC, 0x82, 0x4A),
    Color(0xFF, 0xC8, 0x79),
    Color(0x2D, 0x2D, 0x2D),
    std::array<Color, N_QUALITIES>{
        Color(0x00, 0x00, 0x00),// BLACK
        Color(0xFF, 0x00, 0x00),// RED
        Color(0xFF, 0x5E, 0x00),// ORANGE
        Color(0xFF, 0xA5, 0x00),// LIGHT ORANGE
        Color(0xC7, 0xA9, 0x00),// DARK YELLOW
        Color(0xFF, 0xFF, 0x00),// YELLOW
        Color(0xCB, 0xFF, 0x00),// GREEN
        Color(0xCB, 0xFF, 0x00),// GREEN
        Color(0xCB, 0xFF, 0x00),// GREEN
        Color(0xCB, 0xFF, 0x00)// GREEN
    },
    0.5f,
    Color(0x00, 0xFF, 0x00)// LIME
        };
    }
};

// --- Static theme definitions ---
inline const SvgLayoutTheme SvgLayoutTheme::EARTH_TONES = {
    2.0f,
    Color(0xCC, 0x82, 0x4A),
    Color(0xFF, 0xC8, 0x79),
    Color(0x2D, 0x2D, 0x2D),
    std::array<Color, N_QUALITIES>{
        Color(0x00, 0x00, 0x00),// BLACK
        Color(0xFF, 0x00, 0x00),// RED
        Color(0xFF, 0x5E, 0x00),// ORANGE
        Color(0xFF, 0xA5, 0x00),// LIGHT ORANGE
        Color(0xC7, 0xA9, 0x00),// DARK YELLOW
        Color(0xFF, 0xFF, 0x00),// YELLOW
        Color(0xCB, 0xFF, 0x00),// GREEN
        Color(0xCB, 0xFF, 0x00),// GREEN
        Color(0xCB, 0xFF, 0x00),// GREEN
        Color(0xCB, 0xFF, 0x00)// GREEN
    },
    0.5f,
    Color(0x00, 0xFF, 0x00)// LIME
};

// =========================
// SvgDrawOptions
// =========================
struct SvgDrawOptions
{
    //The theme to use for the svg
    SvgLayoutTheme theme = SvgLayoutTheme::default_theme();
    bool quadtree = false;//Draw the quadtree on top
    bool surrogate = true;// false;//Draw the fail fast surrogate on top of each item
    bool highlight_collisions = true;//Draw dashed lines between colliding items
    bool draw_cd_shapes = false;//Draw the modified shapes used internally instead of the original ones
    bool highlight_cd_shapes = true;//Highlights the shapes used for collision detection with a dashed border
};

// simple_polygon_data
inline Data simple_polygon_data(const SPolygon& s_poly)
{
    Data data;
    const std::size_t n = s_poly.n_vertices();
    data.d.reserve(18*n+2);
    auto v0 = s_poly.vertex(0);
    data.move_to(v0.x, v0.y);

    for (std::size_t i = 1; i < n; ++i)
    {
        auto v = s_poly.vertex(i);
        data.line_to(v.x, v.y);
    }

    return data.close();
}

// original_shape_data
inline Data original_shape_data(
    const OriginalShape& original,
    const SPolygon& internal,
    bool draw_internal)
{
    return draw_internal
        ? simple_polygon_data(internal)
        : simple_polygon_data(original.shape);
}

inline std::vector<Data> polygon_holes_data(const PolygonWithHoles& s_poly)
{
    std::vector<Data> data;
    data.reserve(1 + s_poly.n_holes());
    data.push_back(simple_polygon_data(s_poly.outer));
    for (const auto& hole: s_poly.holes) {
        data.push_back(simple_polygon_data(hole));
    }
    return data;
}

// original_shape_holes_data
inline std::vector<Data> original_shape_holes_data(
    const OriginalShapeHoles& original,
    const PolygonWithHoles& internal,
    bool draw_internal)
{
    return draw_internal
        ? polygon_holes_data(internal)
        : polygon_holes_data(original.shape);
}


// Recursive
inline void qt_node_data(
    const QTNode& qt_node,
    Data& data_eh,
    Data& data_ph,
    Data& data_nh,
    const HazardFilter& filter)
{
    auto strongest = qt_node.hazards.strongest(filter);

    if (qt_node.children && strongest)
    {
        // recurse
        for (const auto& child : *qt_node.children)
        {
            qt_node_data(child, data_eh, data_ph, data_nh, filter);
        }
    }
    else
    {
        // leaf node → draw rectangle
        const auto& r = qt_node.bbox;

        auto draw = [&](Data& data) {
            data.move_to(r.x_min, r.y_min)
                .line_to(r.x_max, r.y_min)
                .line_to(r.x_max, r.y_max)
                .line_to(r.x_min, r.y_max)
                .close();
            };

        if (strongest)
        {
            switch (strongest->presence.kind())
            {
            case QTHazPresence::Type::Entire:
                draw(data_eh);// = draw(std::move(data_eh));
                break;
            case QTHazPresence::Type::Partial:
                draw(data_ph);// = draw(std::move(data_ph));
                break;
            case QTHazPresence::Type::None:
                // unreachable in Rust → ignore or assert
                throw std::runtime_error(
                    "The strongest hazard should not have the presence type None."
                );
                break;
            }
        }
        else
        {
            draw(data_nh);
        }
    }
}

inline std::tuple<Data, Data, Data> quad_tree_data(
    const QTNode& root,
    const HazardFilter& filter)
{
    Data eh, ph, nh;
    qt_node_data(root, eh, ph, nh, filter);
    return { std::move(eh), std::move(ph), std::move(nh) };
}

// =========================
// data_to_path
// =========================
inline Path data_to_path(
    const Data& data,
    std::vector<std::pair<std::string, std::string>>&& params)
{
    Path path;
    path.attrs = std::move(params);

    return path.set_data(data);
}

inline Path data_to_path(
    const Data& data,
    const std::vector<std::pair<std::string, std::string>>& params)
{
    Path path;
    path.attrs = params;

    return path.set_data(data);
}

// =========================
// point
// =========================
inline CircleSVG point(
    const Point& p,
    std::optional<std::string> fill = std::nullopt,
    std::optional<float> rad = std::nullopt)
{
    return CircleSVG{}
        .set("cx", p.x)
        .set("cy", p.y)
        .set("r", rad.value_or(0.5f))
        .set("fill", fill.value_or("black"));
}

// =========================
// circle
// =========================
inline CircleSVG circle(
    const Circle& c,
    const std::vector<std::pair<std::string, std::string>>& params)
{
    CircleSVG svg_circle;
    svg_circle.attrs.reserve(params.size() + 3);
    svg_circle
        .set("cx", c.center.x)
        .set("cy", c.center.y)
        .set("r", c.radius);

    for (const auto& [k, v] : params)
        svg_circle.set(k, v);

    return svg_circle;
}

// =========================
// edge_data
// =========================
inline Data edge_data(const Edge& edge)
{
    Data d;
    d.d.reserve(134);
    return d
        .move_to(edge.start.x, edge.start.y)
        .line_to(edge.end.x, edge.end.y);
}

inline Data aa_rect_data(const Rect& r)
{
    Data d;
    d.d.reserve(269);
    return d
        .move_to(r.x_min, r.y_min)
        .line_to(r.x_max, r.y_min)
        .line_to(r.x_max, r.y_max)
        .line_to(r.x_min, r.y_max)
        .close();
}