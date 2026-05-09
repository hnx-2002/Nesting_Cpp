#pragma once

#include <string>
#include <vector>
#include <utility>
#include <string_view>
#include <charconv>
#include <algorithm>
#include <format>
#include <system_error>
#include <spdlog/spdlog.h>

#include "io/svg/svg_util.h"
#include "geometry/primitives.h"
#include "entities/layout.h"
#include "geometry/transformation.h"
#include "io/export.h"
#include "quadtree/filter.h"
#include "quadtree/cd_engine.h"
#include "io/svg/svg_builder.h"

struct SPSurrogate;

template <typename InstanceT>
std::pair<SvgElement, Rect> layout_to_svg_group(
    const Layout& layout,
    const InstanceT& instance,
    const SvgDrawOptions& options,
    std::string_view title)
{
    const auto& container = layout.container;

    // =========================
    // Bounding box
    // =========================
    auto base_bbox = container.outer_orig->bbox();
    Rect bbox = base_bbox.resize_by(
        base_bbox.height() * 0.01f,
        base_bbox.height() * 0.01f
    ).value(); // assume valid

    const auto& theme = options.theme;

    float stroke_width =
        std::min(bbox.width(), bbox.height()) * 0.001f * theme.stroke_width_multiplier;

    // =========================
    // Label
    // =========================
    SvgElement label("text");
    //print some information above the left top of the container
    {
        StackStringBuilder<256> ss;
        ss.append("h: "); ss.append_float(base_bbox.height());
        ss.append(" | w: "); ss.append_float(base_bbox.width());
        ss.append(" | d: "); ss.append_float(layout.density() * 100.0f);
        ss.append("% | ");
        ss.append(title.data());

        label.text = ss.str();
    }

    const float min_dim = std::min(base_bbox.width(), base_bbox.height());

    label.set("x", base_bbox.x_min)
        .set("y", base_bbox.y_min - 0.5f * 0.025f * min_dim)
        .set("font-size", min_dim * 0.025f)
        .set("font-family", "monospace")
        .set("font-weight", "500");

    // =========================
    // Container
    // =========================
    auto to_str_sizet = [](size_t v) {
        char buf[32];
        auto [p, ec] = std::to_chars(buf, buf + sizeof(buf), v);
        if (ec != std::errc()) [[unlikely]]
            throw std::runtime_error("string conversion failed");
        return std::string(buf, p);
        };
    SvgElement container_group("g");
    container_group.set("id", "container_" + to_str_sizet(container.id));
    auto to_str = [](float v) {
        char buf[32];
        auto [p, ec] = std::to_chars(buf, buf + sizeof(buf), v);
        if (ec != std::errc()) [[unlikely]]
            throw std::runtime_error("string conversion failed");
        return std::string(buf, p);
        };
    {
        auto title = Title(std::format(
            "container, id: {}, bbox: [x_min: {:.3f}, y_min: {:.3f}, x_max: {:.3f}, y_max: {:.3f}]",
            container.id, base_bbox.x_min, base_bbox.y_min, base_bbox.x_max, base_bbox.y_max
        ));
        Path path = data_to_path(
            original_shape_data(
                *container.outer_orig,
                *container.outer_cd,
                options.draw_cd_shapes),
            {
                {"fill", theme.container_fill.to_string()},
                {"stroke", "black"},
                {"stroke-width", to_str(2.0f * stroke_width)}
            });

        container_group.add(to_svg(path)).add(std::move(title));
    }

    // =========================
    // Quality zones
    // =========================
    SvgElement qz_group("g");
    qz_group.set("id", "quality_zones");

    for (auto it = container.quality_zones.rbegin();
        it != container.quality_zones.rend(); ++it)
    {
        if (!*it) continue;
        const auto& qz = **it;

        Color color = theme.qz_fill[qz.quality];
        Color stroke_color = change_brightness(color, 0.5f);
        const std::string fill_color = color.to_string();
        const std::string stroke_color_str = stroke_color.to_string();
        
        for (size_t i = 0; i < qz.shapes_orig.size(); ++i)
        {
            Path path = data_to_path(
                original_shape_data(
                    *qz.shapes_orig[i],
                    *qz.shapes_cd[i],
                    options.draw_cd_shapes), {
                    {"fill", fill_color},
                    {"fill-opacity", "0.50"},
                    {"stroke", stroke_color_str},
                    {"stroke-width", to_str(2.0f * stroke_width)},
                    {"stroke-opacity", to_str(theme.qz_stroke_opac)},
                    {"stroke-dasharray", to_str(5.0f * stroke_width)},
                    {"stroke-linecap", "round"},
                    {"stroke-linejoin", "round"}
                });

            qz_group.add(to_svg(path)).add(Title("quality zone, q: " + to_str_sizet(qz.quality)));
        }
    }

    // =========================
    // Items + Surrogates + CD shapes
    // =========================
    Definitions item_defs;
    Definitions surrogate_defs;

    SvgElement highlight_cd_shape_group("g"); 
    highlight_cd_shape_group.set("id", "highlight_cd_shapes");
    if (options.highlight_cd_shapes)
    {
        item_defs.children.reserve(2 * instance.items_.size());
    }
    else
        item_defs.children.reserve(instance.items_.size());
    if (options.surrogate)
        surrogate_defs.children.reserve(instance.items_.size());
    const std::string stroke_w = to_str(stroke_width);
    
    for (const auto& [item, _] : instance.items_)
    {
        Color color = item.min_quality.has_value()
            ? blend_colors(theme.item_fill, theme.qz_fill[*item.min_quality])
            : theme.item_fill;
        const std::string fill_color = color.to_string();
        const std::string id_str = to_str_sizet(item.id);
        // ---------- Item definition ----------
        {
            SvgElement g("g"); 
            g.set("id", "item_" + id_str);

            for (const auto& d : original_shape_holes_data(
                *item.shape_orig,
                *item.shape_cd,
                options.draw_cd_shapes)) {
                g.add(to_svg(data_to_path(d, {
                    {"fill", fill_color},
                    {"stroke-width", stroke_w},
                    {"fill-rule", "nonzero"},
                    {"stroke", "black"},
                    {"fill-opacity", "0.5"}
                    })));
            }
            item_defs.add(std::move(g));
        }

        // ---------- Transformation ----------
        Transformation int_transf =
            options.draw_cd_shapes
            ? Transformation()
            : item.shape_orig->pre_transform.compose().inverse();

        // ---------- Surrogate ----------
        if (options.surrogate)
        {
            SvgElement surrogate_group("g");
            surrogate_group.set("id", "surrogate_" + id_str);

            SPSurrogate& surrogate = *item.shape_cd->surrogate;

            const Circle& poi = surrogate.poles[0];
            auto all_poles = surrogate.ff_poles();
            const std::vector<Attr> style_pier = {
                        {"fill", "none"},
                        {"stroke", "black"},
                        {"stroke-width", stroke_w},
                        {"stroke-opacity", "0.8"}
            };
            const std::vector<Attr> style_pole1 = {
                        {"fill", "black"},
                        {"fill-opacity", "0.1"},
                        {"stroke", "black"},
                        {"stroke-width", stroke_w},
                        {"stroke-opacity", "0.8"}
            };
            const std::vector<Attr> style_pole2 = {
                        {"fill", "none"},
                        {"stroke", "black"},
                        {"stroke-width", stroke_w},
                        {"stroke-opacity", "0.5"},
                        {"stroke-dasharray", to_str(5.0f * stroke_width)},
                        {"stroke-linecap", "round"},
                        {"stroke-linejoin", "round"}
            };
            for (const auto& pole : surrogate.poles)
            {
                Circle c = pole.transform_clone(int_transf);

                
                auto it = std::ranges::find(all_poles, pole);
                if (pole == poi)
                {
                    surrogate_group.add(to_svg(circle(c, style_pole1)));
                }
                else if (it != all_poles.end())
                {
                    surrogate_group.add(to_svg(circle(c, style_pier)));
                }
                else
                {
                    surrogate_group.add(to_svg(circle(c, style_pole2)));
                }
            }

            for (const auto& pier : surrogate.piers)
            {
                surrogate_group.add(to_svg(data_to_path(
                    edge_data(pier.transform_clone(int_transf)),
                    style_pier)));
            }

            surrogate_defs.add(std::move(surrogate_group));
        }

        // ---------- Highlight CD shapes ----------
        if (options.highlight_cd_shapes)
        {
            auto t_shape_cd = item.shape_cd->transform_clone(int_transf);
            //draw the CD shape with a dotted line, and no fill
            SvgElement g("g"); 
            g.set("id", "cd_shape_" + id_str);

            StackStringBuilder<65> ss;
            ss.append_float(stroke_width);
            ss.append(" ");
            ss.append_float(2.0f * stroke_width);
            for (const auto& d : polygon_holes_data(t_shape_cd)) {
                g.add(to_svg(data_to_path(d, {
                    {"fill", "none"},
                    {"stroke-width", to_str(0.5f * stroke_width)},
                    {"stroke", "black"},
                    {"stroke-opacity", "0.3"},
                    {"stroke-dasharray",ss.str()},
                    {"stroke-linecap", "round"},
                    {"stroke-linejoin", "round"}
                    })));
            }

            if (options.draw_cd_shapes)
            {//draw all the vertices as dots
                for (const auto& p : t_shape_cd.outer.vertices)
                {
                    Circle c{ p, 0.5f * stroke_width };

                    g.add(to_svg(circle(
                        c,
                        {
                            {"fill", "cyan"},
                            {"fill-opacity", "0.8"}
                        })));
                }
                for (const auto& h : t_shape_cd.holes) {
                    for (const auto& p : h.vertices) {
                        Circle c{ p, 0.5f * stroke_width };

                        g.add(to_svg(circle(
                            c,
                            {
                                {"fill", "cyan"},
                                {"fill-opacity", "0.8"}
                            })));
                    }
                }
            }

            item_defs.add(std::move(g));
        }
    }

    // =========================
    // Use references (placed items)
    // =========================
    SvgElement items_group("g"); 
    items_group.set("id", "items");
    const size_t n_items = layout.placed_items.size();
    items_group.children.reserve(n_items + 1);
    items_group.add(std::move(item_defs));

    SvgElement surrogate_group("g");
    surrogate_group.set("id", "surrogates");
    if (options.surrogate) {
        surrogate_group.children.reserve(n_items + 1);
    }
    else
        surrogate_group.children.reserve(1);
    surrogate_group.add(std::move(surrogate_defs));
    if (options.highlight_cd_shapes)
        highlight_cd_shape_group.children.reserve(1 + n_items);
    StackStringBuilder<160> ss;
    const auto& slots = layout.placed_items.raw_slots();
    for (std::size_t i = 0; i < slots.size(); ++i)
    {
        const auto& slot = slots[i];

        if (!slot.value)
            continue;

        const PlacedItem& pi = *slot.value;
        auto dtransf = options.draw_cd_shapes
            ? pi.d_transf
            : int_to_ext_transformation(
                pi.d_transf,
                instance.item(pi.item_id).shape_orig->pre_transform);

        // ---- item ----
        const std::string transf_str = transform_to_svg(dtransf);
        const std::string id_str = to_str_sizet(pi.item_id);
        {
            Use u;
            u.set("transform", transf_str)
                .set("href", "#item_" + id_str);
            ss.reset();
            ss.append("item, id: ");
            ss.append_sizet(pi.item_id);
            ss.append(", transf : [");
            ss.append_float(dtransf.rotation);
            ss.append(", ");
            ss.append_float(dtransf.translation_x);
            ss.append(", ");
            ss.append_float(dtransf.translation_y);
            ss.append("]");
            //auto t = Title(std::format("item, id: {}, transf : [{}, {}, {}]",
            //    pi.item_id, dtransf.rotation, dtransf.translation_x, dtransf.translation_y));
            u.add(Title(ss.str()));
            items_group.add(std::move(u));
        }

        // ---- surrogate ----
        if (options.surrogate)
        {
            Use u;
            u.set("transform", transf_str)
                .set("href", "#surrogate_" + id_str);

            surrogate_group.add(std::move(u));
        }

        // ---- cd shapes ----
        if (options.highlight_cd_shapes)
        {
            Use u;
            u.set("transform", transf_str)
                .set("href", "#cd_shape_" + id_str);

            highlight_cd_shape_group.add(std::move(u));
        }
    }

    // =========================
    // Quadtree (optional)
    // =========================
    std::optional<SvgElement> qt_group;
    const std::string stroke_w_025 = to_str(stroke_width * 0.25f);
    if (options.quadtree)
    {
        auto [eh, ph, nh] =
            quad_tree_data(layout.get_cde().quadtree, NoFilter{});

        SvgElement g("g");
        g.set("id", "quadtree");

        g.add(to_svg(data_to_path(eh, {
            {"fill", "red"},
            {"stroke-width", stroke_w_025},
            {"fill-rule", "nonzero"},
            {"fill-opacity", "0.6"},
            {"stroke", "black"}
            })));

        g.add(to_svg(data_to_path(ph, {
            {"fill", "none"},
            {"stroke-width", stroke_w_025},
            {"fill-rule", "nonzero"},
            {"fill-opacity", "0.3"},
            {"stroke", "black"}
            })));

        g.add(to_svg(data_to_path(nh, {
            {"fill", "green"},
            {"fill-opacity", "0.6"},
            {"stroke-width", stroke_w_025},
            {"stroke", "black"}
            })));

        qt_group = std::move(g);
    }

    std::optional<SvgElement> collision_group;

    if (options.highlight_collisions)
    {
        SvgElement g("g");
        g.set("id", "collision_lines");
        const std::string collision_color = theme.collision_highlight_color.to_string();
        const auto& cde = layout.get_cde(); 
        const std::string stroke_w_4 = to_str(stroke_width * 4.0f);
        const std::string stroke_w_8 = to_str(stroke_width * 8.0f);
        BasicHazardCollector collector;
        collector.map.with_capacity(cde.hazards_map.size());
        for (std::size_t i = 0; i < slots.size(); ++i)
        {
            const auto& slot = slots[i];
            if (!slot.value)
                continue;

            PItemKey pk{ static_cast<uint32_t>(i), slot.generation };
            const PlacedItem& pi = *slot.value;
            
            collector.map.clear();
            cde.collect_poly_collisions(pi.shape, collector);

            const auto& c_slots = collector.map.raw_slots();
            for (std::size_t j = 0; j < c_slots.size(); ++j)
            {
                const auto& c_slot = c_slots[j];

                if (!c_slot.value)
                    continue;

                const HazardEntity& haz = *c_slot.value;
                if (const auto* p = haz.get_placed_item())
                {//not implement hashing
                    const PItemKey h_pk = p->pk;
                    if (h_pk == pk) continue; // Filter out the item itself
                    if (i < h_pk.index)
                    {
                        Point start = pi.shape.poi.center;
                        Point end = layout.placed_items.get(h_pk)->shape.poi.center;

                        g.add(to_svg(data_to_path(
                            edge_data({ start, end }),
                            {
                                {"stroke", collision_color},
                                {"stroke-opacity", "0.75"},
                                {"stroke-width", stroke_w_4},
                                {"stroke-dasharray", stroke_w_4 + " " + stroke_w_8},
                                {"stroke-linecap", "round"},
                                {"stroke-linejoin", "round"}
                            })));
                    }
                }
                else if (haz.is_exterior())
                {
                    g.add(to_svg(point(
                        pi.shape.poi.center,
                        collision_color,
                        3.0f * stroke_width)));
                }
                else {
                    spdlog::warn("unexpected hazard entity");
                }
            }
        }

        collision_group = std::move(g);
    }

    // =========================
    // Combine
    // =========================
    SvgElement optionals("g"); 
    optionals.set("id", "optionals");

    if (options.highlight_cd_shapes) {
        StackStringBuilder<65> ss; 
        ss.append_float(stroke_width);
        ss.append(" ");
        ss.append_float(2.0f * stroke_width);
        highlight_cd_shape_group.add(to_svg(data_to_path(
            simple_polygon_data(*container.outer_cd), {
        {"fill", "none"},
        {"stroke-width", to_str(0.5f * stroke_width)},
        {"stroke", "black"},
        {"stroke-opacity", "0.3"},
        {"stroke-dasharray",ss.str()},
        {"stroke-linecap", "round"},
        {"stroke-linejoin", "round"}
            })));
        optionals.add(std::move(highlight_cd_shape_group));
    }

    if (options.surrogate)
        optionals.add(std::move(surrogate_group));

    if (qt_group)
        optionals.add(std::move(*qt_group));

    if (collision_group)
        optionals.add(std::move(*collision_group));

    SvgElement combined("g"); 

    combined.add(std::move(container_group))
        .add(std::move(items_group))
        .add(std::move(qz_group))
        .add(std::move(optionals))
        .add(std::move(label));

    return { std::move(combined), bbox };
}

// =========================
// layout_to_svg
// =========================
template <typename InstanceT>
inline Document layout_to_svg(
    const Layout& layout,
    const InstanceT& instance,
    const SvgDrawOptions& options,
    std::string_view title)
{
    // layout_to_svg_group returns (Group, Rect)
    auto [group, bbox] = layout_to_svg_group(layout, instance, options, title);

    Rect vbox = bbox.scale(1.1f);

    // Build viewBox string efficiently
    StackStringBuilder<160> ss;

    ss.append_float(vbox.x_min);
    ss.append_char(' ');
    ss.append_float(vbox.y_min);
    ss.append_char(' ');
    ss.append_float(vbox.width());
    ss.append_char(' ');
    ss.append_float(vbox.height());

    Document doc;
    doc.set("viewBox", ss.str());
    doc.add(std::move(group));

    return doc;
}

// =========================
// s_layout_to_svg
// =========================
template <typename InstanceT>
inline Document s_layout_to_svg(
    const LayoutSnapshot& s_layout,
    const InstanceT& instance,
    const SvgDrawOptions& options,
    std::string_view title)
{
    return layout_to_svg(Layout::from_snapshot(s_layout), instance, options, title);
}

// =========================
// transform_to_svg
// =========================
inline std::string transform_to_svg(const DTransformation& dt)
{
    StackStringBuilder<160> ss;
    ss.append("translate(");
    ss.append_float(dt.translation_x);
    ss.append_char(' ');
    ss.append_float(dt.translation_y);
    ss.append("), rotate(");
    ss.append_float(dt.rotation_deg());
    ss.append_char(')');

    return ss.str();
}