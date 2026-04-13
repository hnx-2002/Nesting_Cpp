#pragma once

#include <vector>

#include "entities/instance.h"
#include "entities/layout.h"
#include "geometry/transformation.h"
#include "io/ext_repr.h"

// Converts internal transformation ¡ú external transformation
inline DTransformation int_to_ext_transformation(
    const DTransformation& int_transf,
    const DTransformation& pre_transf)
{
    return DTransformation::decompose(
        pre_transf.compose().transform(int_transf.compose()));
}

// Export layout snapshot
ExtLayout export_layout_snapshot(
    const LayoutSnapshot& layout,
    const Instance& instance)
{
    std::vector<ExtPlacedItem> ext_placed_items;
    ext_placed_items.reserve(layout.placed_items.size());
    const auto& slots = layout.placed_items.raw_slots();
    for (std::size_t i = 0; i < slots.size(); ++i)
    {
        const auto& slot = slots[i];
        if (!slot.value)
            continue;
        const PlacedItem& pi = *slot.value;
        const auto& item = instance.item(pi.item_id);
        ext_placed_items.emplace_back(
            static_cast<uint64_t>(pi.item_id),
            ExtTransformation(int_to_ext_transformation(
                pi.d_transf,
                item.shape_orig->pre_transform))
        );
    }

    return ExtLayout{
        static_cast<uint64_t>(layout.container.id),
        std::move(ext_placed_items),
        layout.density()
    };
}