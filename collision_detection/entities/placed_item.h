#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>
#include <optional>
#include <stdexcept>
//#include <utility>
//#include <ranges>
//#include <functional>
#include <limits>

#include "entities/item.h"
#include "geometry/transformation.h"
#include "geometry/polygon_holes.h"

/// Unique key for each PlacedItem in a layout

template<typename Tag>
struct SlotKey {
    uint32_t index{ 0xFFFFFFFF };
    uint32_t generation{ 0 };

    // Pack into 64 bits for single-instruction comparison
    uint64_t packed() const noexcept {
        return (static_cast<uint64_t>(generation) << 32) | index;
    }

    friend bool operator==(const SlotKey& a, const SlotKey& b) noexcept {
        //return a.index == b.index &&
        //    a.generation == b.generation;
        return a.packed() == b.packed();
    }

    friend bool operator!=(const SlotKey& a, const SlotKey& b) noexcept {
        return !(a == b);
    }

    bool is_valid() const noexcept { return index != 0xFFFFFFFF; }
};

namespace std {
    template<typename Tag>
    struct hash<SlotKey<Tag>> {
        std::size_t operator()(const SlotKey<Tag>& k) const noexcept {
            std::size_t h1 = std::hash<std::size_t>{}(k.index);
            std::size_t h2 = std::hash<std::size_t>{}(k.generation);
            return h1 ^ (h2 << 1);
        }
    };
}
struct PlacedItemTag {};
struct LayoutTag {};
struct HazardTag {};

using PItemKey = SlotKey<PlacedItemTag>;

/// Key to identify hazards inside the CDE.
using HazKey = SlotKey<HazardTag>;

template<typename Key, typename T>
class SlotMap {
private:
    static constexpr uint32_t npos = (std::numeric_limits<uint32_t>::max)();

public:
    struct Slot {
        std::optional<T> value;
        uint32_t generation{ 0 };
        uint32_t next_free;// { std::numeric_limits<std::size_t>::max() };

        Slot() : value(std::nullopt), generation(0), next_free(npos) {}

        Slot(T v, uint32_t gen = 0)
            : value(std::move(v)), generation(gen), next_free(npos) {
        }
    };
private:
    std::vector<Slot> slots;
    //std::vector<std::size_t> free_list;
    uint32_t free_head = npos;

public:
    Key insert(T item) {
        if (free_head != npos) {//
            uint32_t index = free_head;//free_list.back();
            //free_list.pop_back();
            Slot& slot = slots[index];

            free_head = slot.next_free;
            slots[index].value = std::move(item);
            return { index, slots[index].generation };
        }

        slots.emplace_back(std::move(item), 0);
        return { static_cast<uint32_t>(slots.size()) - 1, 0 };
    }

    void emplace(Key k, T item) {
        if (k.index >= slots.size())
            throw std::runtime_error("Invalid key index");
        slots[k.index].value = std::move(item);
        slots[k.index].generation = k.generation;
    }

    T remove(Key key) {
        if (key.index >= slots.size())
            throw std::runtime_error("Invalid key index");
        Slot& slot = slots[key.index];

        if (slot.generation != key.generation || !slot.value)
            throw std::runtime_error("Invalid key");

        T item = std::move(*slot.value);
        slot.value.reset();
        slot.generation++;              // invalidate old keys
        slot.next_free = free_head;
        free_head = key.index;//free_list.push_back(key.index);

        return item;
    }

    T* get(Key key) noexcept {
        if (key.index >= slots.size())
            return nullptr;
        Slot& slot = slots[key.index];
        if (slot.generation != key.generation)
            return nullptr;
        return slot.value ? &(*slot.value) : nullptr;
    }

    const T* get(Key key) const noexcept
    {
        if (key.index >= slots.size())
            return nullptr;
        const Slot& slot = slots[key.index];
        if (slot.generation != key.generation)
            return nullptr;
        return slot.value ? &(*slot.value) : nullptr;
    }

    bool is_empty() const {
        return slots.empty();
    }

    const std::vector<Slot>& raw_slots() const noexcept {
        return slots;
    }

    std::vector<Slot>& raw_slots() noexcept {
        return slots;
    }

    std::size_t slot_count() const { return slots.size(); }

    std::size_t size() const
    {
        std::size_t count = 0;

        for (const Slot& s : slots)
            if (s.value)
                count++;

        return count;
    }

    const T* get_by_index(std::size_t i) const {
        if (i >= slots.size() || !slots[i].value)
            return nullptr;
        return &(*slots[i].value);
    }

    /*auto begin() { return slots.begin(); }
    auto end() { return slots.end(); }*/

    uint32_t generation_at(std::size_t i) const {
        return slots[i].generation;
    }

    template<typename Func>
    void for_each(Func&& f) const {
        for (std::size_t i = 0; i < slots.size(); ++i) {
            const Slot& slot = slots[i];
            if (slot.value) {
                f(Key{ static_cast<uint32_t>(i), slot.generation }, *slot.value);
            }
        }
    }

    template<typename Func>
    void for_each(Func&& f) {
        for (std::size_t i = 0; i < slots.size(); ++i) {
            Slot& slot = slots[i];
            if (slot.value) {
                f(Key{ static_cast<uint32_t>(i), slot.generation }, *slot.value);
            }
        }
    }

    template<typename Func>
    void for_each_value(Func&& f) const {
        for (std::size_t i = 0; i < slots.size(); ++i) {
            if (slots[i].value) {
                f(*slots[i].value);
            }
        }
    }

    template<typename Func>
    void for_each_key(Func&& f) {
        for (std::size_t i = 0; i < slots.size(); ++i) {
            Slot& slot = slots[i];
            if (slot.value) {
                f(Key{ static_cast<uint32_t>(i), slot.generation });
            }
        }
    }

    template<typename Func>
    void for_each_key(Func&& f) const {
        for (std::size_t i = 0; i < slots.size(); ++i) {
            Slot& slot = slots[i];
            if (slot.value) {
                f(Key{ static_cast<uint32_t>(i), slot.generation });
            }
        }
    }

    template<typename Func>
    void for_each_early(Func&& f) const {
        for (std::size_t i = 0; i < slots.size(); ++i) {
            const Slot& slot = slots[i];
            if (slot.value) {
                if(!f(Key{ static_cast<uint32_t>(i), slot.generation }, *slot.value)) break;
            }
        }
    }
};

template<typename Key, typename T>
class SecondaryMap {
    struct SecondarySlot {
        std::optional<T> value;
        uint32_t generation{ 0 };
    };

    std::vector<SecondarySlot> slots;
    std::size_t count{ 0 };

public:
    void insert(Key key, T value) {
        if (key.index >= slots.size()) {
            slots.resize(key.index + 1);
        }
        slots[key.index] = { std::move(value), key.generation };
        count++;
    }

    const T* get(Key key) const noexcept
    {
        if (key.index >= slots.size())
            return nullptr;
        const SecondarySlot& slot = slots[key.index];
        if (slot.generation != key.generation)
            return nullptr;
        return slot.value ? &(*slot.value) : nullptr;
    }

    bool contains_key(Key key) const {
        if (key.index >= slots.size()) return false;
        return slots[key.index].generation == key.generation && slots[key.index].value.has_value();
    }

    bool is_empty() const {
        return count == 0;
    }

    void remove(Key key) {
        if (contains_key(key)) {
            slots[key.index].value.reset();
            count--;
        }
    }

    void erase(Key key) {
        slots[key.index].value.reset();
        count--;
    }

    std::size_t len() const { return count; }

    const std::vector<SecondarySlot>& raw_slots() const noexcept {
        return slots;
    }

    // Helper for the iterator/for_each logic
    template<typename Func>
    void for_each(Func f) const {
        for (std::size_t i = 0; i < slots.size(); ++i) {
            if (slots[i].value) {
                f(Key{ static_cast<uint32_t>(i), slots[i].generation }, *slots[i].value);
            }
        }
    }

    template<typename Func>
    void for_each_value(Func f) const {
        for (std::size_t i = 0; i < slots.size(); ++i) {
            if (slots[i].value) {
                f(*slots[i].value);
            }
        }
    }

    void with_capacity(std::size_t cap) {
        slots.reserve(cap);
    }

    void clear() {
        slots.clear();
        count = 0;
    }

    //auto get_keys_view() const {
    //    return slots
    //        | std::views::enumerate // Gives (index, slot)
    //        | std::views::filter([](const auto& pair) {
    //        return std::get<1>(pair).value.has_value();
    //            })
    //        | std::views::transform([](const auto& pair) {
    //        auto [i, slot] = pair;
    //        return Key{ static_cast<std::size_t>(i), slot.generation };
    //            });
    //}

    /*std::vector<const T*> get_entities() const {
        std::vector<const T*> result;
        result.reserve(len());
        for (const auto& s : map.slots) {
            if (s.value) {
                result.push_back(&(*s.value));
            }
        }
        return result;
    }*/
};

template<typename Key, typename T>
class DenseSlotMap {
    static constexpr uint32_t npos = 0xFFFFFFFF;

    struct Slot {
        uint32_t generation = 0;
        uint32_t dense_index = npos; // If free, this stores the 'next_free' index
    };

    // The Indirection layer (Sparse)
    std::vector<Slot> slots;
    uint32_t free_head = npos;

    // The Data layer (Dense)
    std::vector<T> data;
    std::vector<uint32_t> reverse_map; // Maps dense_index -> slots_index

public:
    Key insert(T item) {
        uint32_t slot_idx;

        if (free_head != npos) {
            slot_idx = free_head;
            free_head = slots[slot_idx].dense_index;
        }
        else {
            slot_idx = static_cast<uint32_t>(slots.size());
            slots.emplace_back();
        }

        // Setup the slot to point to the end of the dense data
        slots[slot_idx].dense_index = static_cast<uint32_t>(data.size());

        // Add the data and the back-link
        data.push_back(std::move(item));
        reverse_map.push_back(slot_idx);

        return { slot_idx, slots[slot_idx].generation };
    }

    bool remove(Key key) {
        if (key.index >= slots.size()) return false;

        Slot& slot = slots[key.index];
        if (slot.generation != key.generation || slot.dense_index == npos) {
            return false;
        }

        uint32_t index_to_remove = slot.dense_index;
        uint32_t last_index = static_cast<uint32_t>(data.size() - 1);

        // --- Swap and Pop Logic ---
        // If the item isn't the last one, move the last item into the hole
        if (index_to_remove != last_index) {
            data[index_to_remove] = std::move(data[last_index]);

            // Update the back-link for the moved item
            uint32_t moved_slot_idx = reverse_map[last_index];
            slots[moved_slot_idx].dense_index = index_to_remove;
            reverse_map[index_to_remove] = moved_slot_idx;
        }

        data.pop_back();
        reverse_map.pop_back();

        // Invalidate current slot and add to freelist
        slot.generation++;
        slot.dense_index = free_head;
        free_head = key.index;

        return true;
    }

    T* get(Key key) noexcept {
        if (key.index < slots.size()) {
            const Slot& s = slots[key.index];
            if (s.generation == key.generation && s.dense_index != npos) {
                return &data[s.dense_index];
            }
        }
        return nullptr;
    }

    // O(1) Size
    size_t size() const noexcept { return data.size(); }

    // Lightning fast iteration (Zero holes, Zero branches)
    template<typename Func>
    void for_each_value(Func&& f) {
        for (auto& item : data) {
            f(item);
        }
    }

    // Access raw data for bulk geometric operations
    T* raw_data() noexcept { return data.data(); }
    const T* raw_data() const noexcept { return data.data(); }

    void reserve(size_t n) {
        slots.reserve(n);
        data.reserve(n);
        reverse_map.reserve(n);
    }
};

/// Represents an Item that has been placed in a Layout
class PlacedItem {
public:
    /// ID of the type of Item that was placed
    std::size_t item_id;

    /// The transformation that was applied to the Item before it was placed
    DTransformation d_transf;

    /// The shape of the Item after it has been transformed and placed
    //SPolygon shape;
    PolygonWithHoles shape;

    bool is_nested = false;
    std::optional<PItemKey> parent_key = std::nullopt; // Link to the item whose hole it is in
    std::vector<PItemKey> nested_children; // Keys of items inside holes

public:
    PlacedItem(const Item& item, const DTransformation& d_transf)
        : item_id(item.id),
        d_transf(d_transf),
        shape(
            item.shape_cd->transform_clone(d_transf.compose())
        )
    {
    }
};