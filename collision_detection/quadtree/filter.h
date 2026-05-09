#pragma once

//#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "entities/placed_item.h"    //HazKey
#include "quadtree/hazard.h"        // Hazard, HazardEntity

// --------------------------------------------------
// HazardFilter (interface)
// --------------------------------------------------

class HazardFilter {
public:
    virtual ~HazardFilter() = default;

    /// Whether a hazard with the given key should be ignored
    virtual bool is_irrelevant(HazKey haz_key) const = 0;
};

// Deems hazards with specific HazKeys as irrelevant
class HazKeyFilter final : public HazardFilter {
public:
    std::unordered_set<HazKey> keys;

    HazKeyFilter() = default;

    explicit HazKeyFilter(std::unordered_set<HazKey> k)
        : keys(std::move(k)) {
    }

    template <typename It>
    static HazKeyFilter from_keys(It begin, It end) {
        return HazKeyFilter(std::unordered_set<HazKey>(begin, end));
    }

    /// Creates a filter that deems all inferior quality zones above or at a certain quality as irrelevant.
    static HazKeyFilter from_irrelevant_qzones(
        std::size_t required_quality,
        const SlotMap<HazKey, Hazard>& haz_map
    ) {
        std::unordered_set<HazKey> result;

        haz_map.for_each([&](HazKey key, const Hazard& haz) {
            if (const auto* q = haz.entity.get_quality())
            {
                if (q->quality < required_quality)
                    result.insert(key);
            }
            }); 
        return HazKeyFilter(std::move(result));
    }

    bool is_irrelevant(HazKey haz_key) const override {
        return keys.contains(haz_key);
    }
};

class HazKeySelfFilter final : public HazardFilter {
public:
    HazKey self;

    explicit HazKeySelfFilter(HazKey k) : self(k) {}

    /// Deems hazards induced by itself as irrelevant.
    bool is_irrelevant(HazKey hk) const override {
        return self == hk;
    }
};

class NoFilter final : public HazardFilter {
public:
    /// Deems no hazards as irrelevant.
    bool is_irrelevant(HazKey) const override {
        return false;
    }
};

/// Trait for structs that can track and store detected [`Hazard`]s
/// Used in 'collision collection' queries to avoid having to repeatedly check hazards induced by one that has already been detected.
class HazardCollector : public HazardFilter {
public:
    virtual ~HazardCollector() = default;

    virtual bool contains_key(HazKey hkey) const = 0;
    virtual void insert(HazKey hkey, HazardEntity entity) = 0;

    virtual void remove_by_key(HazKey hkey) = 0;
    virtual std::size_t len() const = 0;

    virtual bool contains_entity(const HazardEntity& entity) const = 0;

    virtual void remove_by_entity(const HazardEntity& entity) = 0; 

    virtual bool is_empty() const {
        return len() == 0;
    }

    virtual void for_each(std::function<void(HazKey, const HazardEntity&)> f) const = 0;

    // HazardFilter override 
    bool is_irrelevant(HazKey hkey) const override {
        return contains_key(hkey);
    }

};

class BasicHazardCollector final : public HazardCollector {
public:
    SecondaryMap<HazKey, HazardEntity> map;

    bool contains_entity(const HazardEntity& entity) const override{
        const auto& slots = map.raw_slots();
        for (std::size_t i = 0; i < slots.size(); ++i)
        {
            const auto& slot = slots[i];

            if (!slot.value)
                continue;

            const HazardEntity& e = *slot.value;
            if (e.matches(entity))
                return true;
        }
        return false;
    }

    void remove_by_entity(const HazardEntity& entity) override{
        const auto& slots = map.raw_slots();
        for (std::size_t i = 0; i < slots.size(); ++i)
        {
            const auto& slot = slots[i];
            if (!slot.value)
                continue;

            const HazardEntity& e = *slot.value;
            if (e.matches(entity)) {
                remove_by_key(HazKey{ static_cast<uint32_t>(i), slot.generation });
                return;
            }
        }
        throw std::runtime_error("HazardEntity not found in collector");
    }

    bool contains_key(HazKey hkey) const override {
        return map.contains_key(hkey);
    }

    void insert(HazKey hkey, HazardEntity entity) override {
        map.insert(hkey, std::move(entity));
    }

    void remove_by_key(HazKey hkey) override {
        map.remove(hkey);
    }

    std::size_t len() const override {
        return map.len();
    }

    void for_each(std::function<void(HazKey, const HazardEntity&)> f) const override {
        map.for_each(f);
    }

    void for_each_value(std::function<void(const HazardEntity&)> f) const {
        map.for_each_value(f);
    }

    /*auto keys() const {
        map.get_keys_view();
    }*/

    std::vector<const HazardEntity*> entities() const {
        std::vector<const HazardEntity*> result;
        result.reserve(map.len());
        for_each([&](HazKey, const HazardEntity& e) {
            result.push_back(&e);
            });
    }
    /*std::vector<const HazardEntity*> entities() const {
        map.get_entities();
    }*/
};
