#include <vector>
#include <algorithm>
#include <cassert>
#include <optional>
#include <iterator>
#include <functional>

#include "quadtree/qt_hazard.h"
#include "quadtree/hazard.h"
#include "quadtree/filter.h"

/// Vector of `QTHazard`s, which always remains sorted by presence.
/// This is a performance optimization to be able to quickly return the "strongest" hazard
/// Strongest meaning the highest [`QTHazPresence`] (`Entire` > `Partial` > `None`)
class QTHazardVec {
private:
    std::vector<QTHazard> hazards;
    size_t n_active_edges; // Number of edges from active hazards in the vector

public:
    // Constructor (default)
    QTHazardVec() : n_active_edges(0) {}

    // Add a hazard to the vector
    void add(const QTHazard& haz) {
#ifndef NDEBUG
        // Assert that the hazard is not of type `None`
        assert(!haz.presence.is_none());

        // Ensure no duplicate hazard with the same entity or key
        auto duplicate = std::find_if(hazards.begin(), hazards.end(),
            [&haz](const QTHazard& other) {
                return other.entity.matches(haz.entity) || other.hkey == haz.hkey;
            });
        assert(duplicate == hazards.end() && "More than one hazard from the same entity or key in the vector!");
#endif
        // Insert the hazard while maintaining order by descending strength
        auto pos = std::lower_bound(hazards.begin(), hazards.end(), haz, order_by_descending_strength);
        n_active_edges += haz.n_edges();
        hazards.insert(pos, haz);
    }

    // Remove a hazard by its HazKey
    std::optional<QTHazard> remove(const HazKey& hkey) {
        auto pos = std::find_if(hazards.begin(), hazards.end(), [&hkey](const QTHazard& haz) {
            return haz.hkey == hkey;
            });

        if (pos != hazards.end()) {
            QTHazard haz = *pos;
            hazards.erase(pos);
            n_active_edges -= haz.n_edges();
            return haz;
        }
        else {
            return std::nullopt;
        }
    }

    // Get the strongest hazard, ignoring irrelevant ones
    const QTHazard* strongest(const HazardFilter& filter) const {
#ifndef NDEBUG
        assert(assert_caches_correct());
#endif
        for (const auto& hz : hazards) {
            if (!filter.is_irrelevant(hz.hkey)) {
                return &hz;
            }
        }
        return nullptr;
    }

    // Check if the vector is empty
    bool is_empty() const {
        return hazards.empty();
    }

    // Get the length of the vector
    std::size_t len() const {
        return hazards.size();
    }

    // Check if there are no partial hazards
    bool no_partial_hazards() const {
        return std::none_of(hazards.begin(), hazards.end(), [](const QTHazard& hz) {
            return hz.presence.is_partial();
            });
    }

    // Iterator to traverse hazards
    auto begin() const { return hazards.begin(); }
    auto end()   const { return hazards.end(); }

    // Get the number of active edges
    std::size_t get_n_active_edges() const {
#ifndef NDEBUG
        assert(assert_caches_correct());
#endif
        return n_active_edges;
    }

private:
    // Comparison function to sort hazards by descending strength (presence: Entire > Partial > None)
    static bool order_by_descending_strength(const QTHazard& qth1, const QTHazard& qth2) {
        auto qth_presence_sortkey = [](const QTHazard& qth) {
            switch (qth.presence.kind()) {
            case QTHazPresence::Type::None: return 0;
            case QTHazPresence::Type::Partial: return 1;
            case QTHazPresence::Type::Entire: return 2;
            }
            return -1; // Default fallback
            };

        // Sort by presence (Entire > Partial > None)
        return qth_presence_sortkey(qth1) > qth_presence_sortkey(qth2);
    }

    // Assertion to ensure the vector is sorted and active edges count is correct
    bool assert_caches_correct() const {
        if (!std::is_sorted(hazards.begin(), hazards.end(), order_by_descending_strength))
            return false;
        std::size_t sum_edges = 0;
        for (const auto& hz : hazards) {
            sum_edges += hz.n_edges();
        }
        if (sum_edges != n_active_edges) {
            return false;
        }
        return true;
    }
};