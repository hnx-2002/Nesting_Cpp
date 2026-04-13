#pragma once

#include <vector>
#include <cstddef>
#include <algorithm>
#include <span>

#include "geometry/primitives.h"

class Transformation;

// maximum number of definable pole limits, increase if needed
constexpr std::size_t N_POLE_LIMITS = 3;

struct SPSurrogateConfig {
    std::array<std::pair<std::size_t, float>, N_POLE_LIMITS> n_pole_limits;
    std::size_t n_ff_poles = 0;
    std::size_t n_ff_piers = 0;
    //Limits on the number of poles to be generated at different coverage levels.
    //For example: [(100, 0.0), (20, 0.75), (10, 0.90)]:
    //While the coverage is below 75% the generation will stop at 100 poles.
    //If 75% coverage with 20 or more poles the generation will stop.
    //If 90% coverage with 10 or more poles the generation will stop.

    static SPSurrogateConfig none() {
        return SPSurrogateConfig{
            { { {0, 0.0f}, {0, 0.0f}, {0, 0.0f} } },//n_pole_limits
            0,//n_ff_poles
            0 //n_ff_piers
        };
    }

    bool operator==(const SPSurrogateConfig& other) const noexcept {
        for (std::size_t i = 0; i < N_POLE_LIMITS; ++i) {
            if (n_pole_limits[i].first != other.n_pole_limits[i].first)
                return false;
            if (n_pole_limits[i].second != other.n_pole_limits[i].second)
                return false;
        }
        return n_ff_poles == other.n_ff_poles && n_ff_piers == other.n_ff_piers;
    }
};

struct SPolygon;
struct PolygonWithHoles;
struct SPSurrogate {
    /// Set of surrogate poles
    std::vector<Circle> poles;

    /// Set of surrogate piers
    std::vector<Edge> piers;

    /// Indices of vertices forming convex hull
    std::vector<std::size_t> convex_hull_indices;

    /// Area of convex hull
    float convex_hull_area = 0.0f;

    /// Configuration
    SPSurrogateConfig config;

    /// Creates a new [`SPSurrogate`] from a [`SPolygon`] and a configuration.
    //static std::expected<SPSurrogate, std::string>
    //static SPSurrogate create(const SPolygon& simple_poly, const SPSurrogateConfig& cfg) {
    SPSurrogate(const SPolygon&, const SPSurrogateConfig&);
    
    /// Creates a new [`SPSurrogate`] from a [`PolygonWithHoles`] and a configuration.
    //static std::expected<SPSurrogate, std::string>
    //static SPSurrogate create(const PolygonWithHoles& poly, const SPSurrogateConfig& cfg) {
    SPSurrogate(const PolygonWithHoles&, const SPSurrogateConfig&);

    /// Fail-fast poles
    /*[[nodiscard]]
    std::vector<Circle> ff_poles() const {
        const std::size_t n =
            std::min(config.n_ff_poles, poles.size());

        return std::vector<Circle>(poles.begin(), poles.begin() + n);
    }*/
    [[nodiscard]]
    std::span<const Circle> ff_poles() const noexcept {
        const std::size_t n =
            std::min(config.n_ff_poles, poles.size());

        return std::span<const Circle>(poles.data(), n);
    }

    /// Fail-fast piers
    /*const std::vector<Edge>& ff_piers() const;*/

    /// Transform in place
    SPSurrogate& transform(const Transformation& t) noexcept {
        //destructuring pattern used to ensure that the code is updated accordingly when the struct changes
        for (Circle& c : poles)
            c.transform(t);

        for (Edge& e : piers)
            e.transform(t);

        return *this;
    }

    /// Transform from reference
    SPSurrogate& transform_from(const SPSurrogate& reference,
        const Transformation& t) noexcept {
#ifdef DEBUG
        assert(poles.size() == reference.poles.size());
        assert(piers.size() == reference.piers.size());
#endif

        for (std::size_t i = 0; i < poles.size(); ++i) {
            poles[i].transform_from(reference.poles[i], t);
        }

        for (std::size_t i = 0; i < piers.size(); ++i) {
            piers[i].transform_from(reference.piers[i], t);
        }

        return *this;
    }
};