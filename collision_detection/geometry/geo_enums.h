#pragma once

#include <vector>
//#include <ostream>

// Position of a point or object relative to another
enum class GeoPosition {
    Exterior,
    Interior
};

// Possible relations between two geometric entities A and B
// A is GeoRelation to B
enum class GeoRelation {
    // A ∩ B ≠ ∅ and neither A ⊆ B nor B ⊆ A
    Intersecting,

    // A ⊆ B
    Enclosed,

    // B ⊆ A
    Surrounding,

    // A ∩ B = ∅
    Disjoint
};

// Allowed rotation configurations
class RotationRange {
public:
    enum class Kind {
        None,
        Continuous,
        Discrete
    };

    // --- Constructors -----------------------------------------------------

    static RotationRange none() noexcept {
        return RotationRange(Kind::None);
    }

    static RotationRange continuous() noexcept {
        return RotationRange(Kind::Continuous);
    }

    static RotationRange discrete(std::vector<float> values) {
        return RotationRange(std::move(values));
    }

    RotationRange() = default;

    // --- Observers ---------------------------------------------------------

    Kind kind() const noexcept { return kind_; }

    const std::vector<float>& values() const {
        return values_;
    }

    // --- Equality ----------------------------------------------------------

    bool operator==(const RotationRange& other) const noexcept {
        return kind_ == other.kind_ && values_ == other.values_;
    }

    bool operator!=(const RotationRange& other) const noexcept {
        return !(*this == other);
    }

private:
    explicit RotationRange(Kind k) noexcept
        : kind_(k) {
    }

    explicit RotationRange(std::vector<float> v)
        : kind_(Kind::Discrete), values_(std::move(v)) {
    }

    Kind kind_;
    std::vector<float> values_;
};