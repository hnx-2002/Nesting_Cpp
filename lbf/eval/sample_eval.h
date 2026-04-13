#pragma once

#include <cstddef>
#include <cmath>

#include "util/fpa.h"

class SampleEval {
public:
    enum class Tag : uint8_t {
        Clear = 0,
        Collision = 1,
        Invalid = 2
    };
private:
    float m_loss;
    Tag m_tag;

    // Internal constructor for efficiency
    constexpr SampleEval(Tag tag, float loss) : m_loss(loss), m_tag(tag) {}

public:
    // ---- Factory helpers (Now constexpr for performance)
    static constexpr SampleEval Clear(float loss) {
        return SampleEval(Tag::Clear, loss);
    }

    static constexpr SampleEval Collision(float loss) {
        return SampleEval(Tag::Collision, loss);
    }

    static constexpr SampleEval Invalid() {
        return SampleEval(Tag::Invalid, 0.0f);
    }

    // Default constructor
    constexpr SampleEval() : m_loss(0.0f), m_tag(Tag::Invalid) {}

    // ---- Accessors
    Tag tag() const { return m_tag; }
    float loss() const { return m_loss; }

    bool is_clear() const { return m_tag == Tag::Clear; }
    bool is_collision() const { return m_tag == Tag::Collision; }
    bool is_invalid() const { return m_tag == Tag::Invalid; }

    // ---- Comparison Operators
    friend bool operator==(const SampleEval& a, const SampleEval& b) {
        if (a.m_tag != b.m_tag) return false;
        if (a.m_tag == Tag::Invalid) return true; // Both are invalid
        return FPA(a.m_loss) == FPA(b.m_loss);
    }

    friend bool operator!=(const SampleEval& a, const SampleEval& b) { return !(a == b); }

    friend bool operator<(const SampleEval& a, const SampleEval& b) {
        if (a.m_tag == Tag::Invalid) return false;
        // Different tags: Compare by rank (Clear < Collision < Invalid)
        if (a.m_tag != b.m_tag) {
            return static_cast<uint8_t>(a.m_tag) < static_cast<uint8_t>(b.m_tag);
        }
        // Same tag: Compare loss (except for Invalid)
        return FPA(a.m_loss) < FPA(b.m_loss);
    }
    // Re-use < for other operators to keep logic centralized
    friend bool operator>(const SampleEval& a, const SampleEval& b) { return b < a; }
    friend bool operator<=(const SampleEval& a, const SampleEval& b) { return !(b < a); }
    friend bool operator>=(const SampleEval& a, const SampleEval& b) { return !(a < b); }
};

// --------------------------------------------
// SampleEvaluator interface
// --------------------------------------------
//class SampleEvaluator {
//public:
//    virtual ~SampleEvaluator() = default;
//
//    virtual SampleEval evaluate_sample(
//        const DTransformation& dt,
//        const std::optional<SampleEval>& upper_bound) = 0;
//
//    virtual std::size_t n_evals() const = 0;
//};