#pragma once

#include <cmath>
#include <compare>
#include <iostream>

struct FPA {
    float value;

    // tolerance (can be tuned)
    static constexpr float epsilon = 1e-7f;

    // constructors
    constexpr FPA() noexcept : value(0.0f) {}
    constexpr explicit FPA(float v) noexcept : value(v) {}

    // implicit conversion from arithmetic types
    template <typename T,
        typename = std::enable_if_t<std::is_arithmetic_v<T>>>
    constexpr FPA(T v) noexcept : value(static_cast<float>(v)) {}

    // approximate equality
    friend bool operator==(const FPA& a, const FPA& b) noexcept {
        return std::fabs(a.value - b.value) <= epsilon;
    }

    // strict ordering with approximate equality folded into ==
    friend bool operator<(const FPA& a, const FPA& b) noexcept {
        if (a == b) {
            return false;
        }
        return a.value < b.value;
    }

    // strict ordering with approximate equality folded into ==
    friend bool operator>(const FPA& a, const FPA& b) noexcept {
        if (a == b) {
            return false;
        }
        return a.value > b.value;
    }

    friend bool operator<=(FPA a, FPA b) noexcept {
        return (a < b) || (a == b);
    }

    friend bool operator>=(FPA a, FPA b) noexcept {
        return (a > b) || (a == b);
    }

    // optional (C++20)
    /*friend std::partial_ordering operator<=>(const FPA& a, const FPA& b) noexcept {
        if (a == b) {
            return std::partial_ordering::equivalent;
        }
        if (a.value < b.value) {
            return std::partial_ordering::less;
        }
        if (a.value > b.value) {
            return std::partial_ordering::greater;
        }
        return std::partial_ordering::unordered;
    }*/

    // stream output (Display equivalent)
    friend std::ostream& operator<<(std::ostream& os, const FPA& f) {
        return os << f.value;
    }
};