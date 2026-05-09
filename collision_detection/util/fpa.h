#pragma once

#include <cmath>
#include <compare>
#include <iostream>

#pragma once
#include <cmath>
#include <compare>
#include <iostream>
#include <bit>      // Required for std::bit_cast (C++20)
#include <cstdint>  // Required for int32_t

struct FPA {
    float value;

    // Default constructors
    constexpr FPA() noexcept : value(0.0f) {}
    constexpr explicit FPA(float v) noexcept : value(v) {}

    // Implicit conversion from arithmetic types
    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>>>
    constexpr FPA(T v) noexcept : value(static_cast<float>(v)) {}

    // 2 ULP Approximate Equality
    friend bool operator==(const FPA& a, const FPA& b) noexcept {
        // 1. Standard equality handles +0.0 == -0.0 and infinities
        if (a.value == b.value) return true;

        // 2. NaNs are never equal
        if (std::isnan(a.value) || std::isnan(b.value)) return false;

        // 3. Bit-cast to integer to measure ULP distance
        // We use a helper to convert float bits to a comparable integer format
        auto to_lexical_int = [](float f) -> int32_t {
            int32_t i = std::bit_cast<int32_t>(f);
            // If negative, convert to sign-magnitude or biased representation 
            // to make it lexicographically continuous with positive numbers
            if (i < 0) i = 0x80000000u - i;
            return i;
            };

        int32_t a_int = to_lexical_int(a.value);
        int32_t b_int = to_lexical_int(b.value);

        // Check if they are within 2 ULPs
        return std::abs(a_int - b_int) <= 2;
    }

    // Relational operators remain the same, relying on the new operator==
    friend bool operator<(const FPA& a, const FPA& b) noexcept {
        return !(a == b) && (a.value < b.value);
    }

    friend bool operator>(const FPA& a, const FPA& b) noexcept {
        return !(a == b) && (a.value > b.value);
    }

    friend bool operator<=(FPA a, FPA b) noexcept { return (a < b) || (a == b); }
    friend bool operator>=(FPA a, FPA b) noexcept { return (a > b) || (a == b); }

    // C++20 Three-way comparison
    friend std::partial_ordering operator<=>(const FPA& a, const FPA& b) noexcept {
        if (a == b) return std::partial_ordering::equivalent;
        if (a.value < b.value) return std::partial_ordering::less;
        if (a.value > b.value) return std::partial_ordering::greater;
        return std::partial_ordering::unordered;
    }

    friend std::ostream& operator<<(std::ostream& os, const FPA& f) {
        return os << f.value;
    }
};