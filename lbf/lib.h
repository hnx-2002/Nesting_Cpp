#pragma once

#include <chrono>
#include <iostream>
#include <string>
#include <vector>
#include <cmath>
#include <sstream>
#include <iomanip>

// 1. Feature-based SIMD configuration
#ifdef FEATURE_SIMD
#include <immintrin.h> // For x86 (SSE, AVX, AVX-512), or pass flag /arch:AVX2
#endif

// 2. Mutually Exclusive Feature Check 
#if defined(FEATURE_LIVE_SVG) && defined(FEATURE_ONLY_FINAL_SVG)
#error "The features `live_svg` and `only_final_svg` are mutually exclusive."
#endif

#ifdef FEATURE_LIVE_SVG
constexpr bool EXPORT_LIVE_SVG = true;
#else
constexpr bool EXPORT_LIVE_SVG = false;
#endif

#ifdef FEATURE_ONLY_FINAL_SVG
constexpr bool EXPORT_ONLY_FINAL_SVG = true;
#else
constexpr bool EXPORT_ONLY_FINAL_SVG = false;
#endif

// 4. LazyLock EPOCH 
// In C++, static local variables are initialized thread-safely on first call.
inline std::chrono::steady_clock::time_point get_epoch() {
    static const auto epoch = std::chrono::steady_clock::now();
    return epoch;
}

// Define Precision types
struct Precision {
    enum Type { Significance, Decimal };
    Type type;
    int value;

    static Precision Signif(int n) { return { Type::Significance, n }; }
};

// Define Scales types
struct Scales {
    std::vector<std::string> suffixes;

    static Scales short_scale() {
        // Short scale: empty, kilo, mega, billion, trillion...
        return { {"", "k", "M", "B", "T", "P", "E"} };
    }
};

// 5. Formatter Setup
class Formatter {
private:
    Scales m_scales = Scales::short_scale();
    Precision m_precision = Precision::Signif(3);

public:
    Formatter() = default;

    // Builder Pattern: returns reference to self
    Formatter& scales(Scales s) {
        m_scales = std::move(s);
        return *this;
    }

    Formatter& precision(Precision p) {
        m_precision = p;
        return *this;
    }

    std::string format(double value) const {
        if (value == 0) return "0";

        // Determine the magnitude for the scale
        double abs_val = std::abs(value);
        int scale_index = 0;

        if (abs_val >= 1.0) {
            scale_index = static_cast<int>(std::log10(abs_val) / 3.0);
            scale_index = std::min(scale_index, static_cast<int>(m_scales.suffixes.size() - 1));
        }

        double scaled_value = value / std::pow(1000.0, scale_index);

        std::ostringstream out;
        if (m_precision.type == Precision::Type::Significance) {
            out << std::setprecision(m_precision.value) << scaled_value;
        }
        else {
            out << std::fixed << std::setprecision(m_precision.value) << scaled_value;
        }

        out << m_scales.suffixes[scale_index];
        return out.str();
    }
};

inline const Formatter& get_fmt() {
    // Initialized only once per thread
    thread_local static const Formatter instance = [] {
        return Formatter().scales(Scales::short_scale())
            .precision(Precision::Signif(3));
        }();
    return instance;
}