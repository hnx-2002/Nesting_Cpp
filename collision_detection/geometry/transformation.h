#pragma once

#include <cmath>
#include <cassert>
#include <numbers>
#include <ostream>

class Transformation {
public:
    using scalar = float;

    scalar c;   // cosθ
    scalar s;   // sinθ
    scalar tx;
    scalar ty;

    /*private:
    static inline void assert_finite(scalar v) noexcept {
#ifndef NDEBUG
        assert(std::isfinite(v));
#endif
    }*/

public:
    /* ===============================
        Constructors
        =============================== */

        /// Identity transformation
    constexpr Transformation() noexcept
        : c(1.0f), s(0.0f), tx(0.0f), ty(0.0f) {
    }

    constexpr Transformation(scalar cos_,
        scalar sin_,
        scalar x,
        scalar y) noexcept
        : c(cos_), s(sin_), tx(x), ty(y) {
    }

    static Transformation from_rotation(scalar angle) noexcept {
        //assert_finite(angle);
        return Transformation(std::cos(angle),
            std::sin(angle),
            0.0f, 0.0f);
    }

    static Transformation from_translation(scalar x,
        scalar y) noexcept {
        /*assert_finite(x);
        assert_finite(y);*/
        return Transformation(1.0f, 0.0f, x, y);
    }

    static Transformation from_rot_transl(scalar angle, scalar x, scalar y) noexcept {
        return Transformation(std::cos(angle), std::sin(angle),
            x, y);
    }

    Transformation rotate(scalar angle) const noexcept {
        //assert_finite(angle);
        scalar ac = std::cos(angle);
        scalar as = std::sin(angle);
        scalar new_c = ac * c - as * s;
        scalar new_s = as * c + s * ac;
        scalar new_tx = ac * tx - as * ty;
        scalar new_ty = as * tx + ac * ty;
        return Transformation(new_c, new_s, new_tx, new_ty);
    }

    Transformation translate(scalar x, scalar y) const noexcept {
        scalar new_tx = tx + x;
        scalar new_ty = ty + y;
        return Transformation(c, s, new_tx, new_ty);
    }

    Transformation& inverse() noexcept
    {
        s = -s;
        scalar new_tx = -c * tx + s * ty;
        scalar new_ty = -s * tx - c * ty;
        tx = new_tx;
        ty = new_ty;
        return *this;
    }

    /*Transformation transform(const Transformation& rhs) const {
        return Transformation(
            c * rhs.c - s * rhs.s,
            s * rhs.c + c * rhs.s,
            tx + c * rhs.tx - s * rhs.ty,
            ty + s * rhs.tx + c * rhs.ty
        );
    }*/

    Transformation& transform(const Transformation& t) {

        scalar new_c = c * t.c - s * t.s;
        scalar new_s = s * t.c + c * t.s;
        scalar new_tx = t.tx + t.c * tx - t.s * ty;
        scalar new_ty = t.ty + t.s * tx + t.c * ty;
        c = new_c;
        s = new_s;
        tx = new_tx;
        ty = new_ty;
        return *this;
    }


    /* ===============================
        Queries
        =============================== */

    bool is_empty() const noexcept {
        return c == 1.0f && s == 0.0f && tx == 0.0f && ty == 0.0f;
    }
};

/*
    Proper rigid transformation:
    rotation (radians) + translation (x, y)
*/

class DTransformation {
public:

    float rotation;          // radians
    float translation_x;
    float translation_y;

    /* ===============================
        Constructors
        =============================== */

    constexpr DTransformation() noexcept : rotation(0.0f), translation_x(0.0f), translation_y(0.0f) {
    }

    DTransformation(float r, float tx, float ty)
        : rotation(r), translation_x(tx), translation_y(ty) {
        assert_finite(rotation);
        assert_finite(tx);
        assert_finite(ty);
    }

    float rotation_deg() const noexcept {
        return rotation * RAD_TO_DEG;
    }

    Transformation compose() const noexcept {
        return Transformation::from_rot_transl(rotation, translation_x, translation_y);
    }

    static DTransformation decompose(const Transformation& t) noexcept
    {
        float angle = std::atan2(t.s, t.c);
        return DTransformation(angle, t.tx, t.ty);
    }

    /* ===============================
        Equality / hashing semantics
        =============================== */

    bool operator==(const DTransformation& other) const noexcept {
        return rotation == other.rotation &&
            translation_x == other.translation_x &&
            translation_y == other.translation_y;
    }

    bool operator!=(const DTransformation& other) const noexcept {
        return !(*this == other);
    }

    friend DTransformation operator+(DTransformation lhs, DTransformation rhs) {
        lhs.rotation += rhs.rotation;
        lhs.translation_x += rhs.translation_x;
        lhs.translation_y += rhs.translation_y;
        return lhs;
    }

    friend DTransformation operator-(DTransformation lhs, DTransformation rhs) {
        lhs.rotation -= rhs.rotation;
        lhs.translation_x -= rhs.translation_x;
        lhs.translation_y -= rhs.translation_y;
        return lhs;
    }

    // Normalizes rotation to [0, 2π)
    static float normalize_rotation(float r) noexcept {
        float v = std::fmod(r, TWO_PI);
        return (v < 0) ? v + TWO_PI : v;
    }

private:
    static constexpr float TWO_PI = 2.0 * std::numbers::pi_v<float>;

    static constexpr float RAD_TO_DEG = 180.0 / std::numbers::pi_v<float>;
    static inline void assert_finite(float v) noexcept {
#ifndef NDEBUG
        assert(std::isfinite(v));
#endif
    }
};

    /* ===============================
        Stream output
        =============================== */

inline std::ostream& operator<<(std::ostream& os, const DTransformation& d) {
    os << "r: "
        << (d.rotation * 180.0f / std::numbers::pi_v<float>)
        << "°, t: ("
        << d.translation_x << ", "
        << d.translation_y << ")";
    return os;
}

