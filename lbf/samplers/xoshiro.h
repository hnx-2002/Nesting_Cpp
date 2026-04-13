#pragma once
#include <cstdint>
#include <array>
#include <bit>
#include <random>

class Xoshiro256PlusPlus {
public:
    //Ensure the generator is never in an all-zero state.
    Xoshiro256PlusPlus() : Xoshiro256PlusPlus(0x123456789ABCDEF0ULL) {}

    explicit constexpr Xoshiro256PlusPlus(uint64_t seed) noexcept {
        seed_from_u64(seed);
    }

    // ---- SplitMix64 seeding (recommended by authors)
    constexpr void seed_from_u64(uint64_t seed) noexcept {
        uint64_t x = seed;
        for (int i = 0; i < 4; ++i) {
            s[i] = splitmix64(x);
        }
    }

    // ---- Core RNG
    constexpr uint64_t next() noexcept {
        const uint64_t result = std::rotl(s[0] + s[3], 23) + s[0];

        const uint64_t t = s[1] << 17;

        s[2] ^= s[0];
        s[3] ^= s[1];
        s[1] ^= s[2];
        s[0] ^= s[3];

        s[2] ^= t;

        s[3] = std::rotl(s[3], 45);

        return result;
    }
    using result_type = uint64_t;
    [[nodiscard]] constexpr uint64_t operator()() noexcept {
        return next();
    }
    [[nodiscard]] static constexpr uint64_t min() { return 0; }
    [[nodiscard]] static constexpr uint64_t max() { return UINT64_MAX; }

    // ---- Uniform double in [0,1)
    [[nodiscard]] constexpr double next_double() noexcept {
        return (next() >> 11) * 0x1.0p-53;
    }

    // ---- Jump (2^128 steps)
    void jump() noexcept {
        static constexpr uint64_t JUMP[] = {
            0x180ec6d33cfd0abaULL,
            0xd5a61266f0c9392cULL,
            0xa9582618e03fc9aaULL,
            0x39abdc4529b1661cULL
        };

        uint64_t s0 = 0, s1 = 0, s2 = 0, s3 = 0;

        for (uint64_t jump : JUMP) {
            for (int b = 0; b < 64; ++b) {
                if (jump & (1ULL << b)) {
                    s0 ^= s[0];
                    s1 ^= s[1];
                    s2 ^= s[2];
                    s3 ^= s[3];
                }
                next();
            }
        }

        s = { s0, s1, s2, s3 };
    }

    // ---- Long jump (2^192 steps)
    void long_jump() noexcept {
        static constexpr uint64_t LONG_JUMP[] = {
            0x76e15d3efefdcbbfULL,
            0xc5004e441c522fb3ULL,
            0x77710069854ee241ULL,
            0x39109bb02acbe635ULL
        };

        uint64_t s0 = 0, s1 = 0, s2 = 0, s3 = 0;

        for (uint64_t jump : LONG_JUMP) {
            for (int b = 0; b < 64; ++b) {
                if (jump & (1ULL << b)) {
                    s0 ^= s[0];
                    s1 ^= s[1];
                    s2 ^= s[2];
                    s3 ^= s[3];
                }
                next();
            }
        }

        s = { s0, s1, s2, s3 };
    }

    //Seeds the generator using non-deterministic hardware entropy.
    void seed_from_device() {
        std::random_device rd;

        // We need 256 bits total. 
        // std::random_device::result_type is typically 32-bit.
        for (int i = 0; i < 4; ++i) {
            uint64_t high = rd();
            uint64_t low = rd();
            s[i] = (high << 32) | low;
        }

        // Defensive check: xoshiro states must not be all zeros.
        if (s[0] == 0 && s[1] == 0 && s[2] == 0 && s[3] == 0) {
            s[0] = 0xBAD5EED; // Fallback if rd() failed spectacularly
        }
    }

private:
    std::array<uint64_t, 4> s;

    static uint64_t splitmix64(uint64_t& x) {
        uint64_t z = (x += 0x9e3779b97f4a7c15ULL);
        z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
        z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
        return z ^ (z >> 31);
    }
};