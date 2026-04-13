#pragma once

#include <vector>
#include <variant>
#include <random>
#include <cmath>
#include <numbers>
#include <utility>

#include "entities/item.h"
#include "geometry/geo_enums.h"

class UniformRotDistr
{
public:

    struct Range {
        std::uniform_real_distribution<float> dist;
    };

    struct Discrete {
        std::vector<float> values;
        std::uniform_int_distribution<size_t> pick;
        Discrete(std::vector<float> v)
            : values(std::move(v)), pick(0, values.size() - 1) {
        }
    };

    struct None {};

private:

    std::variant<Range, Discrete, None> data;

public:

    UniformRotDistr() : data(None{}) {}

    static UniformRotDistr from_item(const Item& item)
    {
        UniformRotDistr d;

        switch (item.allowed_rotation.kind())
        {
        case RotationRange::Kind::None:
            d.data = None{};
            break;

        case RotationRange::Kind::Continuous:
            d.data = Range{ std::uniform_real_distribution<float>(0.0f, 2.0f * std::numbers::pi_v<float>) };
            break;

        case RotationRange::Kind::Discrete:
            d.data = Discrete{ item.allowed_rotation.values()};
            break;
        }

        return d;
    }

    template<class RNG>
    float sample(RNG& rng)
    {
        return std::visit([&](auto& v)->float {

            using T = std::decay_t<decltype(v)>;

            if constexpr (std::is_same_v<T, None>)
                return 0.0f;

            else if constexpr (std::is_same_v<T, Range>)
                return v.dist(rng);

            else
                return v.values[v.pick(rng)];

            }, data);
    }
};

class NormalRotDistr
{
public:

    struct Range {
        std::normal_distribution<float> dist;
    };

    struct Discrete {
        float value;
    };

    struct None {};

private:

    std::variant<Range, Discrete, None> data;

public:

    NormalRotDistr() : data(None{}) {}

    static NormalRotDistr from_item(const Item& item, float r_ref, float stddev)
    {
        NormalRotDistr d;

        switch (item.allowed_rotation.kind())
        {
        case RotationRange::Kind::None:
            d.data = None{};
            break;

        case RotationRange::Kind::Continuous:
            d.data = Range{ std::normal_distribution<float>(r_ref, stddev) };
            break;

        case RotationRange::Kind::Discrete:
            d.data = Discrete{ r_ref };
            break;
        }

        return d;
    }

    void set_mean(float mean)
    {
        if (auto r = std::get_if<Range>(&data))
        {
            float stddev = r->dist.stddev();
            r->dist.param(
                std::normal_distribution<float>::param_type{ mean, stddev });
        }
    }

    void set_stddev(float stddev)
    {
        if (auto r = std::get_if<Range>(&data))
        {
            float mean = r->dist.mean();
            r->dist.param(
                std::normal_distribution<float>::param_type{ mean, stddev });
        }
    }

    template<class RNG>
    float sample(RNG& rng) 
    {
        return std::visit([&](auto& v)->float {

            using T = std::decay_t<decltype(v)>;

            if constexpr (std::is_same_v<T, None>)
                return 0.0f;

            else if constexpr (std::is_same_v<T, Range>)
                return v.dist(rng);//std::fmod(r, 2.0f * std::numbers::pi_v<float>);

            else
                return v.value;

            }, data);
    }
};