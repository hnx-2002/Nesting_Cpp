#pragma once
#include <cstddef>
#include <cstdint>

#include "entities/container.h"

/// A container in the Bin Packing Problem (BPP) with an associated cost and stock.
class Bin {
public:
    std::size_t id;// Unique identifier for the bin
    Container container;// The container in which to pack the items
    std::size_t stock;// The number of copies of this bin available to be use
    std::uint64_t cost;// The cost of using a bin of this type, data type should be changed??

    Bin(Container container_,
        std::size_t stock_,
        std::uint64_t cost_)
        : id(container_.id),
        container(std::move(container_)),
        stock(stock_),
        cost(cost_)
    {
    }

};