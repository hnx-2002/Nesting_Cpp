#pragma once
#include <vector>

class Item;
class Container;

class Instance {
public:
    virtual ~Instance() = default;

    virtual std::vector<const Item*> items() const = 0;
    virtual std::vector<const Container*> containers() const = 0;

    virtual const Item& item(std::size_t id) const = 0;
    virtual const Container& container(std::size_t id) const = 0;
};
