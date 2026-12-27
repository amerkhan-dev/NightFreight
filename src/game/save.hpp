#pragma once
#include "../core/record.hpp"

namespace nf {

// Best runs, kept in a file on desktop and in localStorage in the browser.
struct Save {
    std::vector<Record> records;
    void load(size_t levelCount);
    void store() const;
};

}  // namespace nf
