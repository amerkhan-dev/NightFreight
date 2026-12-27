#pragma once
#include <string>
#include <vector>

#include "grid.hpp"

namespace nf {

// Legend:  # rack   W wall   . floor   S start   c crate   E dock
//          > < ^ v conveyor   A B shutters that open and close in turn
// Maps are 30 x 14; the loader adds the outer wall.
struct Level {
    const char* name;
    const char* hint;
    std::vector<std::string> map;
    std::vector<std::vector<Cell>> patrols;
    float shutterPeriod;
    int pallets;
    float gold, silver;  // seconds
};

constexpr int kMapWidth = 30, kMapHeight = 14;

const std::vector<Level>& levels();

}  // namespace nf
