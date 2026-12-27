#pragma once
#include <string>
#include <vector>

#include "../core/vec2.hpp"

namespace nf {

struct Pose { Vec2 at; float heading = 0; };

// One run's best time and the path that earned it, sampled at a fixed rate.
struct Record {
    static constexpr int kTicksPerSample = 6;
    float time = 0;  // 0 = never finished
    std::vector<Pose> ghost;
};

struct Save {
    std::vector<Record> records;
    void load(size_t levelCount);
    void store() const;

    std::string encode() const;
    void decode(const std::string& s);
};

}  // namespace nf
