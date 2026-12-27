#pragma once
#include <string>
#include <vector>

#include "vec2.hpp"

namespace nf {

struct Pose { Vec2 at; float heading = 0; };

// One run's best time and the path that earned it, sampled at a fixed rate.
struct Record {
    static constexpr int kTicksPerSample = 6;
    float time = 0;  // 0 = never finished
    std::vector<Pose> ghost;
};

std::string encodeRecords(const std::vector<Record>& records);

// Fills `records` from saved text. Stops at the first thing that can't be a
// real run and keeps what came before it: save files get edited and cut short.
void decodeRecords(const std::string& text, std::vector<Record>& records);

}  // namespace nf
