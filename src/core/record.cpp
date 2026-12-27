#include "record.hpp"

#include <cstdlib>
#include <sstream>

namespace nf {

std::string encodeRecords(const std::vector<Record>& records) {
    std::ostringstream out;
    out << "nf1 " << records.size() << '\n';
    for (const Record& r : records) {
        out << r.time << ' ' << r.ghost.size();
        // Centimetres and hundredths of a radian are plenty for a ghost.
        for (const Pose& p : r.ghost)
            out << ' ' << int(p.at.x * 100) << ' ' << int(p.at.y * 100) << ' ' << int(p.heading * 100);
        out << '\n';
    }
    return out.str();
}

void decodeRecords(const std::string& text, std::vector<Record>& records) {
    std::istringstream in(text);
    std::string magic;
    size_t count = 0;
    if (!(in >> magic >> count) || magic != "nf1") return;
    for (size_t i = 0; i < std::min(count, records.size()); ++i) {
        Record r;
        size_t n = 0;
        if (!(in >> r.time >> n) || n > 20000) return;
        if (!(r.time >= 0 && r.time < 3600)) return;  // also rejects NaN
        for (size_t k = 0; k < n; ++k) {
            int x, y, h;
            if (!(in >> x >> y >> h)) return;
            if (x < 0 || y < 0 || x > 10000 || y > 10000 || std::abs(h) > 1000) return;
            r.ghost.push_back({{x / 100.f, y / 100.f}, h / 100.f});
        }
        records[i] = std::move(r);
    }
}

}  // namespace nf
