#include "save.hpp"

#include <sstream>

#include "raylib.h"

#ifdef __EMSCRIPTEN__
#include <emscripten.h>
// Browsers can refuse storage (private windows, sandboxed frames). The game
// then simply forgets, so both sides swallow the error.
EM_JS(void, webStore, (const char* s), {
    try { localStorage.setItem('night-freight', UTF8ToString(s)); } catch (e) {}
});
EM_JS(char*, webLoad, (), {
    var s = "";
    try { s = localStorage.getItem('night-freight') || ""; } catch (e) {}
    var n = lengthBytesUTF8(s) + 1, p = _malloc(n);
    stringToUTF8(s, p, n);
    return p;
});
#endif

namespace nf {

static const char* kFile = "night-freight.save";

std::string Save::encode() const {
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

void Save::decode(const std::string& s) {
    std::istringstream in(s);
    std::string magic;
    size_t count = 0;
    if (!(in >> magic >> count) || magic != "nf1") return;
    for (size_t i = 0; i < std::min(count, records.size()); ++i) {
        Record r;
        size_t n = 0;
        if (!(in >> r.time >> n) || n > 20000) return;
        for (size_t k = 0; k < n; ++k) {
            int x, y, h;
            if (!(in >> x >> y >> h)) return;
            r.ghost.push_back({{x / 100.f, y / 100.f}, h / 100.f});
        }
        records[i] = std::move(r);
    }
}

void Save::load(size_t levelCount) {
    records.assign(levelCount, {});
#ifdef __EMSCRIPTEN__
    char* s = webLoad();
    decode(s);
    free(s);
#else
    if (!FileExists(kFile)) return;
    char* s = LoadFileText(kFile);
    decode(s);
    UnloadFileText(s);
#endif
}

void Save::store() const {
    std::string s = encode();
#ifdef __EMSCRIPTEN__
    webStore(s.c_str());
#else
    SaveFileText(kFile, s.data());
#endif
}

}  // namespace nf
