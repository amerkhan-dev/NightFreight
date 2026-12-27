#include "save.hpp"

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

void Save::load(size_t levelCount) {
    records.assign(levelCount, {});
#ifdef __EMSCRIPTEN__
    char* s = webLoad();
    decodeRecords(s, records);
    free(s);
#else
    if (!FileExists(kFile)) return;
    char* s = LoadFileText(kFile);
    decodeRecords(s, records);
    UnloadFileText(s);
#endif
}

void Save::store() const {
    std::string s = encodeRecords(records);
#ifdef __EMSCRIPTEN__
    webStore(s.c_str());
#else
    SaveFileText(kFile, s.data());
#endif
}

}  // namespace nf
