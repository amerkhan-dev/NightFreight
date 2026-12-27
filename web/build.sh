#!/bin/sh
# Browser build. Needs emcc on the PATH and raylib 5.5 built for PLATFORM_WEB:
#   RAYLIB=/path/to/raylib/src web/build.sh
set -e
cd "$(dirname "$0")/.."
mkdir -p web/dist
em++ -std=c++17 -O2 -I"$RAYLIB" src/core/*.cpp src/game/*.cpp "$RAYLIB/libraylib.a" \
    --js-library web/glfw_compat.js -s USE_GLFW=3 -s ALLOW_MEMORY_GROWTH=1 -s SINGLE_FILE=1 \
    -s EXPORTED_FUNCTIONS=_main,_malloc,_free -s EXPORTED_RUNTIME_METHODS=ccall \
    -o web/dist/game.js
cp web/index.html web/dist/index.html
