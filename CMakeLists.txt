cmake_minimum_required(VERSION 3.16)
project(night_freight CXX C)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

option(NF_BUILD_GAME "Build the game (downloads raylib)" ON)

# The simulation has no graphics or platform dependency.
add_library(core
  src/core/astar.cpp src/core/dstar_lite.cpp src/core/grid.cpp src/core/levels.cpp
  src/core/record.cpp src/core/robot.cpp src/core/route.cpp src/core/sentry.cpp src/core/world.cpp)
if(MSVC)
  target_compile_options(core PRIVATE /W4)
else()
  target_compile_options(core PRIVATE -Wall -Wextra)
endif()

add_executable(tests tests/tests.cpp)
add_executable(bench tools/bench.cpp)
add_executable(solve tools/solve.cpp)
add_executable(trace tools/trace.cpp)
foreach(tool tests bench solve trace)
  target_link_libraries(${tool} PRIVATE core)
endforeach()

enable_testing()
add_test(NAME core COMMAND tests)
add_test(NAME levels_can_be_finished COMMAND solve 1500)

if(NF_BUILD_GAME)
  include(FetchContent)
  set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
  FetchContent_Declare(raylib
    GIT_REPOSITORY https://github.com/raysan5/raylib.git
    GIT_TAG 5.5
    GIT_SHALLOW TRUE)
  FetchContent_MakeAvailable(raylib)

  add_executable(night_freight
    src/game/audio.cpp src/game/main.cpp src/game/save.cpp src/game/style.cpp src/game/view.cpp)
  target_link_libraries(night_freight PRIVATE core raylib)
endif()
