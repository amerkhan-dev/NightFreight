cmake_minimum_required(VERSION 3.16)
project(night_freight CXX C)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

# The simulation has no graphics or platform dependency.
add_library(core
  src/core/astar.cpp src/core/dstar_lite.cpp src/core/grid.cpp src/core/levels.cpp
  src/core/robot.cpp src/core/route.cpp src/core/sentry.cpp src/core/world.cpp)
if(MSVC)
  target_compile_options(core PRIVATE /W4)
else()
  target_compile_options(core PRIVATE -Wall -Wextra)
endif()

add_executable(tests tests/tests.cpp)
target_link_libraries(tests PRIVATE core)

enable_testing()
add_test(NAME core COMMAND tests)
