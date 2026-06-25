cmake_minimum_required(VERSION 3.16)
project(bundle_adjustment LANGUAGES CXX)

# Language standard.
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Default to an optimized build when the user did not pick one.
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# Feature switches (turned on as the features are added).
option(BA_WITH_CERES "Build the Ceres-based solver" ON)
option(BA_BUILD_TESTS "Build the unit tests"        ON)

# --- dependencies ---
find_package(Eigen3 REQUIRED)

# --- core library: everything except the command-line entry point ---
add_library(ba
  src/io.cpp
  src/camera.cpp
  src/jacobian.cpp
  src/triangulate.cpp
  src/robust.cpp
  src/viz.cpp
  src/solver_handwritten.cpp
)
target_include_directories(ba PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(ba PUBLIC Eigen3::Eigen)
target_compile_options(ba PRIVATE -Wall -Wextra)

# Optional Ceres solver, compiled and linked only when requested.
if(BA_WITH_CERES)
  find_package(Ceres REQUIRED)
  target_sources(ba PRIVATE src/solver_ceres.cpp)
  target_link_libraries(ba PUBLIC Ceres::ceres)
  target_compile_definitions(ba PUBLIC BA_WITH_CERES)
endif()

# --- command-line application that uses the library ---
add_executable(ba_main apps/ba_main.cpp)
target_link_libraries(ba_main PRIVATE ba)

# --- tests ---
if(BA_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()
