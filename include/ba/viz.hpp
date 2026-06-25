#pragma once
#include "ba/types.hpp"
#include <string>

namespace ba {

// Write a PLY showing the initial and final scenes together: points and camera
// centers in distinct colours, with a line linking each item's initial position
// to its optimized one. Opens in MeshLab, Open3D, or any PLY viewer.
void exportPLY(const Scene& initial, const Scene& final, const std::string& path);

}  // namespace ba
