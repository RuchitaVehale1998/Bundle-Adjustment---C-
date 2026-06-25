#pragma once
#include "ba/types.hpp"

namespace ba {

// Replace every 3D point with an estimate triangulated from the observations and
// the current (noisy) cameras, ignoring the 3D points given in the file. Points
// seen by fewer than two cameras cannot be triangulated and are left unchanged.
// Returns how many points were triangulated.
int triangulatePoints(Scene& scene);

}  // namespace ba
