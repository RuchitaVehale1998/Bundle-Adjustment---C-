#pragma once
#include "ba/types.hpp"

namespace ba {

// Huber weight for a residual of length s: 1 for small residuals, delta/s for
// large ones, so outliers are down-weighted. delta <= 0 disables it (weight 1).
double huberWeight(double s, double delta);

// Total Huber cost over the scene (plain squared error when delta <= 0).
double robustCost(const Scene& scene, double delta);

// Corrupt a fraction of the 2D observations with a large random offset and mark
// them as outliers (for the robustness test). Returns how many were corrupted.
int corruptObservations(Scene& scene, double fraction, double pixels, unsigned seed);

}  // namespace ba
