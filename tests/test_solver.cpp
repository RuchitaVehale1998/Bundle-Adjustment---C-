#include "ba/solver.hpp"
#include "ba/camera.hpp"
#include "test_util.hpp"
#include <gtest/gtest.h>
#include <random>

using namespace ba;

// Start from a synthetic scene whose observations are exact, perturb the cameras
// and points with noise, and check the hand-written solver drives the
// reprojection error back to ~0.
TEST(Solver, HandwrittenRecoversFromNoise) {
    const Scene gt = makeSyntheticScene();
    Scene noisy = gt;

    std::mt19937 rng(7);
    std::normal_distribution<double> n(0.0, 0.02);
    for (Camera& cam : noisy.cameras) {
        cam.R = cam.R * expSO3(Eigen::Vector3d(n(rng), n(rng), n(rng)));
        cam.t += Eigen::Vector3d(n(rng), n(rng), n(rng));
        cam.focal += n(rng) * 20.0;
    }
    for (Eigen::Vector3d& p : noisy.points)
        p += Eigen::Vector3d(n(rng), n(rng), n(rng));

    SolverOptions opts;
    opts.verbose = false;
    makeSolver("handwritten")->solve(noisy, opts);

    EXPECT_LT(reprojectionError(noisy).mean, 1e-6);
}
