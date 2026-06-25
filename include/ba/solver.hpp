#pragma once
#include "ba/types.hpp"
#include <memory>
#include <string>

namespace ba {

struct SolverOptions {
    int max_iterations = 100;
    double huber_delta = 0.0;   // <= 0 means plain least squares
    bool verbose = true;
};

struct SolverResult {
    double initial_cost = 0.0;
    double final_cost = 0.0;
    int iterations = 0;
};

// A bundle adjuster refines the cameras and points of a scene in place.
// Two implementations exist (hand-written Levenberg-Marquardt, and Ceres); both
// satisfy this interface so the application can choose one at runtime.
class BundleAdjuster {
public:
    virtual ~BundleAdjuster() = default;
    virtual SolverResult solve(Scene& scene, const SolverOptions& opts) = 0;
};

std::unique_ptr<BundleAdjuster> makeHandwrittenSolver();
std::unique_ptr<BundleAdjuster> makeCeresSolver();

// Pick a solver by name: "handwritten" or "ceres".
std::unique_ptr<BundleAdjuster> makeSolver(const std::string& name);

}  // namespace ba
