#include "ba/io.hpp"
#include "ba/camera.hpp"
#include "ba/jacobian.hpp"
#include "ba/triangulate.hpp"
#include "ba/robust.hpp"
#include "ba/solver.hpp"
#include "ba/viz.hpp"

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

using namespace ba;

// Compare the analytic Jacobian against central finite differences on one
// observation, so we can trust it before relying on it.
static void checkJacobian(const Scene& scene) {
    const Camera& cam = scene.cameras[0];
    const Observation& o = cam.observations[0];
    const Eigen::Vector3d X = scene.points[o.point_id];
    const ObsJacobian J = observationJacobian(cam, X, o.uv);

    const double h = 1e-6;
    double worst = 0.0;
    for (int p = 0; p < 7; ++p) {
        Camera cp = cam, cm = cam;
        if (p < 3) {
            Eigen::Vector3d wp = Eigen::Vector3d::Zero(), wm = Eigen::Vector3d::Zero();
            wp(p) = h; wm(p) = -h;
            cp.R = cam.R * expSO3(wp);
            cm.R = cam.R * expSO3(wm);
        } else if (p < 6) {
            cp.t(p - 3) += h; cm.t(p - 3) -= h;
        } else {
            cp.focal += h; cm.focal -= h;
        }
        const Eigen::Vector2d num = (project(cp, X) - project(cm, X)) / (2 * h);
        worst = std::max(worst, (num - J.J_cam.col(p)).cwiseAbs().maxCoeff());
    }
    for (int p = 0; p < 3; ++p) {
        Eigen::Vector3d Xp = X, Xm = X;
        Xp(p) += h; Xm(p) -= h;
        const Eigen::Vector2d num = (project(cam, Xp) - project(cam, Xm)) / (2 * h);
        worst = std::max(worst, (num - J.J_point.col(p)).cwiseAbs().maxCoeff());
    }
    std::printf("jacobian check: worst |analytic - numeric| = %.3e\n", worst);
}

static void splitError(const Scene& s, double& in_mean, double& out_mean) {
    double si = 0, so = 0; int ni = 0, no = 0;
    for (const Camera& cam : s.cameras)
        for (const Observation& o : cam.observations) {
            const double e = (project(cam, s.points[o.point_id]) - o.uv).norm();
            if (o.is_outlier) { so += e; ++no; } else { si += e; ++ni; }
        }
    in_mean = ni ? si / ni : 0.0;
    out_mean = no ? so / no : 0.0;
}

// Inject outliers, then solve once plainly and once with the Huber loss and
// compare the inlier fit. Uses the hand-written solver (Huber is its feature).
static void robustDemo(Scene scene) {
    int total = 0;
    for (const auto& c : scene.cameras) total += static_cast<int>(c.observations.size());
    const int bad = corruptObservations(scene, 0.10, 50.0, 1234);
    std::printf("robustness test: corrupted %d of %d observations with up to 50 px offset\n\n",
                bad, total);

    Scene plain = scene, robust = scene;
    SolverOptions opts; opts.verbose = false;
    opts.huber_delta = 0.0; makeSolver("handwritten")->solve(plain, opts);
    opts.huber_delta = 2.0; makeSolver("handwritten")->solve(robust, opts);

    double pin, pout, rin, rout;
    splitError(plain, pin, pout);
    splitError(robust, rin, rout);
    std::printf("                 inliers      outliers\n");
    std::printf("plain L2 :    %8.4f px   %8.4f px\n", pin, pout);
    std::printf("Huber    :    %8.4f px   %8.4f px\n", rin, rout);
}

// Tiny argument helpers.
static bool hasFlag(const std::vector<std::string>& a, const std::string& f) {
    for (const auto& s : a) if (s == f) return true;
    return false;
}
static std::string getOpt(const std::vector<std::string>& a, const std::string& key,
                          const std::string& fallback) {
    for (size_t i = 0; i < a.size(); ++i) {
        if (a[i].rfind(key + "=", 0) == 0) return a[i].substr(key.size() + 1);
        if (a[i] == key && i + 1 < a.size()) return a[i + 1];
    }
    return fallback;
}

int main(int argc, char** argv) {
    std::vector<std::string> args(argv + 1, argv + argc);
    std::string path;
    for (const auto& s : args) if (!s.empty() && s[0] != '-') { path = s; break; }

    if (path.empty()) {
        std::printf("usage: ba_main <scene.json> [--solver handwritten|ceres] "
                    "[--triangulate] [--robust] [--check-jacobian] [--out answer.json]\n");
        return 1;
    }

    const std::string solver_name = getOpt(args, "--solver", "handwritten");
    const std::string out_path = getOpt(args, "--out", "answer.json");

    Scene scene = loadScene(path);

    if (hasFlag(args, "--check-jacobian")) { checkJacobian(scene); return 0; }
    if (hasFlag(args, "--robust"))         { robustDemo(scene);   return 0; }

    // A single camera (projection-check.json) cannot be bundle adjusted; just
    // report the reprojection error as a camera-model sanity check.
    if (scene.cameras.size() < 2) {
        const ErrorStats e = reprojectionError(scene);
        std::printf("projection sanity check on %s: mean %.4f  max %.4f px\n",
                    path.c_str(), e.mean, e.max);
        return 0;
    }

    if (hasFlag(args, "--triangulate")) {
        const int n = triangulatePoints(scene);
        std::printf("triangulation init: rebuilt %d of %d points from observations "
                    "(given 3D points ignored)\n", n, static_cast<int>(scene.points.size()));
    }

    int observations = 0;
    for (const auto& c : scene.cameras) observations += static_cast<int>(c.observations.size());
    std::printf("loaded %s  (%d cameras, %d points, %d observations)\n",
                path.c_str(), static_cast<int>(scene.cameras.size()),
                static_cast<int>(scene.points.size()), observations);

    const ErrorStats before = reprojectionError(scene);
    std::printf("reprojection error before: mean %.4f  max %.4f px\n\n", before.mean, before.max);

    const Scene initial = scene;   // keep the starting scene for the before/after view

    std::printf("running bundle adjustment (solver: %s)...\n", solver_name.c_str());
    SolverOptions opts;
    makeSolver(solver_name)->solve(scene, opts);

    const ErrorStats after = reprojectionError(scene);
    std::printf("\nreprojection error after:  mean %.6f  max %.6f px\n", after.mean, after.max);

    saveScene(scene, out_path);
    const ErrorStats check = reprojectionError(loadScene(out_path));
    std::printf("wrote %s (reload check: mean %.6f  max %.6f px)\n",
                out_path.c_str(), check.mean, check.max);

    exportPLY(initial, scene, "scene.ply");
    std::printf("wrote scene.ply (red/orange = input, green/blue = optimized)\n");
    return 0;
}
