#include "ba/jacobian.hpp"
#include "ba/camera.hpp"
#include "test_util.hpp"
#include <gtest/gtest.h>

using namespace ba;

// The analytic Jacobian must match central finite differences. This is the test
// that guards against a silently-wrong derivative breaking the optimizer.
TEST(Jacobian, MatchesFiniteDifferences) {
    const Scene s = makeSyntheticScene();
    const Camera& cam = s.cameras[1];
    const Observation& o = cam.observations[5];
    const Eigen::Vector3d X = s.points[o.point_id];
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

    EXPECT_LT(worst, 1e-5);
}
