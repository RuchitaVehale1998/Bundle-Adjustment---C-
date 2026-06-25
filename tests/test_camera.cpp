#include "ba/camera.hpp"
#include "test_util.hpp"
#include <Eigen/Dense>   // determinant() lives in Eigen/LU, not Core
#include <gtest/gtest.h>

using namespace ba;

TEST(Camera, ExpSO3IsIdentityAtZero) {
    EXPECT_TRUE(expSO3(Eigen::Vector3d::Zero()).isApprox(Eigen::Matrix3d::Identity()));
}

TEST(Camera, ExpSO3IsAValidRotation) {
    const Eigen::Matrix3d R = expSO3(Eigen::Vector3d(0.3, -0.5, 0.2));
    EXPECT_TRUE((R * R.transpose()).isApprox(Eigen::Matrix3d::Identity(), 1e-12));
    EXPECT_NEAR(R.determinant(), 1.0, 1e-12);
}

TEST(Camera, ProjectMatchesPinholeFormula) {
    Camera cam;
    cam.R = Eigen::Matrix3d::Identity();
    cam.t = Eigen::Vector3d::Zero();
    cam.focal = 500.0; cam.cx = 320.0; cam.cy = 240.0;
    const Eigen::Vector3d X(1.0, 2.0, 10.0);
    const Eigen::Vector2d uv = project(cam, X);
    EXPECT_NEAR(uv.x(), 500.0 * 1.0 / 10.0 + 320.0, 1e-9);
    EXPECT_NEAR(uv.y(), 500.0 * 2.0 / 10.0 + 240.0, 1e-9);
}

TEST(Camera, SyntheticSceneReprojectsExactly) {
    const Scene s = makeSyntheticScene();
    EXPECT_LT(reprojectionError(s).max, 1e-9);
}
