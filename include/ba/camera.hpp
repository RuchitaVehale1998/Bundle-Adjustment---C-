#pragma once
#include "ba/types.hpp"

namespace ba {

// Project a world point into a camera: Xc = R*X + t, then
// u = focal*Xc/Zc + cx, v = focal*Yc/Zc + cy.
Eigen::Vector2d project(const Camera& cam, const Eigen::Vector3d& X);

// Rodrigues map: turn a 3D rotation vector (axis * angle) into a rotation matrix.
Eigen::Matrix3d expSO3(const Eigen::Vector3d& w);

// Mean and max reprojection error in pixels over every observation in the scene.
struct ErrorStats {
    double mean = 0.0;
    double max = 0.0;
    int count = 0;
};
ErrorStats reprojectionError(const Scene& scene);

}  // namespace ba
