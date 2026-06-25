#pragma once
#include "ba/types.hpp"

namespace ba {

// For one observation, the residual (projected - observed) and the analytic
// Jacobian of that residual with respect to the 7 camera parameters
// (rotation increment 0..2, translation 3..5, focal 6) and the 3 point
// coordinates. The rotation block uses the right-multiplied increment
// R <- R * Exp(delta), for which d(Xc)/d(delta) = -R * [X]_x.
struct ObsJacobian {
    Eigen::Vector2d residual;
    Eigen::Matrix<double, 2, 7> J_cam;
    Eigen::Matrix<double, 2, 3> J_point;
};

ObsJacobian observationJacobian(const Camera& cam,
                                const Eigen::Vector3d& X,
                                const Eigen::Vector2d& obs);

}  // namespace ba
