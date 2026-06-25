#include "ba/jacobian.hpp"

namespace ba {

ObsJacobian observationJacobian(const Camera& cam,
                                const Eigen::Vector3d& X,
                                const Eigen::Vector2d& obs) {
    ObsJacobian out;

    const Eigen::Vector3d Xc = cam.R * X + cam.t;
    const double z = Xc.z(), iz = 1.0 / z;

    out.residual = Eigen::Vector2d(cam.focal * Xc.x() * iz + cam.cx,
                                   cam.focal * Xc.y() * iz + cam.cy) - obs;

    // d(pixel)/d(Xc), 2x3.
    Eigen::Matrix<double, 2, 3> dpix;
    dpix << cam.focal * iz, 0,              -cam.focal * Xc.x() * iz * iz,
            0,              cam.focal * iz, -cam.focal * Xc.y() * iz * iz;

    // Cross-product matrix [X]_x, so that d(Xc)/d(delta) = -R * [X]_x.
    Eigen::Matrix3d Xx;
    Xx <<      0, -X.z(),  X.y(),
           X.z(),      0, -X.x(),
          -X.y(),  X.x(),      0;

    out.J_cam.leftCols<3>()        = dpix * (-cam.R * Xx);     // rotation
    out.J_cam.middleCols<3>(3)     = dpix;                     // translation (d Xc/d t = I)
    out.J_cam.col(6)               = Eigen::Vector2d(Xc.x() * iz, Xc.y() * iz);  // focal
    out.J_point                    = dpix * cam.R;             // point (d Xc/d X = R)

    return out;
}

}  // namespace ba
