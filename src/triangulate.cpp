#include "ba/triangulate.hpp"
#include <Eigen/Dense>

namespace ba {

int triangulatePoints(Scene& scene) {
    const int M = static_cast<int>(scene.points.size());

    // Per-point linear system A^T A x = A^T b, accumulated from the two DLT rows
    // that each observing camera contributes.
    std::vector<Eigen::Matrix3d> AtA(M, Eigen::Matrix3d::Zero());
    std::vector<Eigen::Vector3d> Atb(M, Eigen::Vector3d::Zero());
    std::vector<int> views(M, 0);

    for (const Camera& cam : scene.cameras) {
        Eigen::Matrix3d K;
        K << cam.focal, 0, cam.cx,
             0, cam.focal, cam.cy,
             0, 0, 1;
        Eigen::Matrix<double, 3, 4> Rt;
        Rt.leftCols<3>() = cam.R;
        Rt.col(3) = cam.t;
        const Eigen::Matrix<double, 3, 4> P = K * Rt;   // projection matrix

        for (const Observation& o : cam.observations) {
            const int p = o.point_id;
            ++views[p];
            // Each camera gives two rows: (u*P2 - P0).Xh = 0 and (v*P2 - P1).Xh = 0,
            // with Xh = [X, Y, Z, 1]. Fixing the homogeneous scale to 1 turns each
            // into coef . X = rhs.
            const Eigen::Vector4d rows[2] = {
                o.uv.x() * P.row(2) - P.row(0),
                o.uv.y() * P.row(2) - P.row(1)
            };
            for (const Eigen::Vector4d& row : rows) {
                const Eigen::Vector3d coef = row.head<3>();
                const double rhs = -row(3);
                AtA[p].noalias() += coef * coef.transpose();
                Atb[p].noalias() += coef * rhs;
            }
        }
    }

    int done = 0;
    for (int p = 0; p < M; ++p) {
        if (views[p] < 2) continue;     // a single ray cannot fix a 3D point
        scene.points[p] = AtA[p].ldlt().solve(Atb[p]);
        ++done;
    }
    return done;
}

}  // namespace ba
