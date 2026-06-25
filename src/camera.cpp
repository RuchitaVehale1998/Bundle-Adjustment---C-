#include "ba/camera.hpp"
#include <cmath>

namespace ba {

Eigen::Vector2d project(const Camera& cam, const Eigen::Vector3d& X) {
    const Eigen::Vector3d Xc = cam.R * X + cam.t;
    return Eigen::Vector2d(cam.focal * Xc.x() / Xc.z() + cam.cx,
                           cam.focal * Xc.y() / Xc.z() + cam.cy);
}

Eigen::Matrix3d expSO3(const Eigen::Vector3d& w) {
    const double theta = w.norm();
    if (theta < 1e-12) return Eigen::Matrix3d::Identity();
    const Eigen::Vector3d k = w / theta;            // unit axis
    Eigen::Matrix3d K;                              // [k]_x, the cross-product matrix
    K <<     0, -k.z(),  k.y(),
         k.z(),      0, -k.x(),
        -k.y(),  k.x(),      0;
    // Rodrigues: R = I + sin(theta) K + (1 - cos(theta)) K^2
    return Eigen::Matrix3d::Identity()
         + std::sin(theta) * K
         + (1 - std::cos(theta)) * K * K;
}

ErrorStats reprojectionError(const Scene& scene) {
    ErrorStats s;
    for (const Camera& cam : scene.cameras) {
        for (const Observation& o : cam.observations) {
            const double e = (project(cam, scene.points[o.point_id]) - o.uv).norm();
            s.mean += e;
            s.max = std::max(s.max, e);
            ++s.count;
        }
    }
    if (s.count > 0) s.mean /= s.count;
    return s;
}

}  // namespace ba
