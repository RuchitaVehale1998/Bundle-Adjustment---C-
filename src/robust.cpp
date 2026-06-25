#include "ba/robust.hpp"
#include "ba/camera.hpp"
#include <random>

namespace ba {

double huberWeight(double s, double delta) {
    return (delta > 0.0 && s > delta) ? delta / s : 1.0;
}

double robustCost(const Scene& scene, double delta) {
    double c = 0.0;
    for (const Camera& cam : scene.cameras) {
        for (const Observation& o : cam.observations) {
            const double s = (project(cam, scene.points[o.point_id]) - o.uv).norm();
            c += (delta > 0.0 && s > delta) ? delta * (2 * s - delta) : s * s;
        }
    }
    return c;
}

int corruptObservations(Scene& scene, double fraction, double pixels, unsigned seed) {
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> chance(0.0, 1.0);
    std::uniform_real_distribution<double> offset(-pixels, pixels);
    int n = 0;
    for (Camera& cam : scene.cameras) {
        for (Observation& o : cam.observations) {
            if (chance(rng) < fraction) {
                o.uv += Eigen::Vector2d(offset(rng), offset(rng));
                o.is_outlier = true;
                ++n;
            }
        }
    }
    return n;
}

}  // namespace ba
