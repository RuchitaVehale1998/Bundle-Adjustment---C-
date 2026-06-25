#include "ba/solver.hpp"
#include "ba/camera.hpp"
#include "ba/jacobian.hpp"
#include "ba/robust.hpp"
#include <Eigen/Dense>
#include <cmath>
#include <cstdio>
#include <memory>
#include <stdexcept>

namespace ba {
namespace {

// Apply a solved step: rotation as a right increment R <- R * Exp(delta), the
// rest additive. Layout: [cam0(7) cam1(7) ... | point0(3) point1(3) ...].
void applyDelta(Scene& scene, const Eigen::VectorXd& d, int N, int point_base) {
    for (int c = 0; c < N; ++c) {
        const int cb = 7 * c;
        scene.cameras[c].R = scene.cameras[c].R * expSO3(d.segment<3>(cb));
        scene.cameras[c].t += d.segment<3>(cb + 3);
        scene.cameras[c].focal += d(cb + 6);
    }
    for (int p = 0; p < static_cast<int>(scene.points.size()); ++p)
        scene.points[p] += d.segment<3>(point_base + 3 * p);
}

class HandwrittenSolver : public BundleAdjuster {
public:
    SolverResult solve(Scene& scene, const SolverOptions& opts) override {
        const int N = static_cast<int>(scene.cameras.size());
        const int M = static_cast<int>(scene.points.size());
        const int P = 7 * N + 3 * M;
        const int point_base = 7 * N;

        int total_obs = 0;
        for (const auto& c : scene.cameras) total_obs += static_cast<int>(c.observations.size());

        double lambda = 1e-3;
        double cost = robustCost(scene, opts.huber_delta);

        SolverResult result;
        result.initial_cost = cost;
        if (opts.verbose)
            std::printf("iter  -  cost %.6e  rms %.6e px\n", cost, std::sqrt(cost / total_obs));

        Eigen::MatrixXd H(P, P);
        Eigen::VectorXd g(P);

        for (int iter = 0; iter < opts.max_iterations; ++iter) {
            H.setZero();
            g.setZero();

            // Accumulate the (Huber-weighted) normal equations H = J^T W J, g = J^T W r.
            for (int c = 0; c < N; ++c) {
                const Camera& cam = scene.cameras[c];
                const int cb = 7 * c;
                for (const Observation& o : cam.observations) {
                    const int pb = point_base + 3 * o.point_id;
                    const ObsJacobian J = observationJacobian(cam, scene.points[o.point_id], o.uv);
                    const double w = huberWeight(J.residual.norm(), opts.huber_delta);

                    H.block<7, 7>(cb, cb).noalias() += w * J.J_cam.transpose()   * J.J_cam;
                    H.block<3, 3>(pb, pb).noalias() += w * J.J_point.transpose() * J.J_point;
                    const Eigen::Matrix<double, 7, 3> cp = w * J.J_cam.transpose() * J.J_point;
                    H.block<7, 3>(cb, pb).noalias() += cp;
                    H.block<3, 7>(pb, cb).noalias() += cp.transpose();
                    g.segment<7>(cb).noalias() += w * J.J_cam.transpose()   * J.residual;
                    g.segment<3>(pb).noalias() += w * J.J_point.transpose() * J.residual;
                }
            }

            // Levenberg-Marquardt: try a step, accept if it lowers the cost.
            bool stepped = false;
            for (int tries = 0; tries < 12; ++tries) {
                Eigen::MatrixXd A = H;
                A.diagonal() += lambda * H.diagonal();
                const Eigen::VectorXd delta = A.ldlt().solve(-g);

                Scene trial = scene;
                applyDelta(trial, delta, N, point_base);
                const double new_cost = robustCost(trial, opts.huber_delta);

                if (new_cost < cost) {
                    const double gain = cost - new_cost;
                    scene = std::move(trial);
                    cost = new_cost;
                    lambda *= 0.5;
                    result.iterations = iter + 1;
                    if (opts.verbose)
                        std::printf("iter %2d  cost %.6e  rms %.6e px  lambda %.1e\n",
                                    iter, cost, std::sqrt(cost / total_obs), lambda);
                    stepped = true;
                    if (gain < 1e-9 * (1.0 + cost)) { result.final_cost = cost; return result; }
                    break;
                }
                lambda *= 10;
            }
            if (!stepped) break;
        }
        result.final_cost = cost;
        return result;
    }
};

}  // namespace

std::unique_ptr<BundleAdjuster> makeHandwrittenSolver() {
    return std::make_unique<HandwrittenSolver>();
}

std::unique_ptr<BundleAdjuster> makeSolver(const std::string& name) {
    if (name == "handwritten") return makeHandwrittenSolver();
    if (name == "ceres") {
#ifdef BA_WITH_CERES
        return makeCeresSolver();
#else
        throw std::runtime_error("this build was compiled without the Ceres solver");
#endif
    }
    throw std::invalid_argument("unknown solver: " + name);
}

}  // namespace ba
