#include "ba/solver.hpp"

#include <ceres/ceres.h>
#include <ceres/rotation.h>
#include <array>
#include <vector>

namespace ba {
namespace {

// Reprojection residual for one observation. The camera is parameterised as
// [angle-axis(3), translation(3), focal(1)]; the point is [X, Y, Z]. Ceres'
// autodiff differentiates this automatically, so no hand-written Jacobian.
struct ReprojectionCost {
    ReprojectionCost(double u, double v, double cx, double cy)
        : u_(u), v_(v), cx_(cx), cy_(cy) {}

    template <typename T>
    bool operator()(const T* camera, const T* point, T* residual) const {
        T p[3];
        ceres::AngleAxisRotatePoint(camera, point, p);   // R * X
        p[0] += camera[3];                               // + t
        p[1] += camera[4];
        p[2] += camera[5];
        const T& focal = camera[6];
        residual[0] = focal * p[0] / p[2] + T(cx_) - T(u_);
        residual[1] = focal * p[1] / p[2] + T(cy_) - T(v_);
        return true;
    }

    static ceres::CostFunction* Create(double u, double v, double cx, double cy) {
        return new ceres::AutoDiffCostFunction<ReprojectionCost, 2, 7, 3>(
            new ReprojectionCost(u, v, cx, cy));
    }
    double u_, v_, cx_, cy_;
};

class CeresSolver : public BundleAdjuster {
public:
    SolverResult solve(Scene& scene, const SolverOptions& opts) override {
        const int N = static_cast<int>(scene.cameras.size());

        // Pack each camera into [angle-axis, translation, focal]. Points are
        // optimized in place via their own data() pointers.
        std::vector<std::array<double, 7>> cam(N);
        for (int c = 0; c < N; ++c) {
            ceres::RotationMatrixToAngleAxis(scene.cameras[c].R.data(), cam[c].data());
            cam[c][3] = scene.cameras[c].t.x();
            cam[c][4] = scene.cameras[c].t.y();
            cam[c][5] = scene.cameras[c].t.z();
            cam[c][6] = scene.cameras[c].focal;
        }

        ceres::Problem problem;
        for (int c = 0; c < N; ++c) {
            const Camera& camera = scene.cameras[c];
            for (const Observation& o : camera.observations) {
                ceres::LossFunction* loss =
                    opts.huber_delta > 0.0 ? new ceres::HuberLoss(opts.huber_delta) : nullptr;
                problem.AddResidualBlock(
                    ReprojectionCost::Create(o.uv.x(), o.uv.y(), camera.cx, camera.cy),
                    loss, cam[c].data(), scene.points[o.point_id].data());
            }
        }

        ceres::Solver::Options options;
        options.linear_solver_type = ceres::SPARSE_SCHUR;   // the BA-specific solve
        options.max_num_iterations = opts.max_iterations;
        options.minimizer_progress_to_stdout = opts.verbose;

        ceres::Solver::Summary summary;
        ceres::Solve(options, &problem, &summary);
        if (opts.verbose) std::printf("%s\n", summary.BriefReport().c_str());

        // Unpack the optimized parameters back into the scene.
        for (int c = 0; c < N; ++c) {
            ceres::AngleAxisToRotationMatrix(cam[c].data(), scene.cameras[c].R.data());
            scene.cameras[c].t = Eigen::Vector3d(cam[c][3], cam[c][4], cam[c][5]);
            scene.cameras[c].focal = cam[c][6];
        }

        SolverResult result;
        result.initial_cost = summary.initial_cost;
        result.final_cost = summary.final_cost;
        result.iterations = static_cast<int>(summary.iterations.size());
        return result;
    }
};

}  // namespace

std::unique_ptr<BundleAdjuster> makeCeresSolver() {
    return std::make_unique<CeresSolver>();
}

}  // namespace ba
