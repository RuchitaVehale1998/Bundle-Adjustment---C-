#pragma once
#include <Eigen/Core>
#include <string>
#include <vector>

namespace ba {

// One 2D measurement: world point `point_id` was observed at pixel `uv` in a
// camera. is_outlier is only set by the robustness experiment.
struct Observation {
    int point_id = -1;
    Eigen::Vector2d uv = Eigen::Vector2d::Zero();
    bool is_outlier = false;
};

// A pinhole camera. Extrinsics are the rotation R and translation t that take a
// world point into the camera frame (Xc = R*X + t). Of the intrinsics only the
// focal length is unknown; cx, cy are fixed and fx == fy == focal.
struct Camera {
    std::string id;
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
    Eigen::Vector3d t = Eigen::Vector3d::Zero();
    double focal = 0.0;
    double cx = 0.0, cy = 0.0;
    double width = 0.0, height = 0.0;
    std::vector<Observation> observations;

    // Camera center in world coordinates (the point that projects to the origin).
    Eigen::Vector3d center() const { return -R.transpose() * t; }
};

// The whole problem: every camera and the shared list of 3D points. point_ids
// keeps the original JSON id for each point index so we can write results back
// in the same format.
struct Scene {
    std::vector<Camera> cameras;
    std::vector<Eigen::Vector3d> points;
    std::vector<std::string> point_ids;
};

}  // namespace ba
