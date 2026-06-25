#include "ba/viz.hpp"
#include <fstream>

namespace ba {

void exportPLY(const Scene& initial, const Scene& final, const std::string& path) {
    const int M = static_cast<int>(final.points.size());
    const int N = static_cast<int>(final.cameras.size());
    const int V = 2 * M + 2 * N;   // final/initial points, final/initial camera centers
    const int E = M + N;           // a link per point and per camera

    std::ofstream out(path);
    out.precision(9);
    out << "ply\nformat ascii 1.0\n";
    out << "element vertex " << V << "\n";
    out << "property float x\nproperty float y\nproperty float z\n";
    out << "property uchar red\nproperty uchar green\nproperty uchar blue\n";
    out << "element edge " << E << "\n";
    out << "property int vertex1\nproperty int vertex2\n";
    out << "property uchar red\nproperty uchar green\nproperty uchar blue\n";
    out << "end_header\n";

    for (const auto& p : final.points)    out << p.x() << " " << p.y() << " " << p.z() << " 0 200 0\n";    // green
    for (const auto& p : initial.points)  out << p.x() << " " << p.y() << " " << p.z() << " 200 0 0\n";    // red
    for (const auto& c : final.cameras)   { auto C = c.center(); out << C.x() << " " << C.y() << " " << C.z() << " 0 100 255\n"; }   // blue
    for (const auto& c : initial.cameras) { auto C = c.center(); out << C.x() << " " << C.y() << " " << C.z() << " 255 140 0\n"; }   // orange

    for (int i = 0; i < M; ++i) out << i << " " << (M + i) << " 120 120 120\n";
    for (int c = 0; c < N; ++c) out << (2 * M + c) << " " << (2 * M + N + c) << " 120 120 120\n";
}

}  // namespace ba
