#include "ba/io.hpp"
#include "json.hpp"          // private JSON reader/writer, src-local
#include <fstream>
#include <iterator>
#include <map>

namespace ba {

Scene loadScene(const std::string& path) {
    std::ifstream in(path);
    std::string text((std::istreambuf_iterator<char>(in)),
                     std::istreambuf_iterator<char>());
    Json j = jsonParse(text);

    Scene scene;

    // World points first, recording each id's index so observations can refer
    // to points by integer index instead of by string.
    std::map<std::string, int> id_to_index;
    for (const auto& kv : j["worldPoints"].obj) {
        const Json& p = kv.second;
        id_to_index[kv.first] = static_cast<int>(scene.points.size());
        scene.point_ids.push_back(kv.first);
        scene.points.emplace_back(p[0].number(), p[1].number(), p[2].number());
    }

    for (const auto& kv : j["cameras"].obj) {
        Camera cam;
        cam.id = kv.first;
        const Json& c = kv.second;

        const Json& E = c["calib"]["extrinsics"];     // 3x4 [R | t]
        for (int r = 0; r < 3; ++r) {
            cam.R(r, 0) = E[r][0].number();
            cam.R(r, 1) = E[r][1].number();
            cam.R(r, 2) = E[r][2].number();
            cam.t(r)    = E[r][3].number();
        }

        const Json& K = c["calib"]["intrinsics"];      // 3x3
        cam.focal = K[0][0].number();
        cam.cx    = K[0][2].number();
        cam.cy    = K[1][2].number();

        cam.width  = c["calib"]["size"][0].number();
        cam.height = c["calib"]["size"][1].number();

        for (const auto& ov : c["observations"].obj) {
            Observation o;
            o.point_id = id_to_index[ov.first];
            o.uv = Eigen::Vector2d(ov.second[0].number(), ov.second[1].number());
            cam.observations.push_back(o);
        }
        scene.cameras.push_back(std::move(cam));
    }
    return scene;
}

void saveScene(const Scene& scene, const std::string& path) {
    Json root = jObj();

    Json cams = jObj();
    for (const Camera& cam : scene.cameras) {
        Json E = jArr();
        for (int r = 0; r < 3; ++r) {
            Json row = jArr();
            row.arr = { jNum(cam.R(r, 0)), jNum(cam.R(r, 1)), jNum(cam.R(r, 2)), jNum(cam.t(r)) };
            E.arr.push_back(row);
        }
        Json K = jArr();
        Json k0 = jArr(); k0.arr = { jNum(cam.focal), jNum(0.0), jNum(cam.cx) };
        Json k1 = jArr(); k1.arr = { jNum(0.0), jNum(cam.focal), jNum(cam.cy) };
        Json k2 = jArr(); k2.arr = { jNum(0.0), jNum(0.0), jNum(1.0) };
        K.arr = { k0, k1, k2 };
        Json size = jArr(); size.arr = { jNum(cam.width), jNum(cam.height) };

        Json calib = jObj();
        calib.obj = { {"extrinsics", E}, {"intrinsics", K}, {"size", size} };

        Json obs = jObj();
        for (const Observation& o : cam.observations) {
            Json uv = jArr(); uv.arr = { jNum(o.uv.x()), jNum(o.uv.y()) };
            obs.obj.push_back({ scene.point_ids[o.point_id], uv });
        }

        Json c = jObj();
        c.obj = { {"calib", calib}, {"observations", obs} };
        cams.obj.push_back({ cam.id, c });
    }
    root.obj.push_back({ "cameras", cams });

    Json wp = jObj();
    for (size_t i = 0; i < scene.points.size(); ++i) {
        Json p = jArr();
        p.arr = { jNum(scene.points[i].x()), jNum(scene.points[i].y()), jNum(scene.points[i].z()) };
        wp.obj.push_back({ scene.point_ids[i], p });
    }
    root.obj.push_back({ "worldPoints", wp });

    std::string out;
    jsonDump(root, out);
    std::ofstream f(path);
    f << out << "\n";
}

}  // namespace ba
