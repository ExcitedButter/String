// aero_view's command line; see options.h.
#include "options.h"

#include <Eigen/Geometry>   // cross
#include <nlohmann/json.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace aero_view {

namespace fs = std::filesystem;
using nlohmann::json;

const char* const kUsage =
    "usage: aero_view <run_dir> [--record DIR] [--camera side|three_quarter|<file.json>] [--frames a:b[:step]]\n"
    "                 [--field speed|pressure|dye|vor] [--slice x=<v>|y=<v>|z=<v>] [--extra-mesh <obj>:<keys.npy>:<fps>]...\n"
    "                 [--cylinder cx,cy,cz,ax,ay,az,r,len]... [--box xmin,ymin,zmin,xmax,ymax,zmax]... [--plane x|y|z=<v>]...\n"
    "                 [--view-box xmin,ymin,zmin,xmax,ymax,zmax] [--follow plane] [--size WxH] [--range lo:hi] [--dye-min d]\n"
    "  (app/aero_view/README.md)";

namespace {

[[noreturn]] void bad(const std::string& what) { throw std::invalid_argument(what); }

double number(const std::string& s, const std::string& what) {
    char* end = nullptr;
    const double v = std::strtod(s.c_str(), &end);
    if (s.empty() || end != s.c_str() + s.size() || !std::isfinite(v)) bad(what + ": '" + s + "' is not a number");
    return v;
}

int integer(const std::string& s, const std::string& what) {
    char* end = nullptr;
    const long long v = std::strtoll(s.c_str(), &end, 10);
    if (s.empty() || end != s.c_str() + s.size() || v < INT_MIN || v > INT_MAX) bad(what + ": '" + s + "' is not an integer");
    return int(v);
}

std::vector<std::string> split(const std::string& s, char sep) {
    std::vector<std::string> out;
    std::string item;
    std::stringstream in(s);
    while (std::getline(in, item, sep)) out.push_back(item);
    if (!s.empty() && s.back() == sep) out.emplace_back();
    return out;
}

std::vector<double> numbers(const std::string& s, size_t n, const std::string& what) {
    const std::vector<std::string> parts = split(s, ',');
    if (parts.size() != n) bad(what + ": " + std::to_string(n) + " comma-separated numbers expected, got '" + s + "'");
    std::vector<double> v;
    for (const std::string& p : parts) v.push_back(number(p, what));
    return v;
}

AxisValue axis_value(const std::string& s, const std::string& what) {
    if (s.size() < 3 || s[1] != '=' || (s[0] != 'x' && s[0] != 'y' && s[0] != 'z')) bad(what + ": x=<v>, y=<v> or z=<v> expected, got '" + s + "'");
    return {s[0] - 'x', number(s.substr(2), what)};
}

// <obj>:<keys.npy>:<fps>, where a Windows path's drive letter (C:\ or C:/) is not a separator
ExtraSpec extra_spec(const std::string& s) {
    std::vector<std::string> parts;
    for (const std::string& p : split(s, ':')) {
        if (!parts.empty() && parts.back().size() == 1 && std::isalpha(static_cast<unsigned char>(parts.back()[0])) && !p.empty() &&
            (p[0] == '\\' || p[0] == '/'))
            parts.back() += ":" + p;
        else
            parts.push_back(p);
    }
    if (parts.size() != 3 || parts[0].empty() || parts[1].empty()) bad("--extra-mesh: <obj>:<keys.npy>:<fps> expected, got '" + s + "'");
    return {parts[0], parts[1], number(parts[2], "--extra-mesh's key rate")};
}

// xmin,ymin,zmin,xmax,ymax,zmax with each min below its max
Box3 box_spec(const std::string& s, const std::string& what) {
    const std::vector<double> n = numbers(s, 6, what);
    if (!(n[0] < n[3] && n[1] < n[4] && n[2] < n[5])) bad(what + ": xmin < xmax, ymin < ymax and zmin < zmax expected");
    Box3 b;
    b.extend(Eigen::Vector3d(n[0], n[1], n[2]));
    b.extend(Eigen::Vector3d(n[3], n[4], n[5]));
    return b;
}

void frames_spec(const std::string& s, Options& o) {
    const std::vector<std::string> p = split(s, ':');
    if (p.size() == 1) {
        o.frame_begin = integer(p[0], "--frames");
        o.frame_end = o.frame_begin + 1;
        return;
    }
    if (p.size() > 3) bad("--frames: a:b[:step] expected, got '" + s + "'");
    o.frame_begin = p[0].empty() ? 0 : integer(p[0], "--frames");
    o.frame_end = p[1].empty() ? INT_MAX : integer(p[1], "--frames");
    o.frame_step = p.size() == 3 && !p[2].empty() ? integer(p[2], "--frames' step") : 1;
    if (o.frame_step < 1) bad("--frames: the step must be >= 1");
}

}  // namespace

Options parse_options(int argc, char** argv) {
    Options o;
    if (argc < 2 || std::string(argv[1]) == "--help" || std::string(argv[1]) == "-h") bad("");
    o.run_dir = argv[1];
    if (o.run_dir.rfind("--", 0) == 0) bad("the run directory comes first, got " + o.run_dir);
    for (int i = 2; i < argc; ++i) {
        const std::string a = argv[i];
        if (i + 1 >= argc) bad(a + ": a value expected (or an unknown argument)");
        const std::string v = argv[++i];
        if (a == "--record") o.record_dir = v;
        else if (a == "--camera") o.camera = v;
        else if (a == "--frames") frames_spec(v, o);
        else if (a == "--field") {
            if (!aero_view::parse_field(v, o.field)) bad("--field: speed, pressure, dye or vor expected, got '" + v + "'");
        } else if (a == "--slice") {
            o.slice = axis_value(v, "--slice");
            o.slice_given = true;
        } else if (a == "--extra-mesh") o.extras.push_back(extra_spec(v));
        else if (a == "--cylinder") {
            const std::vector<double> n = numbers(v, 8, "--cylinder");
            Cylinder c{{n[0], n[1], n[2]}, {n[3], n[4], n[5]}, n[6], n[7]};
            if (c.a.norm() == 0 || !(c.r > 0) || !(c.len > 0)) bad("--cylinder: a non-zero axis, r > 0 and len > 0 expected");
            c.a.normalize();
            o.cylinders.push_back(c);
        } else if (a == "--box") o.boxes.push_back(box_spec(v, "--box"));
        else if (a == "--view-box") o.view_box = box_spec(v, "--view-box");
        else if (a == "--follow") {
            if (v != "plane") bad("--follow: plane expected, got '" + v + "'");
            o.follow = v;
        }
        else if (a == "--plane") o.planes.push_back(axis_value(v, "--plane"));
        else if (a == "--size") {
            const size_t x = v.find('x');
            if (x == std::string::npos) bad("--size: WxH expected, got '" + v + "'");
            o.width = integer(v.substr(0, x), "--size");
            o.height = integer(v.substr(x + 1), "--size");
            if (o.width < 64 || o.height < 64 || o.width > 8192 || o.height > 8192) bad("--size: 64 to 8192 pixels each way");
        } else if (a == "--range") {
            const size_t c = v.find(':', 1);   // a lower bound may be negative
            if (c == std::string::npos) bad("--range: lo:hi expected, got '" + v + "'");
            o.range_lo = number(v.substr(0, c), "--range");
            o.range_hi = number(v.substr(c + 1), "--range");
            if (!(o.range_lo < o.range_hi)) bad("--range: lo < hi expected");
            o.range_given = true;
        } else if (a == "--dye-min") {
            o.dye_min = number(v, "--dye-min");
            if (!(o.dye_min > 0)) bad("--dye-min: a number > 0 expected (0 would draw every cell of the domain)");
        } else bad("unknown argument " + a);
    }
    // a camera file is read and checked here, before the window exists (a mistyped name fails at once, not after the window)
    if (o.camera != "side" && o.camera != "three_quarter") o.camera_file = read_camera_file(o.camera);
    return o;
}

// polyscope's view JSON (ctrl-c in the window copies it, the panel's "save camera" writes it: viewMat, fov, the clip ratios; its
// window size is ignored, --size sets that), or {"position", "target", "up", "fov"}
CameraFile read_camera_file(const std::string& path) {
    const std::string what = "--camera " + path;
    std::ifstream in(path);
    if (!in) bad(what + ": cannot open (side, three_quarter or a JSON file)");
    json j;
    try {
        in >> j;
    } catch (const std::exception& e) {
        bad(what + ": not JSON (" + e.what() + ")");
    }
    if (!j.is_object()) bad(what + ": a JSON object expected");
    const auto num = [&](const json& v, const std::string& key) {
        if (!v.is_number()) bad(what + ": " + key + " is not a number");
        const double x = v.get<double>();
        if (!std::isfinite(x)) bad(what + ": " + key + " is not finite");
        return x;
    };
    const auto list = [&](const char* key, size_t n) {
        const json& v = j.at(key);
        if (!v.is_array() || v.size() != n) bad(what + ": " + key + " needs " + std::to_string(n) + " numbers");
        std::vector<double> out;
        for (size_t i = 0; i < n; ++i) out.push_back(num(v[i], key));
        return out;
    };
    CameraFile c;
    c.path = path;
    if (j.contains("viewMat")) {
        const std::vector<double> m = list("viewMat", 16);
        std::copy(m.begin(), m.end(), c.view_matrix.begin());
        c.has_view_matrix = true;
        if (j.contains("nearClipRatio")) c.near_clip_ratio = num(j.at("nearClipRatio"), "nearClipRatio");
        if (j.contains("farClipRatio")) c.far_clip_ratio = num(j.at("farClipRatio"), "farClipRatio");
        if (c.near_clip_ratio && !(*c.near_clip_ratio > 0)) bad(what + ": nearClipRatio must be > 0");
        if (c.far_clip_ratio && !(*c.far_clip_ratio > 0)) bad(what + ": farClipRatio must be > 0");
    } else if (j.contains("position") && j.contains("target")) {
        const auto v3 = [&](const char* key) {
            const std::vector<double> v = list(key, 3);
            return Eigen::Vector3d(v[0], v[1], v[2]);
        };
        c.position = v3("position");
        c.target = v3("target");
        if (j.contains("up")) c.up = v3("up");
        const Eigen::Vector3d f = c.target - c.position;
        if (!(f.norm() > 0)) bad(what + ": position and target coincide");
        if (!(c.up.cross(f).norm() > 1e-9 * c.up.norm() * f.norm())) bad(what + ": up is zero or along the view direction");
    } else {
        bad(what + ": neither polyscope's view (viewMat, fov) nor position and target");
    }
    if (j.contains("fov")) c.fov = num(j.at("fov"), "fov");
    if (!(c.fov > 0 && c.fov < 180)) bad(what + ": fov must lie between 0 and 180 degrees");
    return c;
}

std::string asset_path(const std::string& p) {
    if (fs::exists(p)) return p;
    const fs::path a = fs::path(CS_ASSET_PATH) / p;
    return fs::exists(a) ? a.string() : p;
}

// the selected frames: the run's frames (with a surface, else with a dump) in [begin, end) on the step from begin
std::vector<int> select_frames(const Run& run, const Options& o) {
    std::vector<int> out;
    for (const int f : run.frames())
        if (f >= o.frame_begin && f < o.frame_end && (f - o.frame_begin) % o.frame_step == 0) out.push_back(f);
    return out;
}

}  // namespace aero_view
