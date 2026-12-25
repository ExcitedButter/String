// aero_view's run loader; see run_data.h.
#include "run_data.h"

#include "geometry/mesh.h"
#include "scene/scene.h"
#include "scene/scene_desc.h"
#include "../../ext/cnpy/cnpy.h"   // cnpy exports no include directory of its own (as src/scene/scene.cpp includes it)

#include <nlohmann/json.hpp>
#include <spdlog/spdlog.h>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <system_error>

namespace aero_view {

namespace fs = std::filesystem;
using nlohmann::json;

namespace {

[[noreturn]] void fail(const std::string& what) { throw std::runtime_error("aero_view: " + what); }

// the number of a file named <prefix><digits><suffix>, -1 for any other name (a .tmp of an unfinished dump among them)
long long numbered(const std::string& name, const std::string& prefix, const std::string& suffix) {
    if (name.size() <= prefix.size() + suffix.size()) return -1;
    if (name.compare(0, prefix.size(), prefix) != 0) return -1;
    if (name.compare(name.size() - suffix.size(), suffix.size(), suffix) != 0) return -1;
    const std::string digits = name.substr(prefix.size(), name.size() - prefix.size() - suffix.size());
    if (digits.empty() || digits.size() > 9) return -1;
    for (char c : digits)
        if (c < '0' || c > '9') return -1;
    return std::stoll(digits);
}

std::string read_text(const fs::path& p) {
    std::ifstream in(p, std::ios::binary);
    if (!in) fail(p.string() + ": cannot open");
    std::ostringstream s;
    s << in.rdbuf();
    return s.str();
}

Eigen::Vector3d vec3(const json& j, const char* where) {
    if (!j.is_array() || j.size() != 3) fail(std::string("resolved_config.json: ") + where + " is not a list of 3 numbers");
    return {j[0].get<double>(), j[1].get<double>(), j[2].get<double>()};
}

}  // namespace

Eigen::MatrixXd SurfacePart::rows(const Eigen::Matrix3Xd& X) const {
    Eigen::MatrixXd R(Eigen::Index(points.size()), 3);
    for (size_t i = 0; i < points.size(); ++i) R.row(Eigen::Index(i)) = X.col(points[i]).transpose();
    return R;
}

Eigen::Vector3d SurfacePart::centroid(const Eigen::Matrix3Xd& X) const {
    Eigen::Vector3d c = Eigen::Vector3d::Zero();
    for (const int p : points) c += X.col(p);
    return points.empty() ? c : Eigen::Vector3d(c / double(points.size()));
}

Eigen::Matrix3Xd KeyframedMesh::at(double t) const {
    const int n = int(keys.size());
    const double s = std::max(0.0, t * fps);   // the fractional key index
    const double kf = std::floor(s);
    if (n == 1 || kf >= double(n - 1)) return keys.back();   // the last key held
    const size_t k = size_t(kf);
    const double w = s - kf;
    if (w == 0.0) return keys[k];
    return keys[k] + w * (keys[k + 1] - keys[k]);
}

Box3 KeyframedMesh::bounds() const {
    Box3 b;
    for (const Eigen::Matrix3Xd& K : keys) b.extend_points(K);
    return b;
}

KeyframedMesh load_keyframed_mesh(const std::string& obj, const std::string& npy, double fps) {
    if (!(fps > 0) || !std::isfinite(fps)) fail("--extra-mesh " + obj + ": the key rate must be > 0 keys/s");
    const cs::TriMesh mesh = cs::load_tri_mesh(obj);   // throws std::runtime_error naming the file
    cnpy::NpyArray arr;
    try {
        arr = cnpy::npy_load(npy);
    } catch (const std::exception& e) {
        fail(npy + ": cannot load the keys: " + e.what());
    }
    if (arr.shape.size() != 3 || arr.shape[2] != 3) fail(npy + ": the keys must have the shape [keys, n, 3]");
    if (arr.fortran_order) fail(npy + ": a Fortran-ordered array is not supported");
    const size_t n_keys = arr.shape[0], n = arr.shape[1];
    if (n_keys == 0) fail(npy + ": no keys");
    if (n != size_t(mesh.V.cols()))
        fail(npy + ": " + std::to_string(n) + " points per key, but " + obj + " has " + std::to_string(mesh.V.cols()));
    KeyframedMesh m;
    m.name = fs::path(obj).stem().string();
    m.fps = fps;
    m.F = mesh.F.transpose();
    m.keys.resize(n_keys);
    if (arr.word_size == 8) {
        const double* p = arr.data<double>();
        for (size_t k = 0; k < n_keys; ++k) m.keys[k] = Eigen::Map<const Eigen::Matrix3Xd>(p + k * n * 3, 3, Eigen::Index(n));
    } else if (arr.word_size == 4) {
        const float* p = arr.data<float>();
        for (size_t k = 0; k < n_keys; ++k)
            m.keys[k] = Eigen::Map<const Eigen::Matrix3Xf>(p + k * n * 3, 3, Eigen::Index(n)).cast<double>();
    } else {
        fail(npy + ": element size " + std::to_string(arr.word_size) + " (float32 or float64 expected)");
    }
    return m;
}

Run::Run(const fs::path& dir) : dir_(fs::absolute(dir)) {
    if (!fs::is_directory(dir_)) fail(dir_.string() + ": not a directory");
    read_config();
    scan_files();
    if (frames().empty()) fail(dir_.string() + ": no surface_<n>.bgeo and no fluid<NNNN>.airdump in it");
    split_surface();
}

void Run::read_config() {
    const fs::path cfg = dir_ / "resolved_config.json";
    if (!fs::exists(cfg)) fail(cfg.string() + ": missing (aero_run and cs_run write it into their output directory)");
    config_text_ = read_text(cfg);
    try {
        const json j = json::parse(config_text_);
        dt_ = j.at("simulation").at("dt").get<double>();
        const auto coupling = j.find("coupling");
        if (coupling != j.end() && coupling->is_object()) ledger_csv_ = coupling->value("ledger_csv", ledger_csv_);
        const auto air = j.find("air");
        if (air != j.end() && air->is_object()) {
            has_air_ = true;
            const json scene = air->value("scene", json::object());
            dump_stride_ = scene.value("dump_stride", 1);   // the air's key, default 1 (src/couple/coupled_run.cu)
            const json box = scene.value("box", json::object());
            rho_ = box.value("rho", 1.2);                    // the box scene's default (src/air/README.md)
            const json tiles = box.value("domain_tiles", json::array());
            if (tiles.is_array() && tiles.size() == 3)
                for (int k = 0; k < 3; ++k) domain_tiles_[k] = tiles[size_t(k)].get<int>();
            for (const json& s : box.value("solids", json::array())) {
                AirSolid a;
                a.shape = s.value("shape", std::string());
                if (s.contains("center")) a.center = vec3(s.at("center"), "a solid's center");
                if (s.contains("axis")) a.axis = vec3(s.at("axis"), "a solid's axis").normalized();
                if (s.contains("size")) a.size = vec3(s.at("size"), "a solid's size");
                a.radius = s.value("radius", 0.0);
                a.length = s.value("length", 0.0);
                a.outlet = s.contains("outlet");
                solids_.push_back(a);
            }
        }
    } catch (const json::exception& e) {
        fail(cfg.string() + ": " + e.what());
    }
    if (!(dt_ > 0)) fail(cfg.string() + ": simulation.dt must be > 0");
}

void Run::scan_files() {
    std::vector<std::pair<int, std::string>> dumps;
    for (const fs::directory_entry& e : fs::directory_iterator(dir_)) {
        if (!e.is_regular_file()) continue;
        const std::string name = e.path().filename().string();
        long long n = numbered(name, "surface_", ".bgeo");
        if (n >= 0) surface_frames_.push_back(int(n));
        n = numbered(name, "fluid", ".airdump");
        if (n >= 0) dumps.emplace_back(int(n), name);
    }
    std::sort(surface_frames_.begin(), surface_frames_.end());
    std::sort(dumps.begin(), dumps.end());
    for (const auto& [n, name] : dumps) {
        dump_frames_.push_back(n);
        dump_names_.push_back(name);
    }
}

int Run::dump_for(int frame) const {
    const auto it = std::upper_bound(dump_frames_.begin(), dump_frames_.end(), frame);
    return it == dump_frames_.begin() ? -1 : *(it - 1);
}

fs::path Run::dump_path(int dump_frame) const {
    const auto it = std::lower_bound(dump_frames_.begin(), dump_frames_.end(), dump_frame);
    if (it == dump_frames_.end() || *it != dump_frame) fail("no dump of frame " + std::to_string(dump_frame));
    return dir_ / dump_names_[size_t(it - dump_frames_.begin())];
}

void Run::read_ledger() const {
    ledger_read_ = true;
    const fs::path p = dir_ / ledger_csv_;
    std::ifstream in(p);
    if (!in) {
        spdlog::info("aero_view: {}: no ledger, so the step length h (and the pressure -rho pc / h) is unknown", p.string());
        return;
    }
    std::string line;
    std::getline(in, line);
    if (!line.empty() && line.back() == '\r') line.pop_back();
    int col_t = -1, col_h = -1, n_cols = 0;
    {
        std::stringstream s(line);
        std::string name;
        for (; std::getline(s, name, ','); ++n_cols) {
            if (name == "t") col_t = n_cols;
            if (name == "h") col_h = n_cols;
        }
    }
    if (col_t < 0 || col_h < 0) {
        spdlog::warn("aero_view: {}: no columns t and h in its header, so the step length h is unknown", p.string());
        return;
    }
    size_t line_no = 1;
    while (std::getline(in, line)) {
        ++line_no;
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty()) continue;
        double t = NAN, h = NAN;
        int col = 0;
        size_t start = 0;
        while (start <= line.size() && col <= std::max(col_t, col_h)) {
            size_t end = line.find(',', start);
            if (end == std::string::npos) end = line.size();
            if (col == col_t || col == col_h) {
                double v = NAN;
                const auto r = std::from_chars(line.data() + start, line.data() + end, v);
                if (r.ec != std::errc()) v = NAN;
                (col == col_t ? t : h) = v;
            }
            start = end + 1;
            ++col;
        }
        if (!std::isfinite(t) || !(h > 0)) {
            spdlog::warn("aero_view: {}: line {} has no valid t and h; the ledger is read up to it", p.string(), line_no);
            break;
        }
        ledger_t_.push_back(t);
        ledger_h_.push_back(h);
    }
}

double Run::step_h(int frame) const {
    if (frame <= 0) return NAN;
    if (!ledger_read_) read_ledger();
    const double T = time(frame);
    // the rows' midpoints t + h/2 increase strictly (t_{i+1} = t_i + h_i); the frame's last step is the last one before T
    size_t lo = 0, hi = ledger_t_.size();
    while (lo < hi) {
        const size_t mid = (lo + hi) / 2;
        if (ledger_t_[mid] + 0.5 * ledger_h_[mid] < T) lo = mid + 1;
        else hi = mid;
    }
    if (lo == 0) return NAN;
    const double t = ledger_t_[lo - 1], h = ledger_h_[lo - 1];
    if (std::abs(t + h - T) > 1e-6 * std::max(T, dt_))
        spdlog::warn("aero_view: frame {}: the ledger's last step before t = {:.9g} s ends at {:.9g} s", frame, T, t + h);
    return h;
}

Box3 Run::air_domain() const {
    Box3 b;
    if (!has_air_ || domain_tiles_[0] <= 0 || domain_tiles_[1] <= 0 || domain_tiles_[2] <= 0) return b;
    b.extend(Eigen::Vector3d(0.0, 0.0, 0.0));
    b.extend(Eigen::Vector3d(domain_tiles_[0], domain_tiles_[1], domain_tiles_[2]));
    return b;
}

const AirSolid* Run::dryer() const {
    for (const AirSolid& s : solids_)
        if (s.shape == "cylinder" && s.outlet) return &s;
    return nullptr;
}

void Run::load_surface(int frame, Eigen::Matrix3Xd& X) const {
    const fs::path p = dir_ / ("surface_" + std::to_string(frame) + ".bgeo");
    const cs::TriMesh m = cs::load_tri_mesh(p.string());   // throws std::runtime_error naming the file
    if (m.V.cols() != n_points_ || m.F.cols() != faces_.cols())
        fail(p.string() + ": " + std::to_string(m.V.cols()) + " points and " + std::to_string(m.F.cols()) + " triangles, the first frame's " +
             std::to_string(n_points_) + " and " + std::to_string(faces_.cols()));
    X = m.V;
}

void Run::split_surface() {
    if (surface_frames_.empty()) {
        split_note_ = "the run wrote no surface";
        return;
    }
    const fs::path first = dir_ / ("surface_" + std::to_string(surface_frames_.front()) + ".bgeo");
    const cs::TriMesh m = cs::load_tri_mesh(first.string());
    n_points_ = int(m.V.cols());
    faces_ = m.F;
    const Eigen::Index n_faces = faces_.cols();
    std::vector<char> collider(size_t(n_faces), 0);
    // the scene, rebuilt from the resolved configuration as the runner built it: surface triangle i of the bgeo is the scene's
    // surf_tris[i] (src/couple/coupled_run.cu and src/solver/run.cu write them in that order), of body surf_tri_body[i]
    try {
        const cs::SceneDesc desc = cs::parse_scene_desc(json::parse(config_text_), dir_.string());
        const cs::Scene scene = cs::build_scene(desc);
        bool same = scene.n_vertices == n_points_ && Eigen::Index(scene.surf_tris.size()) == n_faces;
        for (Eigen::Index f = 0; same && f < n_faces; ++f)
            for (int k = 0; k < 3; ++k) same = same && scene.surf_tris[size_t(f)][size_t(k)] == faces_(k, f);
        if (!same) {
            split_note_ = "the scene rebuilt from resolved_config.json does not match " + first.filename().string() +
                          ": the whole surface is drawn as the shell";
        } else {
            int n_coll = 0;
            for (Eigen::Index f = 0; f < n_faces; ++f) {
                const int body = scene.surf_tri_body[size_t(f)];
                collider[size_t(f)] = scene.bodies[size_t(body)].kind == cs::BodyKind::Collider ? 1 : 0;
                n_coll += collider[size_t(f)];
            }
            split_note_ = "the scene rebuilt from resolved_config.json: " + std::to_string(n_faces - n_coll) + " triangles of the bodies, " +
                          std::to_string(n_coll) + " of the colliders";
            split_ok_ = true;
        }
    } catch (const std::exception& e) {
        split_note_ = std::string("the scene could not be rebuilt from resolved_config.json (") + e.what() +
                      "): the whole surface is drawn as the shell";
    }
    auto part = [&](char which) {
        SurfacePart p;
        std::vector<int> local(size_t(n_points_), -1);
        Eigen::Index n = 0;
        for (Eigen::Index f = 0; f < n_faces; ++f) {
            if (collider[size_t(f)] != which) continue;
            ++n;
            for (int k = 0; k < 3; ++k) local[size_t(faces_(k, f))] = 0;
        }
        for (int v = 0; v < n_points_; ++v)
            if (local[size_t(v)] == 0) {
                local[size_t(v)] = int(p.points.size());
                p.points.push_back(v);
            }
        p.F.resize(n, 3);
        Eigen::Index r = 0;
        for (Eigen::Index f = 0; f < n_faces; ++f) {
            if (collider[size_t(f)] != which) continue;
            for (int k = 0; k < 3; ++k) p.F(r, k) = local[size_t(faces_(k, f))];
            ++r;
        }
        return p;
    };
    shell_ = part(0);
    colliders_ = part(1);
}

}  // namespace aero_view
