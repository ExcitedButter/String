// sheets.h: the OBJ reader, the rigid motions and the strict parse of the scene's "sheets" (host code).
#include "sheets.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>

namespace air {
namespace {

constexpr double kPi = 3.14159265358979323846;

[[noreturn]] void Fail(const std::string& what) { throw std::runtime_error(what); }

// a vertex index of an "f" line: "i", "i/t", "i//n" or "i/t/n", 1-based or negative (relative); returns it 0-based
int FaceIndex(const std::string& token, int n_vertices, const std::string& where) {
    const std::string head = token.substr(0, token.find('/'));
    char* end = nullptr;
    const long k = std::strtol(head.c_str(), &end, 10);
    if (head.empty() || *end != '\0') Fail(where + ": bad face index \"" + token + "\"");
    const long i = k > 0 ? k - 1 : (k < 0 ? n_vertices + k : -1);
    if (i < 0 || i >= n_vertices) Fail(where + ": face index " + head + " outside the " + std::to_string(n_vertices) + " vertices read so far");
    return int(i);
}

// the rotation of v about the unit axis a by the angle phi (Rodrigues), into r
void Rotate(const double a[3], double phi, const double v[3], double r[3]) {
    const double c = std::cos(phi), s = std::sin(phi);
    const double dot = a[0] * v[0] + a[1] * v[1] + a[2] * v[2];
    const double cross[3] = {a[1] * v[2] - a[2] * v[1], a[2] * v[0] - a[0] * v[2], a[0] * v[1] - a[1] * v[0]};
    for (int k = 0; k < 3; ++k) r[k] = v[k] * c + cross[k] * s + a[k] * dot * (1 - c);
}

// the rotation of the unit quaternion q = (w, x, y, z) applied to v, into r
void RotateByQuaternion(const double q[4], const double v[3], double r[3]) {
    const double w = q[0], x = q[1], y = q[2], z = q[3];
    const double m[3][3] = {{1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)},
                            {2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)},
                            {2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)}};
    for (int k = 0; k < 3; ++k) r[k] = m[k][0] * v[0] + m[k][1] * v[1] + m[k][2] * v[2];
}

// ------------------------------------------------------------------------------------------------- the strict parse

std::string Dump(const nlohmann::json& v) { return v.dump(); }

void CheckKeys(const nlohmann::json& obj, const std::string& where, std::initializer_list<const char*> allowed) {
    for (auto it = obj.begin(); it != obj.end(); ++it) {
        bool ok = false;
        for (const char* a : allowed) ok = ok || it.key() == a;
        if (!ok) Fail("box scene: " + where + ": unknown key " + it.key());
    }
}

const nlohmann::json& Required(const nlohmann::json& obj, const std::string& where, const char* key) {
    if (!obj.contains(key)) Fail("box scene: " + where + ": missing key " + key);
    return obj.at(key);
}

double Number(const nlohmann::json& v, const std::string& name) {
    if (!v.is_number()) Fail("box scene: " + name + " must be a number, got " + Dump(v));
    const double x = v.get<double>();
    if (!std::isfinite(x)) Fail("box scene: " + name + " must be finite, got " + Dump(v));
    return x;
}

void Vector(const nlohmann::json& v, const std::string& name, int n, double* out) {
    if (!v.is_array() || int(v.size()) != n) Fail("box scene: " + name + " must be a list of " + std::to_string(n) + " numbers, got " + Dump(v));
    for (int k = 0; k < n; ++k) out[k] = Number(v.at(k), name + "[" + std::to_string(k) + "]");
}

// normalises a vector of n entries in place; refuses a zero one
void Normalise(double* a, int n, const std::string& name) {
    double s = 0;
    for (int k = 0; k < n; ++k) s += a[k] * a[k];
    if (!(s > 0)) Fail("box scene: " + name + " must not be zero");
    s = std::sqrt(s);
    for (int k = 0; k < n; ++k) a[k] /= s;
}

Motion ParseMotion(const nlohmann::json& m, const std::string& where) {
    if (!m.is_object()) Fail("box scene: " + where + " must be an object, got " + Dump(m));
    const nlohmann::json& type = Required(m, where, "type");
    if (!type.is_string()) Fail("box scene: " + where + ".type must be a string, got " + Dump(type));
    const std::string t = type.get<std::string>();
    Motion motion;
    if (t == "static") {
        CheckKeys(m, where, {"type"});
        motion.type = Motion::Type::Static;
    } else if (t == "oscillate") {
        CheckKeys(m, where, {"type", "axis", "amplitude", "frequency"});
        motion.type = Motion::Type::Oscillate;
        Vector(Required(m, where, "axis"), where + ".axis", 3, motion.axis);
        Normalise(motion.axis, 3, where + ".axis");
        motion.amplitude = Number(Required(m, where, "amplitude"), where + ".amplitude");
        motion.frequency = Number(Required(m, where, "frequency"), where + ".frequency");
        if (motion.amplitude < 0) Fail("box scene: " + where + ".amplitude must be >= 0, got " + Dump(m.at("amplitude")));
        if (!(motion.frequency > 0)) Fail("box scene: " + where + ".frequency must be > 0, got " + Dump(m.at("frequency")));
    } else if (t == "impulsive") {
        CheckKeys(m, where, {"type", "velocity"});
        motion.type = Motion::Type::Impulsive;
        Vector(Required(m, where, "velocity"), where + ".velocity", 3, motion.velocity);
    } else if (t == "rotate") {
        CheckKeys(m, where, {"type", "axis", "point", "rate"});
        motion.type = Motion::Type::Rotate;
        Vector(Required(m, where, "axis"), where + ".axis", 3, motion.axis);
        Normalise(motion.axis, 3, where + ".axis");
        Vector(Required(m, where, "point"), where + ".point", 3, motion.point);
        motion.rate = Number(Required(m, where, "rate"), where + ".rate");
    } else if (t == "keyframes") {
        CheckKeys(m, where, {"type", "keyframes"});
        motion.type = Motion::Type::Keyframes;
        const nlohmann::json& keys = Required(m, where, "keyframes");
        if (!keys.is_array() || keys.empty()) Fail("box scene: " + where + ".keyframes must be a non-empty list, got " + Dump(keys));
        for (size_t k = 0; k < keys.size(); ++k) {
            const std::string kw = where + ".keyframes[" + std::to_string(k) + "]";
            const nlohmann::json& key = keys.at(k);
            if (!key.is_object()) Fail("box scene: " + kw + " must be an object, got " + Dump(key));
            CheckKeys(key, kw, {"t", "translation", "quaternion"});
            Keyframe f;
            f.t = Number(Required(key, kw, "t"), kw + ".t");
            Vector(Required(key, kw, "translation"), kw + ".translation", 3, f.translation);
            Vector(Required(key, kw, "quaternion"), kw + ".quaternion", 4, f.quaternion);
            Normalise(f.quaternion, 4, kw + ".quaternion");
            if (!motion.keyframes.empty() && !(f.t > motion.keyframes.back().t))
                Fail("box scene: " + kw + ".t must be greater than the previous key's, got " + Dump(key.at("t")));
            motion.keyframes.push_back(f);
        }
    } else {
        Fail("box scene: " + where + ".type must be static, oscillate, impulsive, rotate or keyframes, got " + Dump(type));
    }
    return motion;
}

}  // namespace

ObjMesh ReadObj(const std::string& path) {
    std::ifstream in(path);
    if (!in) Fail("ReadObj: cannot open " + path);
    ObjMesh mesh;
    std::string line;
    for (int line_no = 1; std::getline(in, line); ++line_no) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        std::istringstream ls(line);
        std::string tag;
        if (!(ls >> tag)) continue;
        const std::string where = path + ":" + std::to_string(line_no);
        if (tag == "v") {
            std::string tok[3];
            for (auto& s : tok)
                if (!(ls >> s)) Fail(where + ": a vertex needs three coordinates");
            for (const auto& s : tok) {
                char* end = nullptr;
                const double c = std::strtod(s.c_str(), &end);
                if (*end != '\0' || !std::isfinite(c)) Fail(where + ": bad coordinate \"" + s + "\"");
                mesh.x.push_back(c);
            }
        } else if (tag == "f") {
            std::vector<int> face;
            for (std::string tok; ls >> tok;) face.push_back(FaceIndex(tok, mesh.n_vertices(), where));
            if (face.size() < 3) Fail(where + ": a face needs at least three vertices");
            for (size_t k = 1; k + 1 < face.size(); ++k) mesh.tris.insert(mesh.tris.end(), {face[0], face[k], face[k + 1]});
        }
    }
    if (in.bad()) Fail("ReadObj: error reading " + path);
    if (mesh.tris.empty()) Fail("ReadObj: " + path + " has no face");
    return mesh;
}

double MeshArea(const ObjMesh& mesh) {
    double area = 0;
    for (int t = 0; t < mesh.n_triangles(); ++t) {
        const double* a = &mesh.x[3 * mesh.tris[3 * t]];
        const double* b = &mesh.x[3 * mesh.tris[3 * t + 1]];
        const double* c = &mesh.x[3 * mesh.tris[3 * t + 2]];
        const double u[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]}, v[3] = {c[0] - a[0], c[1] - a[1], c[2] - a[2]};
        const double n[3] = {u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]};
        area += 0.5 * std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
    }
    return area;
}

void Evaluate(const Motion& motion, const std::vector<double>& x0, double t, std::vector<double>& x) {
    const size_t n = x0.size() / 3;
    x.resize(x0.size());
    switch (motion.type) {
    case Motion::Type::Static:
        x = x0;
        return;
    case Motion::Type::Oscillate: {
        const double s = motion.amplitude * std::sin(2 * kPi * motion.frequency * t);
        for (size_t i = 0; i < n; ++i)
            for (int k = 0; k < 3; ++k) x[3 * i + k] = x0[3 * i + k] + s * motion.axis[k];
        return;
    }
    case Motion::Type::Impulsive: {
        const double s = t < 0 ? 0.0 : t;
        for (size_t i = 0; i < n; ++i)
            for (int k = 0; k < 3; ++k) x[3 * i + k] = x0[3 * i + k] + motion.velocity[k] * s;
        return;
    }
    case Motion::Type::Rotate: {
        for (size_t i = 0; i < n; ++i) {
            const double r[3] = {x0[3 * i] - motion.point[0], x0[3 * i + 1] - motion.point[1], x0[3 * i + 2] - motion.point[2]};
            double q[3];
            Rotate(motion.axis, motion.rate * t, r, q);
            for (int k = 0; k < 3; ++k) x[3 * i + k] = motion.point[k] + q[k];
        }
        return;
    }
    case Motion::Type::Keyframes: {
        const std::vector<Keyframe>& keys = motion.keyframes;
        double q[4], T[3];
        if (keys.size() == 1 || t <= keys.front().t) {
            std::copy(keys.front().quaternion, keys.front().quaternion + 4, q);
            std::copy(keys.front().translation, keys.front().translation + 3, T);
        } else if (t >= keys.back().t) {
            std::copy(keys.back().quaternion, keys.back().quaternion + 4, q);
            std::copy(keys.back().translation, keys.back().translation + 3, T);
        } else {
            size_t k = 1;
            while (keys[k].t < t) ++k;   // keys[k - 1].t < t <= keys[k].t
            const Keyframe &a = keys[k - 1], &b = keys[k];
            const double s = (t - a.t) / (b.t - a.t);
            const double dot = a.quaternion[0] * b.quaternion[0] + a.quaternion[1] * b.quaternion[1] + a.quaternion[2] * b.quaternion[2] +
                               a.quaternion[3] * b.quaternion[3];
            const double sign = dot < 0 ? -1.0 : 1.0;   // the shorter way round
            double norm = 0;
            for (int c = 0; c < 4; ++c) {
                q[c] = (1 - s) * a.quaternion[c] + s * sign * b.quaternion[c];
                norm += q[c] * q[c];
            }
            norm = std::sqrt(norm);
            for (int c = 0; c < 4; ++c) q[c] /= norm;
            for (int c = 0; c < 3; ++c) T[c] = (1 - s) * a.translation[c] + s * b.translation[c];
        }
        for (size_t i = 0; i < n; ++i) {
            double r[3];
            RotateByQuaternion(q, &x0[3 * i], r);
            for (int k = 0; k < 3; ++k) x[3 * i + k] = r[k] + T[k];
        }
        return;
    }
    }
}

std::vector<double> SheetSet::positions(double t) const {
    std::vector<double> x(size_t(3) * n_vertices), xs;
    for (size_t s = 0; s < sheets.size(); ++s) {
        Evaluate(sheets[s].motion, sheets[s].rest.x, t, xs);
        std::copy(xs.begin(), xs.end(), x.begin() + size_t(3) * vertex_offset[s]);
    }
    return x;
}

std::vector<double> SheetSet::velocity(double t, double h) const {
    const std::vector<double> a = positions(t), b = positions(t + h);
    std::vector<double> v(a.size());
    for (size_t k = 0; k < v.size(); ++k) v[k] = (b[k] - a[k]) / h;
    return v;
}

double SheetSet::band_area() const {
    const std::vector<double> x = positions(0.0);
    double s = 0;
    for (int t = 0; t < n_triangles(); ++t) {
        const double* a = &x[3 * tris[3 * t]];
        const double* b = &x[3 * tris[3 * t + 1]];
        const double* c = &x[3 * tris[3 * t + 2]];
        const double u[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]}, v[3] = {c[0] - a[0], c[1] - a[1], c[2] - a[2]};
        const double n[3] = {u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]};
        s += 0.5 * (std::abs(n[0]) + std::abs(n[1]) + std::abs(n[2]));   // A_t (|n_x| + |n_y| + |n_z|) with n_t = n / |n|
    }
    return s;
}

SheetSet LoadSheets(const nlohmann::json& sheets) {
    if (!sheets.is_array()) Fail("box scene: sheets must be a list, got " + Dump(sheets));
    SheetSet set;
    for (size_t s = 0; s < sheets.size(); ++s) {
        const std::string where = "sheets[" + std::to_string(s) + "]";
        const nlohmann::json& e = sheets.at(s);
        if (!e.is_object()) Fail("box scene: " + where + " must be an object, got " + Dump(e));
        CheckKeys(e, where, {"mesh", "sigma_s", "known", "motion"});
        SceneSheet sheet;
        const nlohmann::json& mesh = Required(e, where, "mesh");
        if (!mesh.is_string()) Fail("box scene: " + where + ".mesh must be a string, got " + Dump(mesh));
        sheet.mesh = mesh.get<std::string>();
        if (e.contains("known")) {
            if (!e.at("known").is_boolean()) Fail("box scene: " + where + ".known must be true or false, got " + Dump(e.at("known")));
            sheet.known = e.at("known").get<bool>();
        }
        if (e.contains("sigma_s")) {
            sheet.sigma_s = Number(e.at("sigma_s"), where + ".sigma_s");
            if (!(sheet.sigma_s > 0)) Fail("box scene: " + where + ".sigma_s must be > 0, got " + Dump(e.at("sigma_s")));
        } else if (!sheet.known) {
            Fail("box scene: " + where + ": missing key sigma_s (required unless known is true)");
        }
        sheet.motion = ParseMotion(Required(e, where, "motion"), where + ".motion");
        try {
            sheet.rest = ReadObj(sheet.mesh);
        } catch (const std::exception& err) {
            Fail("box scene: " + where + ".mesh: " + err.what());
        }
        set.vertex_offset.push_back(set.n_vertices);
        for (int k : sheet.rest.tris) set.tris.push_back(set.n_vertices + k);
        set.sigma_s.insert(set.sigma_s.end(), size_t(sheet.rest.n_triangles()), sheet.sigma_s);
        set.known.insert(set.known.end(), size_t(sheet.rest.n_vertices()), uint8_t(sheet.known ? 1 : 0));
        set.n_vertices += sheet.rest.n_vertices();
        set.sheets.push_back(std::move(sheet));
    }
    return set;
}

}  // namespace air
