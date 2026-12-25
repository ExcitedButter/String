// The prescribed sheets of S2's own scenes (doc/aero-s2-spec.md sections 4.12 and 3.2; src/air/README.md, "Sheets"): a
// triangle mesh read from an OBJ file and a rigid motion per sheet, from the box scene's key "sheets". air::AirSolver
// loads them (step_prescribed); S3's sheets arrive through set_sheet and begin_step instead. Standard library and
// nlohmann json only, no Cirrus header: a test_air_* test may include it (to read a mesh, as test_air_walls does).
#pragma once
#include <cstdint>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

namespace air {

// a triangle mesh: x holds 3 coordinates per vertex (m), tris 3 0-based vertex indices per triangle
struct ObjMesh {
    std::vector<double> x;
    std::vector<int> tris;
    int n_vertices() const { return int(x.size() / 3); }
    int n_triangles() const { return int(tris.size() / 3); }
};

// the "v x y z" and "f i j k ..." lines of an OBJ file: a face index may carry "/vt/vn" (ignored) and may be negative
// (relative to the vertices read so far); a polygon of n > 3 vertices becomes the fan (v0, v_k, v_k+1); every other line
// (comments, vt, vn, o, g, s, usemtl, mtllib) is skipped. Throws std::runtime_error naming the file and the line for a
// file that cannot be read, a malformed number, an index out of range, a face of fewer than 3 vertices or a mesh
// without a triangle
ObjMesh ReadObj(const std::string& path);

// the sum of the triangles' areas (m^2), in double
double MeshArea(const ObjMesh& mesh);

// a rigid motion of a sheet's rest positions x0 (the OBJ's), t in s:
//   static     x = x0
//   oscillate  x = x0 + amplitude sin(2 pi frequency t) axis           (axis normalised)
//   impulsive  x = x0 for t < 0, x0 + velocity t from t = 0
//   rotate     x = point + R(axis, rate t) (x0 - point)                  (axis normalised, rate in rad/s, right-handed)
//   keyframes  x = R(q(t)) x0 + T(t): T linear and q normalised-linear between the keys (the shorter way round), the
//              first key's transform before it, the last key's after it; q = (w, x, y, z), normalised
struct Keyframe {
    double t = 0;
    double translation[3] = {0, 0, 0};
    double quaternion[4] = {1, 0, 0, 0};
};
struct Motion {
    enum class Type { Static, Oscillate, Impulsive, Rotate, Keyframes };
    Type type = Type::Static;
    double axis[3] = {0, 0, 1};
    double amplitude = 0, frequency = 0;
    double velocity[3] = {0, 0, 0};
    double point[3] = {0, 0, 0};
    double rate = 0;
    std::vector<Keyframe> keyframes;
};

// the positions at t of rest positions x0 (3 per vertex) under the motion, into x (resized)
void Evaluate(const Motion& motion, const std::vector<double>& x0, double t, std::vector<double>& x);

// one entry of the scene's "sheets": the mesh file, sigma_s (kg/m^2; 0 when absent, which only a known sheet may be),
// known (every vertex held or prescribed: the sheet's faces are solid faces, S2 section 4.1), the motion, and the mesh
struct SceneSheet {
    std::string mesh;
    double sigma_s = 0;
    bool known = false;
    Motion motion;
    ObjMesh rest;
};

// the scene's sheets as one mesh: sheet s's vertices are global vertices vertex_offset[s] ... in its order, its
// triangles follow the previous sheets' (global vertex indices); per triangle its sheet's sigma_s, per vertex its
// sheet's known flag
struct SheetSet {
    std::vector<SceneSheet> sheets;
    std::vector<int> vertex_offset;
    int n_vertices = 0;
    std::vector<int> tris;
    std::vector<double> sigma_s;
    std::vector<uint8_t> known;
    int n_triangles() const { return int(tris.size() / 3); }
    // every sheet's positions at t, 3 per global vertex (evaluate(t))
    std::vector<double> positions(double t) const;
    // the velocity over the step from t of size h, (x(t + h) - x(t)) / h, 3 per global vertex (S2 section 3.2)
    std::vector<double> velocity(double t, double h) const;
    // sum over the triangles of A_t (|n_x| + |n_y| + |n_z|) at t = 0 (m^2): the band's projected area, S2 section 6
    double band_area() const;
};

// the box scene's "sheets" list (scene.box.sheets), strictly: each entry is an object with the keys
//   mesh      required, the OBJ file (a relative path is relative to the working directory)
//   sigma_s   the sheet's areal density, a number > 0 (kg/m^2); required unless known is true
//   known     a boolean, default false
//   motion    required, an object with "type" static | oscillate | impulsive | rotate | keyframes and exactly that type's
//             keys: oscillate {axis [3], amplitude >= 0, frequency > 0}, impulsive {velocity [3]}, rotate {axis [3],
//             point [3], rate}, keyframes {keyframes: a non-empty list of {t, translation [3], quaternion [4]} with t
//             increasing}; an axis or a quaternion must not be zero
// An unknown key, a missing required key, a value of the wrong type or out of range throws std::runtime_error whose
// message names the key ("box scene: sheets[0].motion: unknown key amplitde"); so does a mesh that cannot be read
SheetSet LoadSheets(const nlohmann::json& sheets);

}  // namespace air
