// aero_view's drawing helpers; see render.h.
#include "render.h"

#include <glm/gtc/matrix_transform.hpp>   // translate
#include <polyscope/polyscope.h>
#include <polyscope/screenshot.h>
#include <polyscope/view.h>
#include <stb_image_write.h>   // polyscope's stb (its target stb): the PNGs are written compressed, polyscope's own are not

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace aero_view {

namespace fs = std::filesystem;

namespace {
constexpr double kPi = 3.14159265358979323846;
glm::vec3 glm3(const Eigen::Vector3d& v) { return {float(v.x()), float(v.y()), float(v.z())}; }
}  // namespace

// ---------------------------------------------------------------------------------------------------- the static primitives

// a closed cylinder from c - a len/2 to c + a len/2 (the air's cylinder solid: its intake and outlet discs), 48 sides
TriSoup cylinder_mesh(const Cylinder& cy) {
    const int n = 48;
    const Eigen::Vector3d seed = std::abs(cy.a.x()) < 0.9 ? Eigen::Vector3d::UnitX() : Eigen::Vector3d::UnitY();
    const Eigen::Vector3d u = cy.a.cross(seed).normalized(), w = cy.a.cross(u);
    TriSoup m;
    m.V.resize(2 * n + 2, 3);
    for (int e = 0; e < 2; ++e)
        for (int i = 0; i < n; ++i) {
            const double th = 2.0 * kPi * i / n;
            m.V.row(e * n + i) = (cy.c + (e ? 0.5 : -0.5) * cy.len * cy.a + cy.r * (std::cos(th) * u + std::sin(th) * w)).transpose();
        }
    m.V.row(2 * n) = (cy.c - 0.5 * cy.len * cy.a).transpose();
    m.V.row(2 * n + 1) = (cy.c + 0.5 * cy.len * cy.a).transpose();
    m.F.resize(4 * n, 3);
    for (int i = 0; i < n; ++i) {
        const int j = (i + 1) % n;
        m.F.row(4 * i) << i, j, n + j;
        m.F.row(4 * i + 1) << i, n + j, n + i;
        m.F.row(4 * i + 2) << 2 * n, j, i;
        m.F.row(4 * i + 3) << 2 * n + 1, n + i, n + j;
    }
    return m;
}

TriSoup box_mesh(const Box3& b) {
    TriSoup m;
    m.V.resize(8, 3);
    for (int i = 0; i < 8; ++i)
        m.V.row(i) << (i & 1 ? b.hi.x() : b.lo.x()), (i & 2 ? b.hi.y() : b.lo.y()), (i & 4 ? b.hi.z() : b.lo.z());
    m.F.resize(12, 3);
    m.F << 0, 2, 1, 1, 2, 3,   // z-
        4, 5, 6, 5, 7, 6,      // z+
        0, 1, 4, 1, 5, 4,      // y-
        2, 6, 3, 3, 6, 7,      // y+
        0, 4, 2, 2, 4, 6,      // x-
        1, 3, 5, 3, 7, 5;      // x+
    return m;
}

// the plane {x_axis = v} as a quad over the view box, grown by half its size each way
TriSoup plane_quad(const AxisValue& pl, const Box3& view) {
    const int a = pl.axis, p = (a + 1) % 3, q = (a + 2) % 3;
    Eigen::Vector3d lo = view.lo, hi = view.hi;
    const Eigen::Vector3d grow = 0.5 * (hi - lo);
    lo -= grow, hi += grow;
    TriSoup m;
    m.V.resize(4, 3);
    const double pq[4][2] = {{lo[p], lo[q]}, {hi[p], lo[q]}, {hi[p], hi[q]}, {lo[p], hi[q]}};
    for (int i = 0; i < 4; ++i) {
        Eigen::Vector3d x;
        x[a] = pl.value, x[p] = pq[i][0], x[q] = pq[i][1];
        m.V.row(i) = x.transpose();
    }
    m.F.resize(2, 3);
    m.F << 0, 1, 2, 0, 2, 3;
    return m;
}

// ---------------------------------------------------------------------------------------------------- the camera

// The target: the view box's x centre at the jet's y and z (the air's whole domain, whose centre the teaser's jet shares in y and
// z), or the view box's centre (a --view-box, which frames a region of the scene and need not hold the jet's height in its middle).
Eigen::Vector3d preset_target(const Box3& box, const Eigen::Vector3d& jet, bool view_box_given) {
    return view_box_given ? box.center() : Eigen::Vector3d(box.center().x(), jet.y(), jet.z());
}

// The presets (README): `side` from the +y side, looking along -y, framing the view box's x-z rectangle in the plane through the
// target (y = the target's y); `three_quarter` from behind (-x), above (+z) and to the left (+y, looking toward +x), framing the
// whole view box. The distance is the least one at which every framed corner lies inside the image with a 5 % margin, at
// polyscope's 45 degree vertical field of view and the image's aspect ratio.
Camera preset_camera(const std::string& name, const Box3& box, const Eigen::Vector3d& target, double aspect) {
    const Eigen::Vector3d up = Eigen::Vector3d::UnitZ();
    Eigen::Vector3d f;
    std::vector<Eigen::Vector3d> corners;
    if (name == "side") {
        f = -Eigen::Vector3d::UnitY();
        for (int i = 0; i < 4; ++i) corners.emplace_back(i & 1 ? box.hi.x() : box.lo.x(), target.y(), i & 2 ? box.hi.z() : box.lo.z());
    } else {
        const double az = 40.0 * kPi / 180.0, el = 25.0 * kPi / 180.0;
        f = Eigen::Vector3d(std::cos(el) * std::cos(az), -std::cos(el) * std::sin(az), -std::sin(el));
        for (int i = 0; i < 8; ++i)
            corners.emplace_back(i & 1 ? box.hi.x() : box.lo.x(), i & 2 ? box.hi.y() : box.lo.y(), i & 4 ? box.hi.z() : box.lo.z());
    }
    const Eigen::Vector3d r = f.cross(up).normalized(), u = r.cross(f);
    const double tan_v = std::tan(0.5 * kFovDeg * kPi / 180.0), tan_h = tan_v * aspect, margin = 1.05;
    double d = 1e-3;
    for (const Eigen::Vector3d& p : corners) {
        const Eigen::Vector3d q = p - target;
        d = std::max(d, margin * std::abs(q.dot(r)) / tan_h - q.dot(f));
        d = std::max(d, margin * std::abs(q.dot(u)) / tan_v - q.dot(f));
    }
    return {target - d * f, target, up};
}

void apply_camera(const Camera& c) {
    polyscope::view::fov = kFovDeg;
    polyscope::view::lookAt(glm3(c.eye), glm3(c.target), glm3(c.up));
}

// A camera file, read and checked by parse_options before the window existed (options.h). The view is set directly: polyscope's
// setViewFromJson resizes the window, which waits for a window event.
void apply_camera_file(const CameraFile& c) {
    if (c.has_view_matrix) {
        glm::mat4 M;
        for (int r = 0; r < 4; ++r)
            for (int k = 0; k < 4; ++k) M[k][r] = float(c.view_matrix[size_t(4 * r + k)]);   // row-major, as polyscope writes it
        polyscope::view::setCameraViewMatrix(M);
        if (c.near_clip_ratio) polyscope::view::nearClipRatio = *c.near_clip_ratio;
        if (c.far_clip_ratio) polyscope::view::farClipRatio = *c.far_clip_ratio;
    } else {
        apply_camera({c.position, c.target, c.up});
    }
    polyscope::view::fov = c.fov;
}

// The view matrix V maps the world into the camera's frame; V T(-d) is the camera at eye + d with the same axes (its rotation block is
// V's, copied unchanged, so a long follow does not drift in orientation).
void translate_camera(const Eigen::Vector3d& d) {
    polyscope::view::setCameraViewMatrix(polyscope::view::getCameraViewMatrix() * glm::translate(glm::mat4(1.0f), -glm3(d)));
}

// ---------------------------------------------------------------------------------------------------- the PNG
// polyscope's screenshot path (its buffer, the scene drawn without the panel), written as compressed RGB: polyscope::screenshot
// writes uncompressed RGBA (8 MB a frame at 1920 x 1080)
void write_png(const fs::path& path, int w, int h) {
    const std::vector<unsigned char> rgba = polyscope::screenshotToBuffer(false);
    if (rgba.size() != size_t(w) * size_t(h) * 4) throw std::runtime_error("aero_view: the screenshot's buffer has an unexpected size");
    std::vector<unsigned char> rgb(size_t(w) * size_t(h) * 3);
    for (int y = 0; y < h; ++y)   // OpenGL's rows run bottom-up
        for (int x = 0; x < w; ++x)
            for (int c = 0; c < 3; ++c) rgb[(size_t(y) * w + x) * 3 + c] = rgba[(size_t(h - 1 - y) * w + x) * 4 + c];
    stbi_write_png_compression_level = 6;
    if (!stbi_write_png(path.string().c_str(), w, h, 3, rgb.data(), w * 3))
        throw std::runtime_error("aero_view: cannot write " + path.string());
}

}  // namespace aero_view
