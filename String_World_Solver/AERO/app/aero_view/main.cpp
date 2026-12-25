// aero_view: the offline polyscope viewer of a run of aero_run (or cs_run) (S3 §3.7, P14). app/aero_view/README.md has the
// options, what is drawn, the camera presets and the recording.
//
//   aero_view <run_dir> [--record DIR] [--camera side|three_quarter|<file.json>] [--frames a:b[:step]]
//             [--field speed|pressure|dye|vor] [--slice x=<v>|y=<v>|z=<v>] [--extra-mesh <obj>:<keys.npy>:<fps>]...
//             [--cylinder cx,cy,cz,ax,ay,az,r,len]... [--box xmin,ymin,zmin,xmax,ymax,zmax]... [--plane x|y|z=<v>]...
//             [--view-box xmin,ymin,zmin,xmax,ymax,zmax] [--follow plane] [--size WxH] [--range lo:hi] [--dye-min d]
//
// Frame n of the run is at t = n simulation.dt (resolved_config.json). It shows the surface after frame n (surface_<n>.bgeo: the
// bodies' triangles as the shell, the colliders' apart), the air of the last dump at or before frame n (fluid<NNNN>.airdump, held
// between dumps; a slice of speed, pressure p = -rho pc / h with h the ledger's step that ended the dump's frame, or vorticity, and
// the dye as a point cloud), the keyframed meshes at t (--extra-mesh, linear between keys, the last key held) and the static
// primitives. Without --range the colour map's range is fixed over the dumps of the selected frames (each read once before the
// first frame is drawn). The camera presets frame the air's domain, or the --view-box. --follow plane moves the camera from frame to
// frame by the displacement of the shell's centroid (the mean of the bodies' surface points; a run whose scene cannot be rebuilt is refused,
// since its colliders could not be told from the bodies): the camera's orientation and its offset
// from the plane are what the preset or the camera file gave at the first selected frame. --record DIR writes DIR/frame_<n>.png per
// selected frame (polyscope's screenshot, the window hidden and without a frame, --size) and exits; without it the window opens with
// a frame slider.
// Built only with CS_ENABLE_GUI=ON (preset win-release-gui-double).
// Files: main.cpp (the viewer: what is drawn per frame, the panel, the recording loop), options (the command line), render (the
// primitives' meshes, the cameras, the PNG), run_data (the run loader), air_field (a dump, its slice and its dye cloud).
#include "air_field.h"
#include "options.h"
#include "render.h"
#include "run_data.h"

#include <GLFW/glfw3.h>   // polyscope's glfw: the recording's frameless window
#include <polyscope/point_cloud.h>
#include <polyscope/polyscope.h>
#include <polyscope/surface_mesh.h>
#include <polyscope/view.h>
#include <imgui.h>

#include <spdlog/spdlog.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <fstream>
#include <string>
#include <utility>
#include <vector>

namespace {

namespace fs = std::filesystem;
using namespace aero_view;

// ---------------------------------------------------------------------------------------------------- the viewer
const glm::vec3 kPaper{0.97f, 0.95f, 0.88f};
const glm::vec3 kCollider{0.32f, 0.33f, 0.36f};
const glm::vec3 kExtra[3] = {{0.55f, 0.58f, 0.63f}, {0.62f, 0.55f, 0.48f}, {0.45f, 0.52f, 0.45f}};
const glm::vec3 kCylinder{0.16f, 0.16f, 0.18f};
const glm::vec3 kBox{0.60f, 0.58f, 0.54f};
const glm::vec3 kPlane{0.80f, 0.80f, 0.82f};

// The colour ranges without --range: per field the largest magnitude over the INTERIOR cells of the dumps the selected frames show
// (the pressure with each dump's own h), so that the colours of a recording do not change from dump to dump.
struct FieldRanges {
    double speed = 0, pressure = 0, vor = 0;
    size_t dumps = 0;
};

// every dump shown at a selected frame (the last one at or before it), read once
FieldRanges scan_ranges(const Run& run, const std::vector<int>& frames) {
    std::vector<int> dumps;
    for (const int f : frames) {
        const int k = run.dump_for(f);
        if (k >= 0 && std::find(dumps.begin(), dumps.end(), k) == dumps.end()) dumps.push_back(k);
    }
    FieldRanges r;
    AirDump d;
    for (const int k : dumps) {
        d.load(run.dump_path(k).string());
        const double h = run.step_h(k);
        const double p_scale = std::isfinite(h) && h > 0 ? -run.rho() / h : 0.0;   // as drawn: pc as 0 when h is unknown
        r.speed = std::max(r.speed, d.max_abs(Field::Speed, p_scale));
        r.pressure = std::max(r.pressure, d.max_abs(Field::Pressure, p_scale));
        r.vor = std::max(r.vor, d.max_abs(Field::Vorticity, p_scale));
    }
    r.dumps = dumps.size();
    return r;
}

class Viewer {
public:
    Viewer(const Run& run, const Options& opt, std::vector<KeyframedMesh> extras, std::vector<int> frames, FieldRanges ranges)
        : run_(run), opt_(opt), extras_(std::move(extras)), frames_(std::move(frames)), ranges_(ranges), field_(opt.field),
          slice_(opt.slice), dye_min_(opt.dye_min) {
        dye_points_ = field_ == Field::Dye && !opt.slice_given;
    }

    // the view box: --view-box, else the air's domain when the run has one, else what is drawn at the first and last selected frames
    Box3 view_box() {
        if (opt_.view_box) return *opt_.view_box;
        Box3 b = run_.air_domain();
        if (!b.empty()) return b;
        if (!run_.surface_frames().empty())
            for (const int f : {frames_.front(), frames_.back()})
                if (std::binary_search(run_.surface_frames().begin(), run_.surface_frames().end(), f)) {
                    run_.load_surface(f, X_);
                    b.extend_points(X_);
                }
        for (const KeyframedMesh& m : extras_) b.extend(m.bounds());
        for (const Cylinder& c : opt_.cylinders)
            for (const double s : {-0.5, 0.5}) {   // each disc's centre, grown by the radius each way
                b.extend(Eigen::Vector3d(c.c + s * c.len * c.a - Eigen::Vector3d::Constant(c.r)));
                b.extend(Eigen::Vector3d(c.c + s * c.len * c.a + Eigen::Vector3d::Constant(c.r)));
            }
        for (const Box3& x : opt_.boxes) b.extend(x);
        if (b.empty()) b.extend(Eigen::Vector3d(0.0, 0.0, 0.0)), b.extend(Eigen::Vector3d(1.0, 1.0, 1.0));
        return b;
    }

    // the jet: the air's dryer, else the first --cylinder, else the view box's centre
    Eigen::Vector3d jet(const Box3& box) const {
        if (const aero_view::AirSolid* d = run_.dryer()) return d->center;
        if (!opt_.cylinders.empty()) return opt_.cylinders.front().c;
        return box.center();
    }

    void register_static(const Box3& box) {
        view_box_ = box;
        if (!opt_.slice_given) {   // the default slice: the vertical plane through the jet, normal to y
            slice_.axis = 1;
            slice_.value = jet(box).y();
        }
        int i = 0;
        for (const Cylinder& c : opt_.cylinders) {
            const TriSoup m = cylinder_mesh(c);
            polyscope::registerSurfaceMesh("cylinder " + std::to_string(i++), m.V, m.F)->setSurfaceColor(kCylinder);
        }
        i = 0;
        for (const Box3& b : opt_.boxes) {
            const TriSoup m = box_mesh(b);
            polyscope::registerSurfaceMesh("box " + std::to_string(i++), m.V, m.F)->setSurfaceColor(kBox);
        }
        bool ground = false;
        i = 0;
        for (const AxisValue& p : opt_.planes) {
            if (p.axis == 2 && !ground) {   // the first z plane is polyscope's ground plane (tiled, at its height)
                ground = true;
                polyscope::options::groundPlaneMode = polyscope::GroundPlaneMode::Tile;
                polyscope::options::groundPlaneHeightMode = polyscope::GroundPlaneHeightMode::Manual;
                polyscope::options::groundPlaneHeight = float(p.value);
                continue;
            }
            const TriSoup m = plane_quad(p, box);
            auto* s = polyscope::registerSurfaceMesh("plane " + std::to_string(i++), m.V, m.F);
            s->setSurfaceColor(kPlane);
            s->setBackFacePolicy(polyscope::BackFacePolicy::Identical);
            s->setTransparency(0.5f);
        }
        if (!ground) polyscope::options::groundPlaneMode = polyscope::GroundPlaneMode::None;
        i = 0;
        std::vector<std::string> names = {"shell", "colliders", "air slice", "dye"};   // a keyframed mesh's name is its OBJ's, made unique
        for (const KeyframedMesh& m : extras_) {
            std::string name = m.name;
            while (std::find(names.begin(), names.end(), name) != names.end()) name += " " + std::to_string(i);
            names.push_back(name);
            auto* s = polyscope::registerSurfaceMesh(name, rows(m.at(0.0)), m.F);
            s->setSurfaceColor(kExtra[i++ % 3]);
            s->setBackFacePolicy(polyscope::BackFacePolicy::Identical);
            extra_meshes_.push_back(s);
        }
    }

    size_t size() const { return frames_.size(); }
    const std::string& status() const { return status_; }

    // the colour map's range: --range, else the dye 0 to 1, the pressure symmetric, speed and vor from 0, fixed over the selected
    // dumps (scan_ranges; 1 where a field is 0 everywhere)
    std::pair<double, double> range(Field f) const {
        if (opt_.range_given) return {opt_.range_lo, opt_.range_hi};
        const auto positive = [](double m) { return m > 0 ? m : 1.0; };
        switch (f) {
            case Field::Speed: return {0.0, positive(ranges_.speed)};
            case Field::Pressure: return {-positive(ranges_.pressure), positive(ranges_.pressure)};
            case Field::Vorticity: return {0.0, positive(ranges_.vor)};
            case Field::Dye: break;
        }
        return {0.0, 1.0};
    }

    // everything at frames_[index]
    void show_frame(size_t index) {
        index_ = index;
        const int frame = frames_[index];
        const double t = run_.time(frame);
        char head[96];
        std::snprintf(head, sizeof head, "frame %d (t %.4f s)", frame, t);
        status_ = head;
        if (!run_.surface_frames().empty()) {
            if (std::binary_search(run_.surface_frames().begin(), run_.surface_frames().end(), frame)) {
                run_.load_surface(frame, X_);
                if (!run_.shell().empty()) {
                    if (!shell_) {
                        shell_ = polyscope::registerSurfaceMesh("shell", run_.shell().rows(X_), run_.shell().F);
                        shell_->setSurfaceColor(kPaper);
                        shell_->setBackFacePolicy(polyscope::BackFacePolicy::Identical);   // a sheet is seen from both sides
                    } else {
                        shell_->updateVertexPositions(run_.shell().rows(X_));
                    }
                }
                if (!run_.colliders().empty()) {
                    if (!colliders_) {
                        colliders_ = polyscope::registerSurfaceMesh("colliders", run_.colliders().rows(X_), run_.colliders().F);
                        colliders_->setSurfaceColor(kCollider);
                        colliders_->setBackFacePolicy(polyscope::BackFacePolicy::Identical);
                    } else {
                        colliders_->updateVertexPositions(run_.colliders().rows(X_));
                    }
                }
            } else {
                status_ += ", no surface (the last one shown)";
            }
        }
        for (size_t i = 0; i < extras_.size(); ++i) extra_meshes_[i]->updateVertexPositions(rows(extras_[i].at(t)));
        follow_camera();
        update_air(frame);
    }

    // main() calls this once the first frame's camera is set (the preset or the camera file): --follow moves it from then on
    void camera_is_set() { camera_set_ = true; }

    // the panel of the interactive window
    void gui() {
        ImGui::PushItemWidth(260);
        int idx = int(index_);
        bool frame_changed = ImGui::SliderInt("frame index", &idx, 0, int(frames_.size()) - 1);
        ImGui::SameLine();
        ImGui::Checkbox("play", &playing_);
        ImGui::TextUnformatted(status_.c_str());
        if (!run_.dump_frames().empty()) {
            int f = int(field_);
            const char* names[] = {"speed", "pressure", "dye", "vor"};
            if (ImGui::Combo("field", &f, names, 4)) field_ = Field(f), air_dirty_ = true;
            if (field_ == Field::Dye && ImGui::Checkbox("dye as points", &dye_points_)) air_dirty_ = true;
            if (field_ == Field::Dye && dye_points_) {
                float d = float(dye_min_);
                if (ImGui::SliderFloat("dye min", &d, 0.001f, 1.0f, "%.3f")) dye_min_ = d, air_dirty_ = true;
            } else {
                int axis = slice_.axis;
                ImGui::RadioButton("x", &axis, 0);
                ImGui::SameLine();
                ImGui::RadioButton("y", &axis, 1);
                ImGui::SameLine();
                ImGui::RadioButton("z", &axis, 2);
                ImGui::SameLine();
                ImGui::TextUnformatted("slice normal");
                if (axis != slice_.axis) slice_.axis = axis, air_dirty_ = true;
                float pos = float(slice_.value);
                if (ImGui::SliderFloat("slice", &pos, float(view_box_.lo[axis]), float(view_box_.hi[axis]), "%.4f m"))
                    slice_.value = pos, air_dirty_ = true;
            }
        }
        if (ImGui::Button("save camera")) {
            const fs::path p = fs::absolute("aero_view_camera.json");
            std::ofstream(p) << polyscope::view::getViewAsJson() << "\n";
            note_ = "camera written to " + p.string() + " (--camera " + p.string() + ")";
            spdlog::info("{}", note_);
        }
        if (!note_.empty()) ImGui::TextWrapped("%s", note_.c_str());
        ImGui::PopItemWidth();
        if (playing_) {
            if (idx + 1 < int(frames_.size())) ++idx, frame_changed = true;
            else playing_ = false;
        }
        if (frame_changed || air_dirty_) show_frame(size_t(idx));
    }

private:
    static Eigen::MatrixXd rows(const Eigen::Matrix3Xd& X) { return X.transpose(); }

    // --follow plane: the camera moves by the shell's centroid's displacement since the frame last shown, so that its orientation and its
    // offset from the plane stay what the first selected frame's camera had (an orbit made in the window stays, too). The centroid is the
    // mean of the shell's vertices (the bodies' triangles' points) in the surface just loaded.
    void follow_camera() {
        if (opt_.follow.empty() || run_.shell().empty() || X_.cols() == 0) return;
        const Eigen::Vector3d c = run_.shell().centroid(X_);
        if (have_follow_ && camera_set_) translate_camera(c - follow_prev_);
        follow_prev_ = c;
        have_follow_ = true;
        char buf[96];
        std::snprintf(buf, sizeof buf, " | the camera follows the plane at (%.4f, %.4f, %.4f)", c.x(), c.y(), c.z());
        status_ += buf;
    }

    void remove_air() {
        polyscope::removeSurfaceMesh("air slice", false);
        polyscope::removePointCloud("dye", false);
        shown_dump_ = -1;
    }

    void update_air(int frame) {
        if (run_.dump_frames().empty()) return;
        const int k = run_.dump_for(frame);
        if (k < 0) {
            remove_air();
            status_ += " | no dump at or before it";
            return;
        }
        if (k != loaded_dump_) {
            dump_.load(run_.dump_path(k).string());
            loaded_dump_ = k;
            air_dirty_ = true;
        }
        if (k != shown_dump_) air_dirty_ = true;
        const double h = run_.step_h(k);
        char buf[160], hbuf[32];
        if (std::isfinite(h)) std::snprintf(hbuf, sizeof hbuf, "h %.4g s", h);
        else std::snprintf(hbuf, sizeof hbuf, "%s", k == 0 ? "no step yet" : "h unknown");
        std::snprintf(buf, sizeof buf, " | %s (frame %d%s, %s)", run_.dump_path(k).filename().string().c_str(), k,
                      k == frame ? "" : ", held", hbuf);
        status_ += buf;
        if (!air_dirty_) {
            status_ += air_note_;
            return;
        }
        air_dirty_ = false;
        shown_dump_ = k;
        if (!dump_.has(field_)) {
            polyscope::removeSurfaceMesh("air slice", false);
            polyscope::removePointCloud("dye", false);
            air_note_ = std::string(" | the dump has no ") + aero_view::field_name(field_);
            status_ += air_note_;
            return;
        }
        // p = -rho pc / h; at frame 0 (no step yet) and without a ledger h is unknown and pc is drawn as 0
        const double p_scale = std::isfinite(h) && h > 0 ? -run_.rho() / h : 0.0;
        if (field_ == Field::Dye && dye_points_) {
            polyscope::removeSurfaceMesh("air slice", false);
            const aero_view::DyeCloud c = aero_view::make_dye_cloud(dump_, dye_min_);
            if (c.P.rows() == 0) {
                polyscope::removePointCloud("dye", false);
                air_note_ = " | no cell with dye >= " + std::to_string(dye_min_);
            } else {
                auto* pc = polyscope::registerPointCloud("dye", c.P);
                pc->addScalarQuantity("radius", c.radius);
                pc->setPointRadiusQuantity("radius", false);
                auto* q = pc->addScalarQuantity("dye", c.dye, polyscope::DataType::MAGNITUDE);
                q->setColorMap("blues");
                q->setMapRange(range(Field::Dye));
                q->setEnabled(true);
                std::vector<double> alpha(c.dye.size());   // opaque from dye 0.5, 0.2 at no dye
                for (size_t i = 0; i < alpha.size(); ++i) alpha[i] = 0.2 + 0.8 * std::min(1.0, 2.0 * std::max(0.0, c.dye[i]));
                pc->addScalarQuantity("alpha", alpha);
                pc->setTransparencyQuantity("alpha");
                const auto [lo, hi] = std::minmax_element(c.dye.begin(), c.dye.end());
                std::snprintf(buf, sizeof buf, " | dye: %lld cells >= %.3g (dye %.3g to %.3g)", (long long)c.P.rows(), dye_min_, *lo, *hi);
                air_note_ = buf;
            }
        } else {
            polyscope::removePointCloud("dye", false);
            const aero_view::SliceMesh s = aero_view::make_slice(dump_, field_, slice_.axis, slice_.value, p_scale);
            if (s.quads.empty()) {
                polyscope::removeSurfaceMesh("air slice", false);
                std::snprintf(buf, sizeof buf, " | no interior cell on %c = %.4g", char('x' + slice_.axis), slice_.value);
                air_note_ = buf;
            } else {
                auto* m = polyscope::registerSurfaceMesh("air slice", s.V, s.quads);
                m->setMaterial("flat");   // the colour map's colours, unlit
                m->setBackFacePolicy(polyscope::BackFacePolicy::Identical);
                const bool symmetric = field_ == Field::Pressure;
                auto* q = m->addFaceScalarQuantity(aero_view::field_label(field_), s.value,
                                                   symmetric ? polyscope::DataType::SYMMETRIC : polyscope::DataType::MAGNITUDE);
                // colour maps white at 0, and each cell's opacity from 0.15 at 0 to 1 at the range's largest magnitude: the still
                // air fades out and what lies behind the plane stays visible
                q->setColorMap(symmetric ? "coolwarm" : field_ == Field::Dye ? "blues" : "reds");
                const std::pair<double, double> map_range = range(field_);
                q->setMapRange(map_range);
                q->setEnabled(true);
                const auto [lo, hi] = std::minmax_element(s.value.begin(), s.value.end());
                const double scale = std::max(std::abs(map_range.first), std::abs(map_range.second));
                std::vector<double> alpha(s.value.size(), 0.15);
                if (scale > 0)
                    for (size_t i = 0; i < alpha.size(); ++i) alpha[i] = 0.15 + 0.85 * std::min(1.0, std::abs(s.value[i]) / scale);
                m->addFaceScalarQuantity("opacity", alpha);
                m->setTransparencyQuantity("opacity");
                std::snprintf(buf, sizeof buf, " | %s on %c = %.4g: %zu cells, %.4g to %.4g%s", aero_view::field_label(field_),
                              char('x' + slice_.axis), slice_.value, s.quads.size(), *lo, *hi,
                              field_ == Field::Pressure && p_scale == 0.0 ? " (h unknown: pc drawn as 0)" : "");
                air_note_ = buf;
            }
        }
        status_ += air_note_;
    }

    const Run& run_;
    const Options& opt_;
    std::vector<KeyframedMesh> extras_;
    std::vector<int> frames_;
    FieldRanges ranges_;
    Field field_;
    AxisValue slice_;
    double dye_min_;
    bool dye_points_ = false;
    Box3 view_box_;
    size_t index_ = 0;
    bool playing_ = false, air_dirty_ = true;
    bool camera_set_ = false, have_follow_ = false;   // --follow: the camera is set / the centroid of the frame last shown is known
    Eigen::Vector3d follow_prev_ = Eigen::Vector3d::Zero();
    Eigen::Matrix3Xd X_;
    polyscope::SurfaceMesh* shell_ = nullptr;
    polyscope::SurfaceMesh* colliders_ = nullptr;
    std::vector<polyscope::SurfaceMesh*> extra_meshes_;
    AirDump dump_;
    int loaded_dump_ = -1, shown_dump_ = -1;
    std::string status_, air_note_, note_;
};

}  // namespace


int main(int argc, char** argv) {
    Options opt;
    try {
        opt = parse_options(argc, argv);
    } catch (const std::invalid_argument& e) {
        if (*e.what()) std::fprintf(stderr, "aero_view: %s\n", e.what());
        std::fprintf(stderr, "%s\n", kUsage);
        return 2;
    }
    try {
        const Run run(opt.run_dir);
        spdlog::info("aero_view: {}: dt {} s, {} surfaces, {} dumps{}, {}", run.dir().string(), run.dt(), run.surface_frames().size(),
                     run.dump_frames().size(), run.has_air() ? " (dump_stride " + std::to_string(run.dump_stride()) + ")" : "",
                     run.split_note());
        for (const aero_view::AirSolid& s : run.air_solids())
            if (s.shape == "cylinder")
                spdlog::info("aero_view: the box scene has a cylinder solid{}: --cylinder {},{},{},{},{},{},{},{} draws it",
                             s.outlet ? " (the dryer)" : "", s.center.x(), s.center.y(), s.center.z(), s.axis.x(), s.axis.y(),
                             s.axis.z(), s.radius, s.length);
            else if (s.shape == "box")
                spdlog::info("aero_view: the box scene has a box solid: --box {},{},{},{},{},{} draws it", s.center.x() - 0.5 * s.size.x(),
                             s.center.y() - 0.5 * s.size.y(), s.center.z() - 0.5 * s.size.z(), s.center.x() + 0.5 * s.size.x(),
                             s.center.y() + 0.5 * s.size.y(), s.center.z() + 0.5 * s.size.z());
        const std::vector<int> frames = select_frames(run, opt);
        if (frames.empty()) throw std::runtime_error("aero_view: no frame of the run in the --frames selection");
        if (!opt.follow.empty()) {
            if (run.shell().empty())
                throw std::runtime_error("aero_view: --follow plane: the run has no shell (a body's triangles in surface_<n>.bgeo) to follow");
            if (!run.split_ok())   // the whole surface would be the shell, the colliders included: the camera would follow the mean of every point
                throw std::runtime_error("aero_view: --follow plane: the scene could not be rebuilt from resolved_config.json as the run had it, "
                                         "so the plane cannot be told from the colliders: " + run.split_note());
            spdlog::info("aero_view: --follow plane: the camera follows the centroid of the shell's {} vertices", run.shell().points.size());
        }
        if (opt.field == Field::Pressure && !run.dump_frames().empty() && run.dump_frames().back() > 0 &&
            std::isnan(run.step_h(run.dump_frames().back())))
            spdlog::warn("aero_view: the ledger gives no step length: the pressure is drawn as 0");
        std::vector<KeyframedMesh> extras;
        for (const ExtraSpec& e : opt.extras) {
            extras.push_back(aero_view::load_keyframed_mesh(asset_path(e.obj), asset_path(e.npy), e.fps));
            spdlog::info("aero_view: {}: {} keys at {} keys/s ({:.4g} s), {} points", extras.back().name, extras.back().keys.size(), e.fps,
                         double(extras.back().keys.size() - 1) / e.fps, extras.back().keys.front().cols());
        }
        FieldRanges ranges;
        if (!opt.range_given && !run.dump_frames().empty()) {
            const auto t0 = std::chrono::steady_clock::now();
            ranges = scan_ranges(run, frames);
            spdlog::info("aero_view: the colour range, fixed over the {} dumps of the selection (read in {:.1f} s): speed 0 to {:.4g} m/s, "
                         "pressure -{:.4g} to {:.4g} Pa, vor 0 to {:.4g} 1/s, dye 0 to 1 (--range sets it)",
                         ranges.dumps, std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(), ranges.speed,
                         ranges.pressure, ranges.pressure, ranges.vor);
        }

        // the window: the size is set before init (polyscope's setWindowSize waits for a window event), no preferences file
        polyscope::options::programName = "aero_view";
        polyscope::options::usePrefsFile = false;
        polyscope::view::windowWidth = opt.width;
        polyscope::view::windowHeight = opt.height;
        polyscope::view::setUpDir(polyscope::UpDir::ZUp);
        polyscope::options::transparencyMode = polyscope::TransparencyMode::Pretty;
        if (!opt.record_dir.empty()) {
            polyscope::options::ssaaFactor = 2;
            // A window without a frame: the recording is the window's framebuffer, and Windows limits a window with a frame to the
            // display's size plus the frame (1940 x 1100 on a 1920 x 1080 display), so its client area could not be 1920 x 1080.
            // polyscope::init() calls glfwInit again, which then does nothing, and creates its (hidden) window with the hints set here.
            glfwInit();
            glfwWindowHint(GLFW_DECORATED, GLFW_FALSE);
        }
        polyscope::init();

        Viewer viewer(run, opt, std::move(extras), frames, ranges);
        const Box3 box = viewer.view_box();
        viewer.register_static(box);
        viewer.show_frame(0);
        const double aspect = double(polyscope::view::bufferWidth) / double(polyscope::view::bufferHeight);
        if (opt.camera_file) {
            apply_camera_file(*opt.camera_file);
            spdlog::info("aero_view: camera from {}", opt.camera_file->path);
        } else {
            const Camera c = preset_camera(opt.camera, box, preset_target(box, viewer.jet(box), opt.view_box.has_value()), aspect);
            apply_camera(c);
            spdlog::info("aero_view: camera {}: eye ({:.3f}, {:.3f}, {:.3f}), target ({:.3f}, {:.3f}, {:.3f}); view box ({:.3f}, {:.3f}, "
                         "{:.3f}) to ({:.3f}, {:.3f}, {:.3f}){}",
                         opt.camera, c.eye.x(), c.eye.y(), c.eye.z(), c.target.x(), c.target.y(), c.target.z(), box.lo.x(), box.lo.y(),
                         box.lo.z(), box.hi.x(), box.hi.y(), box.hi.z(), opt.view_box ? " (--view-box)" : "");
        }
        viewer.camera_is_set();

        if (!opt.record_dir.empty()) {
            const int w = polyscope::view::bufferWidth, h = polyscope::view::bufferHeight;
            if (w != opt.width || h != opt.height)
                spdlog::warn("aero_view: the window's framebuffer is {} x {}, not the {} x {} asked for", w, h, opt.width, opt.height);
            fs::create_directories(opt.record_dir);
            const auto t0 = std::chrono::steady_clock::now();
            for (size_t i = 0; i < viewer.size(); ++i) {
                if (i > 0) viewer.show_frame(i);
                char name[32];
                std::snprintf(name, sizeof name, "frame_%05d.png", frames[i]);
                const fs::path png = fs::path(opt.record_dir) / name;
                write_png(png, w, h);
                spdlog::info("{} -> {}", viewer.status(), png.filename().string());
            }
            const double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
            spdlog::info("aero_view: {} frames ({} x {}) written to {} in {:.1f} s", viewer.size(), w, h, fs::absolute(opt.record_dir).string(), s);
            polyscope::shutdown();
            return 0;
        }
        spdlog::info("{}", viewer.status());
        polyscope::state::userCallback = [&]() { viewer.gui(); };
        polyscope::show();
        return 0;
    } catch (const std::exception& e) {
        spdlog::error("{}", e.what());
        return 1;
    }
}
