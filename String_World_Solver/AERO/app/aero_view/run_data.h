#pragma once
// aero_view's run loader (S3 §3.6, §3.7): what a run directory of aero_run (or of cs_run) holds, read offline.
//
//   resolved_config.json   simulation.dt (frame n is at t = n dt), coupling.ledger_csv, and the air's box scene (rho, domain_tiles,
//                          solids); the scene is rebuilt from it on the host (cs::build_scene) to tell the bodies' surface
//                          triangles from the colliders' (surface_<n>.bgeo holds both, src/couple/coupled_run.cu)
//   surface_<n>.bgeo       the surface after frame n (n = 0 the initial state), read through cs::load_tri_mesh (HouGeoIO)
//   fluid<NNNN>.airdump    the air after frame NNNN, every dump_stride frames; a frame between two dumps shows the last one
//                          before it (held)
//   <ledger_csv>           the coupled step's ledger, one row per step: t (the step's start) and h; the step that ended frame k
//                          is the last row whose midpoint t + h/2 is before k dt
#include <Eigen/Core>
#include <filesystem>
#include <limits>
#include <optional>
#include <string>
#include <vector>

namespace aero_view {

// An axis-aligned box, empty until extended.
struct Box3 {
    Eigen::Vector3d lo = Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity());
    Eigen::Vector3d hi = Eigen::Vector3d::Constant(-std::numeric_limits<double>::infinity());
    bool empty() const { return !(lo.array() <= hi.array()).all(); }
    void extend(const Eigen::Vector3d& p) {
        lo = lo.cwiseMin(p);
        hi = hi.cwiseMax(p);
    }
    void extend(const Box3& b) {
        if (!b.empty()) extend(b.lo), extend(b.hi);
    }
    void extend_points(const Eigen::Matrix3Xd& P) {   // one point per column
        for (Eigen::Index i = 0; i < P.cols(); ++i) extend(Eigen::Vector3d(P.col(i)));
    }
    Eigen::Vector3d center() const { return 0.5 * (lo + hi); }
};

// A part of the surface (the bodies' triangles, or the colliders'): the points it uses (global ids, ascending) and its triangles
// over its own numbering, one per row.
struct SurfacePart {
    std::vector<int> points;
    Eigen::MatrixXi F;
    bool empty() const { return F.rows() == 0; }
    Eigen::MatrixXd rows(const Eigen::Matrix3Xd& X) const;   // the part's points of X, one per row
    Eigen::Vector3d centroid(const Eigen::Matrix3Xd& X) const;   // the mean of the part's points of X (zero for a part without points)
};

// A mesh drawn from keyframes (--extra-mesh): the triangles of an OBJ (read by cs::load_tri_mesh, as the scene reads a collider) and
// its points' positions from a [keys, n, 3] .npy (float32 or float64, n the OBJ's point count), key k at t = k / fps, linear in time
// between two keys, the last key held (the scene's keyframe motion, src/scene/scene.cpp).
struct KeyframedMesh {
    std::string name;
    Eigen::MatrixXi F;
    std::vector<Eigen::Matrix3Xd> keys;
    double fps = 50.0;
    Eigen::Matrix3Xd at(double t) const;
    Box3 bounds() const;   // over every key
};
KeyframedMesh load_keyframed_mesh(const std::string& obj, const std::string& npy, double fps);

// A solid of the air's box scene (src/air/README.md, Boundaries): what the camera presets and the hint need.
struct AirSolid {
    std::string shape;            // box, cylinder or sphere
    Eigen::Vector3d center = Eigen::Vector3d::Zero();
    Eigen::Vector3d axis = Eigen::Vector3d::UnitX();   // a cylinder's
    Eigen::Vector3d size = Eigen::Vector3d::Zero();    // a box's
    double radius = 0, length = 0;
    bool outlet = false;          // a cylinder with an outlet: the dryer
};

class Run {
public:
    explicit Run(const std::filesystem::path& dir);

    const std::filesystem::path& dir() const { return dir_; }
    double dt() const { return dt_; }
    double time(int frame) const { return double(frame) * dt_; }
    const std::vector<int>& surface_frames() const { return surface_frames_; }
    const std::vector<int>& dump_frames() const { return dump_frames_; }
    // the frames to show: those with a surface, or those with a dump when the run wrote no surface
    const std::vector<int>& frames() const { return surface_frames_.empty() ? dump_frames_ : surface_frames_; }
    // the dump shown at a frame: the last one at or before it (held between dumps), -1 when there is none
    int dump_for(int frame) const;
    std::filesystem::path dump_path(int dump_frame) const;
    // the length of the step that ended the frame: the last ledger row whose midpoint t + h/2 is before frame dt; NaN for frame 0
    // (no step yet) and when the run has no ledger (the ledger is read on the first call)
    double step_h(int frame) const;
    std::string ledger_name() const { return ledger_csv_; }

    // the air (resolved_config.json's "air", S2's box scene)
    bool has_air() const { return has_air_; }
    double rho() const { return rho_; }
    int dump_stride() const { return dump_stride_; }
    Box3 air_domain() const;                              // [0, nx] x [0, ny] x [0, nz] m (a level-0 tile is 1 m)
    const std::vector<AirSolid>& air_solids() const { return solids_; }
    const AirSolid* dryer() const;                        // the first cylinder with an outlet, null when none

    // the surface after a frame: its points (one per column; throws when the file cannot be read or does not match the first
    // frame's), and the parts drawn as the shell and as the colliders (fixed for the run)
    void load_surface(int frame, Eigen::Matrix3Xd& X) const;
    const SurfacePart& shell() const { return shell_; }
    const SurfacePart& colliders() const { return colliders_; }
    // a note on the split (how the scene was rebuilt, or why everything is drawn as the shell)
    const std::string& split_note() const { return split_note_; }
    // whether the scene was rebuilt from resolved_config.json and matched the surface, so that shell() is the bodies' triangles and
    // colliders() the colliders': false when the run wrote no surface or the scene could not be rebuilt (the assets it names moved), when
    // every triangle is the shell's, the colliders' among them
    bool split_ok() const { return split_ok_; }

private:
    void read_config();
    void scan_files();
    void split_surface();
    void read_ledger() const;

    std::filesystem::path dir_;
    double dt_ = 0;
    std::string ledger_csv_ = "ledger.csv";
    std::vector<int> surface_frames_, dump_frames_;
    std::vector<std::string> dump_names_;       // the file name of each dump frame (the digits as written)
    std::string config_text_;
    bool has_air_ = false;
    double rho_ = 1.2;
    int dump_stride_ = 1;
    int domain_tiles_[3] = {0, 0, 0};
    std::vector<AirSolid> solids_;
    int n_points_ = 0;                          // the first surface's
    Eigen::Matrix3Xi faces_;                    // the first surface's triangles
    SurfacePart shell_, colliders_;
    std::string split_note_;
    bool split_ok_ = false;
    mutable bool ledger_read_ = false;
    mutable std::vector<double> ledger_t_, ledger_h_;
};

}  // namespace aero_view
