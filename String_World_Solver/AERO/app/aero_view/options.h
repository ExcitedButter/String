#pragma once
// aero_view's command line (app/aero_view/README.md, Usage): the options, their parser and the frame selection.
#include "air_field.h"
#include "run_data.h"

#include <Eigen/Core>

#include <array>
#include <climits>
#include <optional>
#include <string>
#include <vector>

namespace aero_view {

extern const char* const kUsage;

constexpr double kFovDeg = 45.0;   // polyscope's default vertical field of view, which the presets keep

struct ExtraSpec {
    std::string obj, npy;
    double fps = 50;
};
struct Cylinder {
    Eigen::Vector3d c, a;
    double r = 0, len = 0;
};
struct AxisValue {   // x|y|z=<v>
    int axis = 2;
    double value = 0;
};

// A camera file (--camera <file.json>, README: Cameras), read and checked by parse_options, before the window exists: polyscope's
// view JSON (viewMat: 16 numbers, row-major as polyscope writes it; fov; nearClipRatio, farClipRatio) or {"position": [x, y, z],
// "target": [x, y, z], "up": [x, y, z], "fov": deg} (up and fov optional).
struct CameraFile {
    std::string path;
    bool has_view_matrix = false;
    std::array<double, 16> view_matrix{};   // row-major
    Eigen::Vector3d position = Eigen::Vector3d::Zero(), target = Eigen::Vector3d::Zero(), up = Eigen::Vector3d::UnitZ();
    double fov = kFovDeg;
    std::optional<double> near_clip_ratio, far_clip_ratio;
};
// The file read and checked: std::invalid_argument("--camera <path>: <the reason>").
CameraFile read_camera_file(const std::string& path);

struct Options {
    std::string run_dir, record_dir, camera = "side";
    std::optional<CameraFile> camera_file;   // --camera <file.json>
    std::optional<Box3> view_box;            // --view-box: what the presets frame instead of the air's domain
    std::string follow;                      // --follow plane: the camera translates with the shell's centroid ("" = a fixed camera)
    int frame_begin = 0, frame_end = INT_MAX, frame_step = 1;
    Field field = Field::Speed;
    bool slice_given = false;
    AxisValue slice{1, 0.0};
    std::vector<ExtraSpec> extras;
    std::vector<Cylinder> cylinders;
    std::vector<Box3> boxes;
    std::vector<AxisValue> planes;
    int width = 1920, height = 1080;
    bool range_given = false;
    double range_lo = 0, range_hi = 1;
    double dye_min = 0.05;
};

// The command line, checked: std::invalid_argument with the reason (an empty one for no argument and --help).
Options parse_options(int argc, char** argv);

// a path as given, else below the asset directory (as a scene's "file" entries are resolved)
std::string asset_path(const std::string& p);

// the selected frames: the run's frames (with a surface, else with a dump) in [begin, end) on the step from begin
std::vector<int> select_frames(const Run& run, const Options& o);

}  // namespace aero_view
