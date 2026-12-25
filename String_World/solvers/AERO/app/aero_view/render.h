#pragma once
// aero_view's drawing helpers (app/aero_view/README.md): the static primitives' meshes, the cameras (the presets and a camera
// file) and the recorded PNG.
#include "options.h"
#include "run_data.h"

#include <Eigen/Core>

#include <filesystem>
#include <string>

namespace aero_view {

// a triangle mesh, one vertex and one triangle per row
struct TriSoup {
    Eigen::MatrixXd V;
    Eigen::MatrixXi F;
};

// a closed cylinder from c - a len/2 to c + a len/2 (the air's cylinder solid: its intake and outlet discs), 48 sides
TriSoup cylinder_mesh(const Cylinder& cy);
TriSoup box_mesh(const Box3& b);
// the plane {x_axis = v} as a quad over the view box, grown by half its size each way
TriSoup plane_quad(const AxisValue& pl, const Box3& view);

struct Camera {
    Eigen::Vector3d eye, target, up;
};

// The point the presets look at (README, Cameras): the view box's x centre and the jet's y and z when the view box is the air's
// domain (or what is drawn), the view box's centre when it is a --view-box.
Eigen::Vector3d preset_target(const Box3& box, const Eigen::Vector3d& jet, bool view_box_given);
// The presets: `side` and `three_quarter` (README, Cameras), framing the view box from the target.
Camera preset_camera(const std::string& name, const Box3& box, const Eigen::Vector3d& target, double aspect);
void apply_camera(const Camera& c);
// a camera file as parse_options read it (options.h): polyscope's view matrix, fov and clip ratios, or position, target, up, fov
void apply_camera_file(const CameraFile& c);
// The current camera moved by d in the world, its orientation kept (--follow: the camera's offset from what moved by d stays the same).
// Only the view matrix's translation changes, so repeated calls do not drift in orientation.
void translate_camera(const Eigen::Vector3d& d);

// the scene drawn now (polyscope's screenshot buffer, without the panel), as a compressed RGB PNG of w x h
void write_png(const std::filesystem::path& path, int w, int h);

}  // namespace aero_view
