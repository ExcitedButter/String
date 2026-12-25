#pragma once
// aero_view's air (S3 §3.7): a dump read through src/air/air_dump_reader.h (header-only, standard library only, no Cirrus header,
// so C++20 code may include it), its leaf cells sampled on a slice plane or gathered as the dye's point cloud.
//
// The grid (src/air/README.md, The box scene and Dumps): a level-0 tile is 1 m wide with dim^3 cells (dim = 8), the cell size halves
// per level, h0 / 2^level; the domain starts at the origin; tile (tx, ty, tz) of a level holds the cells dim tx + i, dim ty + j,
// dim tz + k, i along x, j along y, k along z, at offset i dim^2 + j dim + k. u, v and w are the velocity on each cell's lower x, y
// and z faces; the leaf tiles of all levels cover the domain once.
//
// Per cell: speed |u| with each component averaged over the cell's lower and upper face (the upper face is the lower face of the
// next cell along that axis, in the same tile or in the neighbouring leaf tile of the same level; where that neighbour is a leaf of
// another level, or outside the domain, the lower face's value alone); pressure p = -rho pc / h (AIRDUMP2's pc, the commit's
// pressure impulse per cell; h the step that ended the dump's frame); dye and vor as written. Only INTERIOR cells (type
// bits 0-3 = 2) are drawn: the solids' (NEUMANN) and the open sides' (DIRICHLET) cells are left out.
#include "air/air_dump_reader.h"

#include <Eigen/Core>

#include <array>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

namespace aero_view {

enum class Field { Speed, Pressure, Dye, Vorticity };

bool parse_field(const std::string& name, Field& field);   // speed, pressure, dye, vor
const char* field_name(Field field);
const char* field_label(Field field);                       // with the unit, for the quantity's name

class AirDump {
public:
    void load(const std::string& path);   // the reader's refusals (std::runtime_error naming the file), and a dump without u, v, w
    const air::DumpHeader& header() const { return header_; }
    const std::vector<air::DumpTileData>& tiles() const { return tiles_; }
    size_t n_cells() const { return tiles_.size() * size_t(header_.cells); }
    bool has(Field field) const;          // the dump holds the channels the field is made of
    double cell_size(int level) const;
    bool interior(size_t tile, int cell) const { return (tiles_[tile].type[size_t(cell)] & 0x0F) == 2; }
    // the field at a cell; p_scale turns pc into the pressure (-rho / h, 0 when h is unknown)
    double value(Field field, size_t tile, int cell, double p_scale) const;
    // the field's largest magnitude over the INTERIOR cells (0 when the dump has no such channel or no interior cell)
    double max_abs(Field field, double p_scale) const;
    Eigen::Vector3d cell_center(size_t tile, int cell) const;

private:
    double channel(int ch, size_t tile, int cell) const { return tiles_[tile].data[size_t(ch) * size_t(header_.cells) + size_t(cell)]; }
    double centred(int ch, int axis, size_t tile, int cell) const;
    static uint64_t key(int level, int x, int y, int z);

    air::DumpHeader header_;
    std::vector<air::DumpTileData> tiles_;
    std::unordered_map<uint64_t, size_t> index_;   // (level, tile coordinates) -> tile
    int ch_u_ = -1, ch_v_ = -1, ch_w_ = -1, ch_vor_ = -1, ch_dye_ = -1, ch_pc_ = -1;
};

// The slice: every INTERIOR leaf cell the plane {x_axis = pos} crosses (the cell's interval [lo, lo + dx) along the axis holds pos),
// as a quad of the cell's size in the plane, with the field's value.
struct SliceMesh {
    Eigen::MatrixXd V;                          // four corners per cell, one per row
    std::vector<std::array<int, 4>> quads;
    std::vector<double> value;                  // per quad
    std::array<int, 16> per_level{};            // quads per level
};
SliceMesh make_slice(const AirDump& dump, Field field, int axis, double pos, double p_scale);

// The dye: every INTERIOR leaf cell with dye >= dye_min, as a sphere at its centre of half its size.
struct DyeCloud {
    Eigen::MatrixXd P;                          // cell centres, one per row
    std::vector<double> radius, dye;
};
DyeCloud make_dye_cloud(const AirDump& dump, double dye_min);

}  // namespace aero_view
