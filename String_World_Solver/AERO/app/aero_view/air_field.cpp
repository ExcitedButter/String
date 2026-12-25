// aero_view's air; see air_field.h.
#include "air_field.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace aero_view {

bool parse_field(const std::string& name, Field& field) {
    if (name == "speed") field = Field::Speed;
    else if (name == "pressure") field = Field::Pressure;
    else if (name == "dye") field = Field::Dye;
    else if (name == "vor") field = Field::Vorticity;
    else return false;
    return true;
}

const char* field_name(Field field) {
    switch (field) {
        case Field::Speed: return "speed";
        case Field::Pressure: return "pressure";
        case Field::Dye: return "dye";
        case Field::Vorticity: return "vor";
    }
    return "?";
}

const char* field_label(Field field) {
    switch (field) {
        case Field::Speed: return "speed (m/s)";
        case Field::Pressure: return "pressure (Pa)";
        case Field::Dye: return "dye";
        case Field::Vorticity: return "vorticity (1/s)";
    }
    return "?";
}

uint64_t AirDump::key(int level, int x, int y, int z) {
    // 20 bits per coordinate, offset so that a negative coordinate keeps its own key, and the level above them
    const auto c = [](int v) { return uint64_t(uint32_t(v + (1 << 19)) & 0xFFFFFu); };
    return (uint64_t(uint32_t(level) & 0xFu) << 60) | (c(x) << 40) | (c(y) << 20) | c(z);
}

void AirDump::load(const std::string& path) {
    tiles_.clear();
    index_.clear();
    header_ = air::ReadDumpFile(path, tiles_);   // AIRDUMP1 or AIRDUMP2; refuses a .tmp, a truncated file, a wrong layout
    ch_u_ = air::DumpChannel(header_, "u");
    ch_v_ = air::DumpChannel(header_, "v");
    ch_w_ = air::DumpChannel(header_, "w");
    ch_vor_ = air::DumpChannel(header_, "vor");
    ch_dye_ = air::DumpChannel(header_, "dye");
    ch_pc_ = air::DumpChannel(header_, "pc");
    if (ch_u_ < 0 || ch_v_ < 0 || ch_w_ < 0) throw std::runtime_error("aero_view: " + path + ": no channels u, v and w");
    index_.reserve(tiles_.size() * 2);
    for (size_t t = 0; t < tiles_.size(); ++t) {
        const air::DumpTileData& d = tiles_[t];
        if (d.level < 0 || d.level > 15) throw std::runtime_error("aero_view: " + path + ": a tile of level " + std::to_string(d.level));
        index_[key(d.level, d.coord[0], d.coord[1], d.coord[2])] = t;
    }
}

bool AirDump::has(Field field) const {
    switch (field) {
        case Field::Speed: return ch_u_ >= 0 && ch_v_ >= 0 && ch_w_ >= 0;
        case Field::Pressure: return ch_pc_ >= 0;
        case Field::Dye: return ch_dye_ >= 0;
        case Field::Vorticity: return ch_vor_ >= 0;
    }
    return false;
}

double AirDump::cell_size(int level) const { return std::ldexp(double(header_.h0), -level); }

Eigen::Vector3d AirDump::cell_center(size_t tile, int cell) const {
    const air::DumpTileData& d = tiles_[tile];
    const int n = header_.dim;
    const double dx = cell_size(d.level);
    const int ijk[3] = {cell / (n * n), (cell / n) % n, cell % n};
    return {(double(d.coord[0]) * n + ijk[0] + 0.5) * dx, (double(d.coord[1]) * n + ijk[1] + 0.5) * dx,
            (double(d.coord[2]) * n + ijk[2] + 0.5) * dx};
}

double AirDump::centred(int ch, int axis, size_t tile, int cell) const {
    const int n = header_.dim;
    const int stride[3] = {n * n, n, 1};
    const int ijk[3] = {cell / (n * n), (cell / n) % n, cell % n};
    const double lower = channel(ch, tile, cell);
    if (ijk[axis] + 1 < n) return 0.5 * (lower + channel(ch, tile, cell + stride[axis]));
    const air::DumpTileData& d = tiles_[tile];
    int c[3] = {d.coord[0], d.coord[1], d.coord[2]};
    ++c[axis];
    const auto it = index_.find(key(d.level, c[0], c[1], c[2]));
    if (it == index_.end()) return lower;   // a leaf of another level, or outside the domain
    return 0.5 * (lower + channel(ch, it->second, cell - (n - 1) * stride[axis]));
}

double AirDump::value(Field field, size_t tile, int cell, double p_scale) const {
    switch (field) {
        case Field::Speed: {
            const double u = centred(ch_u_, 0, tile, cell), v = centred(ch_v_, 1, tile, cell), w = centred(ch_w_, 2, tile, cell);
            return std::sqrt(u * u + v * v + w * w);
        }
        case Field::Pressure: return ch_pc_ < 0 ? 0.0 : p_scale * channel(ch_pc_, tile, cell);
        case Field::Dye: return ch_dye_ < 0 ? 0.0 : channel(ch_dye_, tile, cell);
        case Field::Vorticity: return ch_vor_ < 0 ? 0.0 : channel(ch_vor_, tile, cell);
    }
    return 0.0;
}

double AirDump::max_abs(Field field, double p_scale) const {
    if (!has(field)) return 0.0;
    double m = 0.0;
    for (size_t t = 0; t < tiles_.size(); ++t)
        for (int i = 0; i < header_.cells; ++i)
            if (interior(t, i)) m = std::max(m, std::abs(value(field, t, i, p_scale)));
    return m;
}

SliceMesh make_slice(const AirDump& dump, Field field, int axis, double pos, double p_scale) {
    SliceMesh s;
    const int n = dump.header().dim;
    const int stride[3] = {n * n, n, 1};
    const int a = axis, p = (axis + 1) % 3, q = (axis + 2) % 3;   // the plane's two axes, (p, q, a) right-handed
    std::vector<double> V;
    for (size_t t = 0; t < dump.tiles().size(); ++t) {
        const air::DumpTileData& d = dump.tiles()[t];
        const double dx = dump.cell_size(d.level);
        const double lo = double(d.coord[a]) * n * dx;
        if (pos < lo || pos >= lo + n * dx) continue;
        const int ia = std::min(n - 1, std::max(0, int(std::floor((pos - lo) / dx))));
        for (int ip = 0; ip < n; ++ip)
            for (int iq = 0; iq < n; ++iq) {
                const int cell = ia * stride[a] + ip * stride[p] + iq * stride[q];
                if (!dump.interior(t, cell)) continue;
                const double p0 = (double(d.coord[p]) * n + ip) * dx, q0 = (double(d.coord[q]) * n + iq) * dx;
                const int first = int(V.size() / 3);
                const double corners[4][2] = {{p0, q0}, {p0 + dx, q0}, {p0 + dx, q0 + dx}, {p0, q0 + dx}};
                for (const auto& c : corners) {
                    double x[3];
                    x[a] = pos, x[p] = c[0], x[q] = c[1];
                    V.insert(V.end(), x, x + 3);
                }
                s.quads.push_back({first, first + 1, first + 2, first + 3});
                s.value.push_back(dump.value(field, t, cell, p_scale));
                if (d.level >= 0 && d.level < 16) ++s.per_level[size_t(d.level)];
            }
    }
    s.V.resize(Eigen::Index(V.size() / 3), 3);
    for (Eigen::Index r = 0; r < s.V.rows(); ++r)
        for (int k = 0; k < 3; ++k) s.V(r, k) = V[size_t(3 * r + k)];
    return s;
}

DyeCloud make_dye_cloud(const AirDump& dump, double dye_min) {
    DyeCloud c;
    std::vector<Eigen::Vector3d> P;
    const int cells = dump.header().cells;
    for (size_t t = 0; t < dump.tiles().size(); ++t) {
        const double r = 0.5 * dump.cell_size(dump.tiles()[t].level);
        for (int i = 0; i < cells; ++i) {
            if (!dump.interior(t, i)) continue;
            const double dye = dump.value(Field::Dye, t, i, 0.0);
            if (!(dye >= dye_min)) continue;
            P.push_back(dump.cell_center(t, i));
            c.radius.push_back(r);
            c.dye.push_back(dye);
        }
    }
    c.P.resize(Eigen::Index(P.size()), 3);
    for (size_t i = 0; i < P.size(); ++i) c.P.row(Eigen::Index(i)) = P[i].transpose();
    return c;
}

}  // namespace aero_view
