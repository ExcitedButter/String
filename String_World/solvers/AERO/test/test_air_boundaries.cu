// The box scene's boundaries: the open-side rule, the solids, the dryer (S2 P7, P8, section 4.5; section 7 test 15)
#undef NDEBUG   // the Release preset defines NDEBUG; without this every assert below is compiled out
// (a1) the open-side rule on a 1 m box with x+, y-, y+ and z+ open (inflow [3, 1, 0.5]), fine_level 5, whose refine boxes
//     put the y+ layer at level 4 above an interior refined to 5, at level 5 above an interior of level 4, and refine the
//     y+/z+ edge: random face velocities through FluidEuler::applyVelocityBC (the clear, the boundary velocities, the
//     rule), then every DIRICHLET leaf cell checked against the rule recomputed on the host from the leaf cells (the walk
//     across tiles, levels and edges; finer: the mean of the faces that tile the inward cell's, coarser: the parent's face;
//     the face between the layer and the interior left as it was). The rule's acceptance on the S1 divergent scene (S2
//     section 7 test 13) is test_air_open_sides.
// (b) the dryer alone (S2 section 7 test 15): app/config/air/dryer_alone.json (a 4 cm dryer at 12 m/s, ramp 0.1 s, in the
//     teaser's domain with five open sides, fine_level 5) through AirSolver stepped by the Driver's step rule for 20 frames:
//     the mass balance holds after every adaptation (the solver throws otherwise; also checked here on its last check of
//     every step, |net flux| <= 1e-6 U A_out, and the checks counted); the discrete discs A_out = A_in near pi R^2; from the
//     frame-20 dump the jet is visible: the largest axial speed of the four cells around the axis at 5 D >= 0.7 U (S2
//     section 7 test 15, v0.3); the dye source: dye 1 in front of the outlet (its value on the axis at 5 D reported); the
//     leaf tiles that meet the dryer dilated by band_cells cells, or its nozzle volume (the outlet disc extruded by 2 D),
//     are of fine_level. The centreline speed at x - x_out in [10 D, 20 D] fitted to U_c / U = B D / (x - x_0) over the
//     points where it is above 0 is reported, not asserted (S2 section 7 test 15, v0.3): at frame 20 (t = 0.105 s, the end
//     of the 0.1 s ramp) the jet's front is at about 6 D, so that window lies ahead of it (B about 0.005); the developed jet
//     of a 100-frame run (frames 60 to 100) gives B about 12 there, an inviscid jet at 10 cells per diameter against the 5.8
//     to 6.1 measured.
// (c) the solids, unit: in a closed 1 m box without flow (fine_level 4) a sphere at rest: every leaf cell whose centre is
//     inside it is NEUMANN and of fine_level, every face with one of its cells on a side is exactly 0 in u* and u^{n+1},
//     the other cells outside the sides' layers INTERIOR; a box translating at 1 m/s along x (z- open, the box otherwise
//     closed): its faces carry exactly 1 m/s along x and 0 along y, z (u* and u^{n+1}); the mass balance (exactly 0) and
//     StepInfo's solid faces; floor_z (0.0625 m, NaN with z- open); the parse's errors, each naming its key; the Driver
//     (Run_FluidEuler) refuses a scene with solids.
// (d) the commit's sealed-group check with solids (Task 7's review): a static 90 cm sheet spanning a closed 1 m box seals
//     the air below it from the air above (two pockets, one sealed group); with a sphere at rest below it the step commits,
//     and with a dryer pumping below it (U = 12 m/s, no ramp; a tilted axis through a point that is no centre of symmetry of
//     the cells, so that its discs differ and its outlet and intake net to float rounding, not to 0) too, where the
//     threshold without the solids' term, 1e-9 x A_W x max |w| = 0 for a sheet at rest, threw.
// The summary line gives (a1)'s counts, (b)'s B, x_0, balance and timing. With an argument (a1, b, c or d) only that part
// runs.
#include "Common.h"
#include "FluidEulerInitializer.h"   // Run_FluidEuler: the Driver must refuse a scene with solids
#include "air_dump.h"
#include "air_solver.h"
#include "air_test_hooks.h"
#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <exception>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <sstream>
#include <string>
#include <tuple>
#include <vector>

namespace fs = std::filesystem;

static const fs::path kOut = fs::path(CS_TEST_OUTPUT_DIR) / "air_boundaries";
constexpr uint8_t kDirichlet = 0x1, kInterior = 0x2, kNeumann = 0x4, kTypeBits = 0x0F;   // PoissonTile.h's CellType
constexpr double kH0 = 0.125;                                                              // a level-0 cell (m)

static double CellSize(int level) { return kH0 / double(1 << level); }

// a fixed sequence of uniform numbers in [-1, 1)
struct Lcg {
    uint64_t s;
    explicit Lcg(uint64_t seed) : s(seed) {}
    double next() {
        s = s * 6364136223846793005ull + 1442695040888963407ull;
        return double(s >> 11) / double(1ull << 53) * 2.0 - 1.0;
    }
};

// a scene: the driver's keys and the scene's, with `box` and the given levels; output under kOut / tag
static json Config(const json& box, int fine_level, const std::string& tag, double particle_life = 0.5) {
    const json scene = {{"test", "box"}, {"coarse_level", 1}, {"fine_level", fine_level}, {"flowmap_stride", 5}, {"refine_threshold", 0.1},
                        {"gravity", 0.0}, {"particle_life", particle_life}, {"sdf_isovalue", 0.025}, {"reserve_particles_m", 1}, {"dump_stride", 1},
                        {"box", box}};
    const json driver = {{"cfl", 0.5}, {"fps", 200}, {"first_frame", 0}, {"last_frame", 1}, {"min_step_frame_fraction", 0.0},
                         {"output_base_dir", (kOut / tag).string()}, {"queue_size", 10}, {"snapshot_stride", 0}};
    return json{{"driver", driver}, {"scene", scene}, {"simulator", "euler"}};
}

static json ClosedSides() {
    return {{"x-", "neumann"}, {"x+", "neumann"}, {"y-", "neumann"}, {"y+", "neumann"}, {"z-", "neumann"}, {"z+", "neumann"}};
}

// the message of what constructing the solver from the scene throws, "" when it does not
static std::string ConstructionError(const json& scene) {
    try {
        air::AirSolver solver(scene);
    } catch (const std::string& msg) {   // Cirrus's Error()
        return msg;
    } catch (const std::exception& e) {
        return e.what();
    }
    return "";
}

// ------------------------------------------------------------------------------------------------- leaf cells, host side

// the newest grid's leaf cells (air::LeafCells) by (level, i, j, k)
struct LeafIndex {
    std::vector<air::LeafCell> cells;
    std::map<std::tuple<int, int, int, int>, int> at;
    explicit LeafIndex(std::vector<air::LeafCell> c) : cells(std::move(c)) {
        for (int n = 0; n < int(cells.size()); ++n) at[std::make_tuple(cells[n].level, cells[n].ijk[0], cells[n].ijk[1], cells[n].ijk[2])] = n;
    }
    int find(int level, const int g[3]) const {
        const auto it = at.find(std::make_tuple(level, g[0], g[1], g[2]));
        return it == at.end() ? -1 : it->second;
    }
};

// ------------------------------------------------------------------------------------------------------------ (a1)

// the domain's side of the coarse cell G (coarse cells n per axis): x-, x+, y-, y+, z-, z+ as 0 ... 5, the first one it
// touches (FluidParams::queryBoundaryDirection1's order), -1 inside
static int CoarseSide(const int G[3], const int n[3]) {
    for (int a = 0; a < 3; ++a) {
        if (G[a] == 0) return 2 * a;
        if (G[a] == n[a] - 1) return 2 * a + 1;
    }
    return -1;
}

// the lower face along a of the region of cell (level, g), from the leaf cells (src/air/boundaries.h's RegionLowerFace):
// a leaf there, its face; inside a coarser leaf, that leaf's face; refined, the mean of the four children's on its lower side.
// kind gets 0, -1 (coarser) or +1 (finer) for the top call
static double RegionFace(const LeafIndex& leaves, const std::vector<float>& u, int level, const int g[3], int a, int* kind = nullptr) {
    int c = leaves.find(level, g);
    if (c >= 0) {
        if (kind) *kind = 0;
        return u[3 * size_t(c) + a];
    }
    for (int up = 1; up <= level; ++up) {
        const int p[3] = {g[0] >> up, g[1] >> up, g[2] >> up};
        c = leaves.find(level - up, p);
        if (c >= 0) {
            if (kind) *kind = -1;
            return u[3 * size_t(c) + a];
        }
    }
    if (kind) *kind = 1;
    assert(level + 1 < 10);
    const int b = a == 0 ? 1 : 0, d = a == 2 ? 1 : 2;
    double sum = 0;
    for (int ob = 0; ob < 2; ++ob)
        for (int od = 0; od < 2; ++od) {
            int ch[3] = {2 * g[0], 2 * g[1], 2 * g[2]};
            ch[b] += ob, ch[d] += od;
            sum += 0.25 * RegionFace(leaves, u, level + 1, ch, a);
        }
    return sum;
}

static void TestOpenSideRule(int& n_checked, int counts[4]) {
    const json box = {{"domain_tiles", {1, 1, 1}},
                      {"boundary", {{"x-", "neumann"}, {"x+", "open"}, {"y-", "open"}, {"y+", "open"}, {"z-", "neumann"}, {"z+", "open"}}},
                      {"inflow_velocity", {3.0, 1.0, 0.5}},
                      {"refine",
                       {{"boxes",
                         {{{"min", {0.20, 0.88, 0.30}}, {"max", {0.40, 0.93, 0.50}}},    // inward of the y+ layer: 5 there, the layer 4
                          {{"min", {0.60, 0.95, 0.30}}, {"max", {0.80, 1.00, 0.50}}},    // the y+ layer at 5 above an interior of 4
                          {{"min", {0.40, 0.95, 0.95}}, {"max", {0.60, 1.00, 1.00}}}}},  // the y+ / z+ edge
                        {"initial", true}}}};
    air::AirSolver solver(Config(box, 5, "a1"));
    const LeafIndex leaves(air::LeafCells(solver));
    const size_t n = leaves.cells.size();
    std::vector<float> u_in(3 * n);
    Lcg rng(20261005);
    for (float& v : u_in) v = float(2.0 * rng.next());
    const std::vector<float> u = air::ApplyVelocityBC(solver, u_in, 0.0);
    const int coarse = 1, nc[3] = {16, 16, 16};   // a 1 m box: 16 cells of coarse_level 1 per axis
    const bool open_side[6] = {false, true, true, true, false, true};
    auto open_coarse = [&](const int G[3]) {
        const int s = CoarseSide(G, nc);
        return s >= 0 && open_side[s];
    };
    n_checked = 0;
    for (size_t c = 0; c < n; ++c) {
        const air::LeafCell& cell = leaves.cells[c];
        if ((cell.type & kTypeBits) != kDirichlet) continue;
        const int L = cell.level, k = L - coarse;
        const int* g = cell.ijk;
        const int G[3] = {g[0] >> k, g[1] >> k, g[2] >> k};
        const int side = CoarseSide(G, nc);
        assert(side >= 0 && open_side[side]);   // a DIRICHLET cell lies in an open side's layer
        const int axis = side / 2, off = side % 2 ? 1 : -1;
        // the walk, as boundaries.h
        int Gw[3] = {G[0], G[1], G[2]}, gi[3] = {g[0], g[1], g[2]}, ax = axis, of = off, steps = 0;
        bool found = false;
        while (!found && steps < 3) {
            ++steps;
            Gw[ax] -= of;
            gi[ax] = of < 0 ? (Gw[ax] << k) : (((Gw[ax] + 1) << k) - 1);
            if (open_coarse(Gw)) {
                const int s2 = CoarseSide(Gw, nc);
                ax = s2 / 2, of = s2 % 2 ? 1 : -1;
            } else {
                found = true;
            }
        }
        assert(found);
        int Gb[3] = {G[0], G[1], G[2]};
        Gb[axis] -= 1;
        const bool skip_normal = off > 0 && (g[axis] & ((1 << k) - 1)) == 0 && CoarseSide(Gb, nc) < 0;   // the interior below
        for (int a = 0; a < 3; ++a) {
            const double got = u[3 * c + a];
            if (a == axis && skip_normal) {   // the face between the layer and the interior: as it was
                assert(got == u_in[3 * c + a]);
                continue;
            }
            int kind = 0;
            const double want = RegionFace(leaves, u, L, gi, a, &kind);
            if (!(std::abs(got - want) <= 1e-6 * std::max(1.0, std::abs(want)))) {
                std::fprintf(stderr, "(a1) cell level %d (%d, %d, %d) face %d: %.9g, the rule gives %.9g (walk %d steps, kind %d)\n", L, g[0], g[1], g[2], a,
                             got, want, steps, kind);
                assert(false);
            }
            if (a == 0) ++counts[kind + 1];
            if (a == 0 && steps > 1) ++counts[3];
        }
        ++n_checked;
    }
    assert(counts[0] > 0 && counts[1] > 0 && counts[2] > 0 && counts[3] > 0);   // coarser, same, finer, walks that turned
}

// ------------------------------------------------------------------------------------------------------------ (b)

// the dump's leaf containing p: (tile, cell offset), tile -1 outside every leaf
struct DumpIndex {
    const air::Dump& dump;
    std::map<std::tuple<int, int, int, int>, int> at;
    explicit DumpIndex(const air::Dump& d) : dump(d) {
        for (int t = 0; t < int(d.tiles.size()); ++t) at[std::make_tuple(d.tiles[t].level, d.tiles[t].coord[0], d.tiles[t].coord[1], d.tiles[t].coord[2])] = t;
    }
    std::pair<int, int> find(const double p[3]) const {
        for (int level = dump.max_level; level >= 0; --level) {
            const double h = CellSize(level);
            int g[3], tc[3];
            for (int a = 0; a < 3; ++a) g[a] = int(std::floor(p[a] / h)), tc[a] = g[a] >> 3;
            const auto it = at.find(std::make_tuple(level, tc[0], tc[1], tc[2]));
            if (it == at.end()) continue;
            return {it->second, (g[0] - 8 * tc[0]) * 64 + (g[1] - 8 * tc[1]) * 8 + (g[2] - 8 * tc[2])};
        }
        return {-1, -1};
    }
};

struct DryerResult {
    double B = 0, x0 = 0, uc_5D = 0, dye_5D = 0, worst_balance = 0, area_out = 0, area_in = 0, ratio = 0, seconds = 0;
    int steps = 0, fit_points = 0, locked_tiles = 0;
    long long particles = 0;
};

// u_x interpolated along x at p, from the leaf holding p: its lower x face and the lower x face of the leaf after it
static double AxialSpeed(const DumpIndex& index, const double p[3]) {
    const std::pair<int, int> a = index.find(p);
    assert(a.first >= 0);
    const air::DumpTile& t = index.dump.tiles[a.first];
    const double h = CellSize(t.level), x_lo = (t.coord[0] * 8 + a.second / 64) * h;
    const double q[3] = {x_lo + h + 1e-7, p[1], p[2]};
    const std::pair<int, int> b = index.find(q);
    assert(b.first >= 0);
    const double u0 = t.data[0][a.second], u1 = index.dump.tiles[b.first].data[0][b.second];
    const double s = (p[0] - x_lo) / h;
    return (1 - s) * u0 + s * u1;
}

static DryerResult TestDryer() {
    DryerResult r;
    std::ifstream in(fs::path(CS_TEST_CONFIG_DIR) / "air" / "dryer_alone.json");
    assert(in);
    json j;
    in >> j;
    const fs::path dir = kOut / "dryer";
    fs::remove_all(dir);
    fs::create_directories(dir);
    j["driver"]["output_base_dir"] = dir.string();
    j["scene"]["box"]["dump_format"] = 1;   // AIRDUMP1, which the checks read with air::ReadDump (the scene's solids default to AIRDUMP2)
    const json& d = j.at("driver");
    const int fps = d.at("fps"), last_frame = d.at("last_frame");
    assert(last_frame == 20 && fps == 200);
    const double min_step_frame_fraction = d.at("min_step_frame_fraction"), time_per_frame = 1.0 / fps;
    const json& solid = j.at("scene").at("box").at("solids").at(0);
    const double R = solid.at("radius"), D = 2 * R, U = solid.at("outlet").at("speed"), half_length = 0.5 * double(solid.at("length"));
    const double cx = solid.at("center")[0], cy = solid.at("center")[1], cz = solid.at("center")[2];
    const int fine_level = j.at("scene").at("fine_level");
    const double x_out = cx + half_length, dx_b = CellSize(fine_level), dilation = 2 * dx_b;   // band_cells 2 (its default)
    const auto start = std::chrono::steady_clock::now();
    {
        air::AirSolver solver(j);
        int checks = 0;
        air::LastSolidBalances(solver, &checks);
        assert(checks == 1);   // at init
        double math_dt = solver.initial_dt_cfl();
        for (int frame = 1; frame <= last_frame; ++frame) {   // the Driver's step rule (test_air_solver_split)
            double t = frame * time_per_frame;
            const double next_time = (frame + 1) * time_per_frame;
            while (true) {
                double dt = std::clamp(math_dt, min_step_frame_fraction * time_per_frame, time_per_frame);
                bool last_iter = false;
                if (t + dt >= next_time) {
                    dt = next_time - t;
                    last_iter = true;
                } else if (t + 2 * dt >= next_time) {
                    dt = .5 * (next_time - t);
                }
                const air::StepInfo s = solver.begin_step(t, dt);   // throws when the mass balance fails
                const std::vector<air::SolidReport> b = air::LastSolidBalances(solver, &checks);
                assert(b.size() == 1 && checks == r.steps + 2);
                assert(std::abs(b[0].flux) <= 1e-6 * b[0].scale && b[0].faces > 0 && s.n_solid_faces == b[0].faces);
                if (b[0].scale > 0) r.worst_balance = std::max(r.worst_balance, std::abs(b[0].flux) / b[0].scale);
                r.area_out = b[0].area_out, r.area_in = b[0].area_in, r.ratio = b[0].intake_ratio;
                const air::CommitInfo c = solver.commit();
                assert(c.solve.converged == 1);
                math_dt = c.dt_cfl;
                t += dt;
                ++r.steps;
                r.particles = s.n_particles;
                if (last_iter) break;
            }
        }
        solver.dump((dir / "fluid0020.airdump").string());
    }
    r.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    // the discrete discs: the dryer's cross-section in cells of fine_level, both the full disc
    assert(r.area_out > 0 && r.area_in == r.area_out && r.ratio == 1.0);
    assert(std::abs(r.area_out - 3.14159265358979 * R * R) <= 0.2 * 3.14159265358979 * R * R);

    const air::Dump dump = air::ReadDump(dir / "fluid0020.airdump");
    const DumpIndex index(dump);
    // the centreline: the mean of u_x over the four cells around the axis y = z = cy, cz, every 1 mm
    auto centreline = [&](double x) {
        double sum = 0;
        for (int sy = -1; sy <= 1; sy += 2)
            for (int sz = -1; sz <= 1; sz += 2) {
                const double p[3] = {x, cy + sy * 1e-4, cz + sz * 1e-4};
                sum += AxialSpeed(index, p);
            }
        return 0.25 * sum;
    };
    // the jet is visible: the largest axial speed of the four cells around the axis at 5 D
    for (int sy = -1; sy <= 1; sy += 2)
        for (int sz = -1; sz <= 1; sz += 2) {
            const double p[3] = {x_out + 5 * D, cy + sy * 1e-4, cz + sz * 1e-4};
            r.uc_5D = std::max(r.uc_5D, AxialSpeed(index, p));
        }
    assert(r.uc_5D >= 0.7 * U);
    // the dye source: 1 in the cells in front of the outlet disc (set every step after the advection), carried by the jet
    auto dye = [&](double x) {
        double sum = 0;
        for (int sy = -1; sy <= 1; sy += 2)
            for (int sz = -1; sz <= 1; sz += 2) {
                const double p[3] = {x, cy + sy * 1e-4, cz + sz * 1e-4};
                const std::pair<int, int> c = index.find(p);
                assert(c.first >= 0);
                sum += dump.tiles[c.first].data[4][c.second];
            }
        return 0.25 * sum;
    };
    assert(dye(x_out + 0.5 * dx_b) == 1.0);
    r.dye_5D = dye(x_out + 5 * D);   // reported: the semi-Lagrangian dye spreads from its one-cell source
    // 1 / u_c = (x - x0) / (B D U): a least-squares line over x - x_out in [10 D, 20 D], reported (see the file's comment),
    // over the points where u_c is above 0 (ahead of the jet's front it may not be); undefined (NaN) with fewer than two
    double sx = 0, sy = 0, sxx = 0, sxy = 0;
    for (double s = 10 * D; s <= 20 * D + 1e-9; s += 1e-3) {
        const double uc = centreline(x_out + s);
        if (!(uc > 0)) continue;
        const double y = 1.0 / uc;
        sx += s, sy += y, sxx += s * s, sxy += s * y;
        ++r.fit_points;
    }
    r.B = r.x0 = std::numeric_limits<double>::quiet_NaN();
    if (r.fit_points >= 2) {
        const double m = r.fit_points, slope = (m * sxy - sx * sy) / (m * sxx - sx * sx), icept = (sy - slope * sx) / m;
        r.B = 1.0 / (slope * D * U);
        r.x0 = -icept / slope;   // from the outlet (m)
    }
    // the dryer's lock: every leaf tile that meets the dryer dilated by band_cells cells, or its nozzle volume, is of
    // fine_level (the axis-aligned cylinder's exact test: the x range and the distance from the axis in y, z)
    for (const air::DumpTile& t : dump.tiles) {
        const double size = 8 * CellSize(t.level);
        const double lo[3] = {t.coord[0] * size, t.coord[1] * size, t.coord[2] * size}, hi[3] = {lo[0] + size, lo[1] + size, lo[2] + size};
        const double qy = std::clamp(cy, lo[1], hi[1]) - cy, qz = std::clamp(cz, lo[2], hi[2]) - cz, rr = std::sqrt(qy * qy + qz * qz);
        const bool dryer = hi[0] >= cx - half_length - dilation && lo[0] <= cx + half_length + dilation && rr <= R + dilation;
        const bool nozzle = hi[0] >= x_out && lo[0] <= x_out + 2 * D && rr <= R;
        if (!(dryer || nozzle)) continue;
        ++r.locked_tiles;
        if (t.level != fine_level) {
            std::fprintf(stderr, "(b) the leaf tile (%d, %d, %d) of level %d meets the dryer's lock but is not of fine_level %d\n", t.coord[0], t.coord[1],
                         t.coord[2], t.level, fine_level);
            assert(false);
        }
    }
    assert(r.locked_tiles > 0);
    return r;
}

// ------------------------------------------------------------------------------------------------------------ (c)

// the faces with a solid's cell on a side: (cell, axis) of the owner, for the cells of `leaves` whose centre or whose lower
// neighbour's centre (one cell of its level below) lies in `inside`
template <class Inside>
static std::vector<std::pair<int, int>> SolidFaces(const LeafIndex& leaves, Inside inside) {
    std::vector<std::pair<int, int>> faces;
    for (int c = 0; c < int(leaves.cells.size()); ++c) {
        const air::LeafCell& cell = leaves.cells[c];
        const double h = CellSize(cell.level);
        const double p[3] = {(cell.ijk[0] + 0.5) * h, (cell.ijk[1] + 0.5) * h, (cell.ijk[2] + 0.5) * h};
        for (int a = 0; a < 3; ++a) {
            double q[3] = {p[0], p[1], p[2]};
            q[a] -= h;
            if (inside(p) || inside(q)) faces.push_back({c, a});
        }
    }
    return faces;
}

static void TestSolids(int& sphere_faces, int& box_faces) {
    const double h4 = CellSize(4);
    {   // a sphere at rest
        const json box = {{"domain_tiles", {1, 1, 1}}, {"boundary", ClosedSides()}, {"inflow_velocity", {0.0, 0.0, 0.0}},
                          {"solids", {{{"shape", "sphere"}, {"center", {0.5, 0.5, 0.5}}, {"radius", 0.1}}}}};
        air::AirSolver solver(Config(box, 4, "c_sphere"));
        assert(solver.floor_z() == 0.0625);
        auto inside = [](const double p[3]) {
            const double d[3] = {p[0] - 0.5, p[1] - 0.5, p[2] - 0.5};
            return d[0] * d[0] + d[1] * d[1] + d[2] * d[2] <= 0.01;
        };
        const air::StepInfo s = solver.begin_step(0.0, 1e-3);
        for (int phase = 0; phase < 2; ++phase) {   // u* after begin_step, u^{n+1} after the commit
            const LeafIndex leaves(air::LeafCells(solver));
            std::vector<float> u[3];
            for (int a = 0; a < 3; ++a) u[a] = air::ReadLeafChannel(solver, 6 + a);
            int solid_cells = 0;
            for (int c = 0; c < int(leaves.cells.size()); ++c) {
                const air::LeafCell& cell = leaves.cells[c];
                const double h = CellSize(cell.level);
                const double p[3] = {(cell.ijk[0] + 0.5) * h, (cell.ijk[1] + 0.5) * h, (cell.ijk[2] + 0.5) * h};
                const bool layer = std::min({p[0], p[1], p[2]}) < 0.0625 || std::max({p[0], p[1], p[2]}) > 0.9375;
                if (inside(p)) {
                    assert((cell.type & kTypeBits) == kNeumann && cell.level == 4);   // NEUMANN, and locked at fine_level
                    ++solid_cells;
                } else if (!layer) {
                    assert((cell.type & kTypeBits) == kInterior);
                }
            }
            assert(solid_cells > 0);
            const std::vector<std::pair<int, int>> faces = SolidFaces(leaves, inside);
            for (const auto& f : faces) assert(u[f.second][f.first] == 0.f);
            sphere_faces = int(faces.size());
            if (phase == 0) solver.commit();
        }
        assert(s.n_solid_faces > 0);
        const std::vector<air::SolidReport> b = air::LastSolidBalances(solver);
        assert(b.size() == 1 && b[0].flux == 0 && b[0].abs_flux == 0 && b[0].faces == s.n_solid_faces);
        (void)h4;
    }
    {   // a box translating at 1 m/s along x; z- open, so there is no floor
        json sides = ClosedSides();
        sides["z-"] = "open";
        const json box = {{"domain_tiles", {1, 1, 1}}, {"boundary", sides}, {"inflow_velocity", {0.0, 0.0, 0.0}},
                          {"solids", {{{"shape", "box"}, {"center", {0.5, 0.5, 0.5}}, {"size", {0.2, 0.2, 0.2}}, {"velocity", {1.0, 0.0, 0.0}}}}}};
        air::AirSolver solver(Config(box, 4, "c_box"));
        assert(std::isnan(solver.floor_z()));
        auto inside = [](const double p[3]) { return std::abs(p[0] - 0.5) <= 0.1 && std::abs(p[1] - 0.5) <= 0.1 && std::abs(p[2] - 0.5) <= 0.1; };
        const air::StepInfo s = solver.begin_step(0.0, 1e-3);
        for (int phase = 0; phase < 2; ++phase) {
            const LeafIndex leaves(air::LeafCells(solver));
            std::vector<float> u[3];
            for (int a = 0; a < 3; ++a) u[a] = air::ReadLeafChannel(solver, 6 + a);
            const std::vector<std::pair<int, int>> faces = SolidFaces(leaves, inside);
            int x_faces = 0;
            for (const auto& f : faces) {
                assert(u[f.second][f.first] == (f.second == 0 ? 1.f : 0.f));
                x_faces += f.second == 0;
            }
            assert(x_faces > 0);
            box_faces = int(faces.size());
            if (phase == 0) solver.commit();
        }
        const std::vector<air::SolidReport> b = air::LastSolidBalances(solver);
        assert(b.size() == 1 && b[0].flux == 0 && b[0].abs_flux > 0 && b[0].faces == s.n_solid_faces);
        // the box's 0.2 m faces in cells of level 4 (1/128 m): 25.6 -> the cells whose centres are inside, 26 per side; the
        // faces next to the fluid: 6 sides of 26 x 26
        assert(s.n_solid_faces == 6 * 26 * 26);
        assert(b[0].abs_flux == 2 * 26 * 26 * h4 * h4);   // the x faces carry 1 m/s
    }
    // the parse: each error names its key
    auto solids_scene = [](const json& solid) {
        const json box = {{"domain_tiles", {1, 1, 1}}, {"boundary", ClosedSides()}, {"inflow_velocity", {0.0, 0.0, 0.0}}, {"solids", {solid}}};
        return Config(box, 3, "c_parse");
    };
    const json dryer = {{"shape", "cylinder"}, {"center", {0.5, 0.5, 0.5}}, {"axis", {1, 0, 0}}, {"radius", 0.02}, {"length", 0.15},
                        {"outlet", {{"speed", 12.0}, {"ramp", 0.1}}}, {"intake", true}};
    struct Case {
        json solid;
        const char* key;
    };
    std::vector<Case> cases;
    json c1 = dryer;
    c1["colour"] = "red";
    cases.push_back({c1, "unknown key colour"});
    json c2 = dryer;
    c2.erase("radius");
    cases.push_back({c2, "missing key radius"});
    json c3 = dryer;
    c3["shape"] = "cone";
    cases.push_back({c3, "shape"});
    json c4 = dryer;
    c4.erase("intake");
    cases.push_back({c4, "intake"});
    json c5 = dryer;
    c5["velocity"] = {1, 0, 0};
    cases.push_back({c5, "velocity and outlet"});
    json c6 = dryer;
    c6["outlet"]["ramp"] = -1;
    cases.push_back({c6, "ramp"});
    json c7 = dryer;
    c7["axis"] = {0, 0, 0};
    cases.push_back({c7, "axis"});
    cases.push_back({json{{"shape", "sphere"}, {"center", {0.5, 0.5, 0.5}}, {"radius", -1}}, "radius"});
    cases.push_back({json{{"shape", "box"}, {"center", {0.5, 0.5, 0.5}}, {"size", {0.1, 0.1}}}, "size"});
    cases.push_back({json{{"shape", "sphere"}, {"center", {0.5, 0.5, 0.5}}, {"radius", 0.1}, {"intake", true}}, "intake"});
    for (const Case& c : cases) {
        const std::string msg = ConstructionError(solids_scene(c.solid));
        if (msg.find(c.key) == std::string::npos || msg.find("solids[0]") == std::string::npos) {
            std::fprintf(stderr, "(c) the solid %s: expected an error naming '%s', got '%s'\n", c.solid.dump().c_str(), c.key, msg.c_str());
            assert(false);
        }
    }
    // the Driver refuses a scene with solids: their lock and mass balance run in AirSolver's steps
    {
        json scene = solids_scene(dryer);
        std::string msg;
        try {
            Run_FluidEuler(scene);
        } catch (const std::string& m) {
            msg = m;
        }
        assert(msg.find("solids") != std::string::npos && msg.find("AirSolver") != std::string::npos);
    }
}

// ------------------------------------------------------------------------------------------------------------ (d)

static void TestSealedGroupWithSolids(int& pockets, double& dryer_ratio) {
    // asset/air/plate_90x90.obj, at z = 0.5 m, reaches into the NEUMANN layers on all four sides
    const fs::path plate = fs::path(CS_TEST_ASSET_DIR) / "air" / "plate_90x90.obj";
    const json sheet = {{"mesh", plate.string()}, {"sigma_s", 0.08}, {"motion", {{"type", "static"}}}};
    const json sphere = {{"shape", "sphere"}, {"center", {0.5, 0.5, 0.25}}, {"radius", 0.05}};
    // a tilted axis through a point that is no centre of symmetry of the cell centres, so that the discrete outlet and
    // intake differ and their float face velocities net to rounding, not to 0 (a dryer centred on a cell corner, as
    // dryer_alone.json's, has two congruent discs: U_in = U exactly)
    const json dryer = {{"shape", "cylinder"}, {"center", {0.5011, 0.4993, 0.2504}}, {"axis", {1, 0.2, 0.1}}, {"radius", 0.02}, {"length", 0.15},
                        {"outlet", {{"speed", 12.0}}}, {"intake", true}};
    for (const json& solid : {sphere, dryer}) {
        const json box = {{"domain_tiles", {1, 1, 1}}, {"boundary", ClosedSides()}, {"inflow_velocity", {0.0, 0.0, 0.0}},
                          {"sheets", {sheet}}, {"solids", {solid}}};
        air::AirSolver solver(Config(box, 5, "d"));
        std::pair<air::StepInfo, air::CommitInfo> step;
        try {
            step = solver.step_prescribed(0.0, 1e-4);
        } catch (const std::exception& e) {
            std::fprintf(stderr, "(d) %s below a sheet sealing a closed box: %s\n", solid.at("shape").get<std::string>().c_str(), e.what());
            assert(false);
        }
        assert(step.first.n_pockets == 2 && step.first.n_components == 2);   // below and above the sheet: one sealed group
        assert(step.first.n_solid_faces > 0);
        const std::vector<air::SolidReport> b = air::LastSolidBalances(solver);
        assert(b.size() == 1);
        if (solid.at("shape") == "cylinder") {   // it pumps, and its discs differ
            assert(b[0].abs_flux > 0 && b[0].scale > 0 && b[0].intake_ratio > 0 && b[0].intake_ratio != 1.0);
            dryer_ratio = b[0].intake_ratio;
        }
        pockets = step.first.n_pockets;
    }
}

// with an argument (a1, b, c or d) only that part runs
int main(int argc, char** argv) {
    const std::string only = argc > 1 ? argv[1] : "";
    auto run = [&](const char* part) { return only.empty() || only == part; };
    fs::create_directories(kOut);
    int a1_cells = 0, a1_counts[4] = {0, 0, 0, 0};
    if (run("a1")) TestOpenSideRule(a1_cells, a1_counts);
    int sphere_faces = 0, box_faces = 0;
    if (run("c")) TestSolids(sphere_faces, box_faces);
    int pockets = 0;
    double dryer_ratio = 0;
    if (run("d")) TestSealedGroupWithSolids(pockets, dryer_ratio);
    DryerResult dr;
    if (run("b")) dr = TestDryer();
    const std::string fit = dr.fit_points >= 2 ? "B " + std::to_string(dr.B) + ", x0 " + std::to_string(dr.x0) + " m over " + std::to_string(dr.fit_points) +
                                                     " points"
                                               : "B undefined (" + std::to_string(dr.fit_points) + " points with u_c > 0)";
    std::printf("test_air_boundaries: OK%s (a1 %d layer cells, inward coarser/same/finer %d/%d/%d, %d at edges; c %d + %d solid faces; d %d pockets, "
                "U_in/U %.6f; b %d steps %.0f s, %lld particles, A_out %.4g m^2, balance %.1e, max u on the axis at 5D %.2f m/s, dye(5D) %.3f, %s, "
                "%d locked tiles)\n",
                only.empty() ? "" : (" [" + only + " only]").c_str(), a1_cells, a1_counts[0], a1_counts[1], a1_counts[2], a1_counts[3], sphere_faces,
                box_faces, pockets, dryer_ratio, dr.steps, dr.seconds, dr.particles, dr.area_out, dr.worst_balance, dr.uc_5D, dr.dye_5D, fit.c_str(),
                dr.locked_tiles);
    return 0;
}
