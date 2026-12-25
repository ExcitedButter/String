// Snapshot, restore and discard, and the step's call order (S2 sections 4.9, 8; P10; section 7 test 7; src/air/snapshot.h)
#undef NDEBUG   // the Release preset defines NDEBUG; without this every assert below is compiled out
// The scene (S2 section 7 test 7; the plan's 0.5 m box: a box scene's domain is whole metres, so the box is 1 m): a closed
// 1 m box without flow, fine_level 5 (dx_5 = 1/256 m), the 10 x 10 cm plate (asset/air/plate_10x10.obj, normal +z) at its
// centre as an interface sheet (sigma_s 0.08 kg/m^2) oscillating along its normal (oscillate, amplitude 2 mm, frequency 2 Hz:
// 2.5 cm/s at t = 0), particles seeded in the 20 x 20 x 10 cm box around it (scene.box.refine, initial) and replaced every
// third step (particle_life 0.012 s: step 10 reseeds), steps of 1/200 s.
// The closed box is one component, a pocket, so every step runs as step_prescribed runs it (S2 section 3.2): begin_prescribed,
// one robin_solve at the default beta (the pocket's level), commit(w_c = tau N v); here in those pieces, so that the walls
// and the warm start can be read between them (every wall's pocket_side is 1, its sides in the pocket). The flow-map ring
// holds flowmap_stride + 2 = 7 grids from step 6 on.
// (a) a snapshot before step 10 (time_step_counter 9, flow-map phase 4: the NFM chain reads the ring's grids 1 to 5, down to
//     the oldest it may read), step 10, restore, step 10 again. The step rotates the ring by one and the restore rotates it
//     back (the same grids in the snapshot's order, the same NFM query grid); after the restore the particles are the
//     snapshot's bit for bit (pos, start_time, impulse, matT, in their order) in the same storage (the vector neither
//     reallocated nor shrunk), and walls() and components() are empty (the dropped step's). The redo's walls equal the
//     first run's field for field, and so do its warm start J0 (read on the restored previous grid's channel 5, the pressure
//     impulse P of step 9, CM section 7.7), its
//     particles after the step (the reseeding RNG and the particle counter put back) and its counts (faces_replaced_sl
//     among them: the back-march saw the same chain-grid walls); the two steps' dumps hold the same leaf tiles and cell
//     types, and u, v and w agree within the P2G's float-atomic noise (air_compare.py's measure, the relative L2 over the
//     INTERIOR cells, at most kFieldTolerance = 1e-5, the plan's 1e-3 tightened: measured 1.0e-7 to 1.5e-7 over ten runs, no
//     tile bit for bit; the bound leaves room for a face whose uw sum crosses the NFM threshold in one run only, while a
//     wrong restore fails the particles' bitwise checks). Step 10 replaces every particle (those of step 7 expire before
//     anything reads them), so its redo tests the RNG, the counter, the ring and the phase; (b) redoes steps whose particles
//     come from before them;
// (b) restore after the redo's commit (the snapshot stays: back before step 10 again), begin step 10 (its walls and warm start
//     again the first run's) and discard it, then step 10 with h/2, which runs and commits with a warm start (the discard
//     kept the previous grid's committed x and its flag); step 11 (a flow-map phase 0, which moves the NFM query grid to the
//     newest grid: the restore puts it back) and step 12 (phase 1) each twice around a snapshot, compared as (a)'s step 10:
//     the particles of step 10 are alive in both, so step 11's redo starts from restored positions and start times (phase 0
//     resets impulse and matT from the grid) and step 12's also from restored impulses and matT, which its advection and
//     P2G read;
// (c) misuse (S2 section 8; the plan's Review Focus 5): restore() and discard() without a snapshot, commit and robin_solve
//     without begin_step, snapshot() before the ring is full (before steps 1 and 6: 1 and 6 of its 7 grids), a second
//     commit, robin_solve after the commit, begin_step and snapshot() during a step, restore() after two steps, discard()
//     after a commit: each throws std::logic_error naming the call, and the run goes on (the ring keeps its 7 grids); a
//     begin_step that throws midway (the tile-hash load check at a test-only capacity, after the ring's rotation and the
//     particles' advection) leaves a failed step: snapshot(), begin_prescribed, begin_step, commit, robin_solve, warm_start_J,
//     walls(), components() and initial_dt_cfl() throw "failed in begin_step" until restore() takes the run back to the
//     snapshot before it, and a fresh begin_step runs; on a scene without a sheet (begin_step(t, h), commit()) the same order
//     checks, a snapshot, a discard and the redo, and a failed begin_step that discard() ends;
// (d) the previous grid after the restore and after the discard: the same leaf tiles with the same cell types (their wall
//     bits included) and channels 4 (the committed x of step 9, not all 0), 5 (its pressure impulse P, not all 0: the gauge's
//     trace writes the node values of channel 4 into channel 3 of the previous grid, never channel 5), 6 to 8 (u) and 10 (dye)
//     bit for bit as before the step, every leaf cell compared; and its side table: the slots of step 9's walls hold their triangle and
//     barycentric weights bit for bit (S2 section 4.3 v0.5: begin_step swaps the solver's two side tables before its build, and the
//     restore and the discard swap them back, so the next step's trace reads the previous grid's own slots, as the dropped step's did;
//     before v0.5 the restore reset the grid's block indices), and it is the array the grid had before the step (air::SideTableIdentity:
//     every begin_step builds into the other one; the slots alone cannot show the swap here, the plate's crossings keeping their
//     barycentric weights from step to step). Every run of step 10 (phase 4) finds every wall's predecessor there (the ledger's
//     trace_no_predecessor 0).
// The summary line gives the particles and the times (cudaEvents, StepInfo::snapshot_ms and restore_ms) of the first snapshot,
// which allocates the pinned buffer, of the restore after step 10, and the means of five snapshots and five restores at the
// end of the run; and the measured noise.
#include "Common.h"   // json
#include "air_dump.h"
#include "air_solver.h"
#include "air_test_hooks.h"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <initializer_list>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

namespace fs = std::filesystem;

static const fs::path kOut = fs::path(CS_TEST_OUTPUT_DIR) / "air_snapshot";
static const fs::path kPlate10 = fs::path(CS_TEST_ASSET_DIR) / "air" / "plate_10x10.obj";
constexpr uint8_t kInterior = 0x2;   // PoissonTile.h
constexpr double kStep = 1.0 / 200;
constexpr double kSigma = 0.08;
constexpr int kRing = 7;                   // flowmap_stride 5 + 2
constexpr int kSnapshotStep = 10;          // phase 4 of the flow map
constexpr double kFieldTolerance = 1e-5;   // relative L2 of u, v, w between the two runs of step 10
// a particle older than this is removed: the particles of a step are replaced three steps later (0.015 s > 0.012 s), at steps
// 1, 4, 7 and 10, so that step 10 reseeds (the RNG and the particle counter) and its new particles take their impulse through
// the NFM chain (flow-map phase 4)
constexpr double kParticleLife = 0.012;

static bool Contains(const std::string& s, const std::string& part) { return s.find(part) != std::string::npos; }

// ------------------------------------------------------------------------------------------------------------ scene

// the closed 1 m box at fine_level with particles seeded around the centre; with the oscillating plate as its sheet or none
static json Scene(bool sheet, int fine_level, const std::string& tag) {
    const json sides = {{"x-", "neumann"}, {"x+", "neumann"}, {"y-", "neumann"}, {"y+", "neumann"}, {"z-", "neumann"}, {"z+", "neumann"}};
    json box = {{"domain_tiles", {1, 1, 1}}, {"inflow_velocity", {0.0, 0.0, 0.0}}, {"boundary", sides}, {"rho", 1.2}, {"band_cells", 2}};
    box["refine"] = {{"boxes", json::array({{{"min", {0.4, 0.4, 0.45}}, {"max", {0.6, 0.6, 0.55}}}})}, {"initial", true}};
    box["dump_format"] = 1;   // AIRDUMP1, which CompareDumps reads with air::ReadDump (a scene with a sheet defaults to AIRDUMP2)
    if (sheet)
        box["sheets"] = json::array({{{"mesh", kPlate10.string()},
                                      {"sigma_s", kSigma},
                                      {"motion", {{"type", "oscillate"}, {"axis", {0.0, 0.0, 1.0}}, {"amplitude", 0.002}, {"frequency", 2.0}}}}});
    const json scene = {{"test", "box"}, {"coarse_level", 1}, {"fine_level", fine_level}, {"flowmap_stride", 5}, {"refine_threshold", 0.1},
                        {"gravity", 0.0}, {"particle_life", kParticleLife}, {"sdf_isovalue", 0.025}, {"reserve_particles_m", 1}, {"dump_stride", 0},
                        {"box", box}};
    const json driver = {{"cfl", 0.5}, {"fps", 200}, {"first_frame", 0}, {"last_frame", 1}, {"min_step_frame_fraction", 0.0},
                         {"output_base_dir", (kOut / tag).string()}, {"queue_size", 10}, {"snapshot_stride", 0}};
    return json{{"driver", driver}, {"scene", scene}, {"simulator", "euler"}};
}

// ------------------------------------------------------------------------------------------------------------ a step

struct StepRecord {
    air::StepInfo begin;
    air::CommitInfo commit;
    std::vector<air::Wall> walls;
    std::vector<double> J0;   // warm_start_J after begin_step
    int no_predecessor = -1;  // the ledger's trace_no_predecessor of the step
};

// begin_prescribed, the warm start, and with a pocket the Robin solve at the default beta = sigma_s A |tau| (a wall of tau 0
// closed), as step_prescribed runs it; the step is left in progress
static StepRecord Begin(air::AirSolver& solver, double t, double h) {
    StepRecord r;
    r.begin = solver.begin_prescribed(t, h);
    r.no_predecessor = solver.ledger_values().trace_no_predecessor;
    const air::WallList walls = solver.walls();
    r.walls.assign(walls.host_walls, walls.host_walls + walls.n);
    r.J0.assign(walls.n, 0.0);
    solver.warm_start_J(r.J0.data());
    const std::vector<double> nv = air::PrescribedNormalSpeeds(solver);
    assert(int(nv.size()) == walls.n);
    if (r.begin.n_pockets > 0) {
        std::vector<double> beta(walls.n);
        for (int w = 0; w < walls.n; ++w) {
            const air::Wall& f = walls.host_walls[w];
            assert(f.pocket_side == 1);   // the closed box is a pocket, on both sides of every wall
            beta[w] = f.tau == 0 ? std::numeric_limits<double>::infinity() : kSigma * f.area * std::abs(f.tau);
        }
        air::SolveInfo info;
        solver.robin_solve(nv.data(), beta.data(), nullptr, nullptr, &info);
        assert(info.converged == 1);
    }
    return r;
}

// commit(w_c = tau N v) with the walls of the last begin_step
static air::CommitInfo Commit(air::AirSolver& solver) {
    const air::WallList walls = solver.walls();
    const std::vector<double> nv = air::PrescribedNormalSpeeds(solver);
    assert(int(nv.size()) == walls.n);
    std::vector<double> w_c(walls.n);
    for (int w = 0; w < walls.n; ++w) w_c[w] = walls.host_walls[w].tau * nv[w];
    return solver.commit(w_c.data(), nullptr);
}

static StepRecord Step(air::AirSolver& solver, double t, double h) {
    StepRecord r = Begin(solver, t, h);
    r.commit = Commit(solver);
    assert(r.commit.solve.converged == 1);
    return r;
}

// ------------------------------------------------------------------------------------------------------------ records

static bool SameWall(const air::Wall& a, const air::Wall& b) {
    return a.tile == b.tile && a.cell == b.cell && a.axis == b.axis && a.triangle == b.triangle && a.b[0] == b.b[0] && a.b[1] == b.b[1] &&
           a.b[2] == b.b[2] && a.tau == b.tau && a.area == b.area && a.pocket_side == b.pocket_side;
}
static bool SameWalls(const std::vector<air::Wall>& a, const std::vector<air::Wall>& b) {
    bool same = a.size() == b.size();
    for (size_t w = 0; same && w < a.size(); ++w) same = SameWall(a[w], b[w]);
    if (!same) std::fflush(stdout), std::fprintf(stderr, "walls: %zu and %zu, not the same\n", a.size(), b.size());
    return same;
}
// (d): the newest grid's side-table slots at walls (a list of its step's walls) hold those walls' triangles and barycentric weights
// (floats of the list's doubles, bit for bit)
static bool SameSlots(air::AirSolver& solver, const std::vector<air::Wall>& walls, const char* what) {
    const std::vector<air::WallSlotRead> slots = air::NewestWallSlots(solver, walls);
    bool same = slots.size() == walls.size() && !walls.empty();
    for (size_t w = 0; same && w < walls.size(); ++w) {
        same = slots[w].triangle == walls[w].triangle;
        for (int k = 0; k < 3; ++k) same = same && slots[w].b[k] == float(walls[w].b[k]);
    }
    if (!same) std::fflush(stdout), std::fprintf(stderr, "the side table %s: not the slots of the grid's walls\n", what);
    return same;
}
static double MaxAbs(const std::vector<double>& v) {
    double m = 0;
    for (double x : v) m = std::max(m, std::abs(x));
    return m;
}

template <class T> static bool SameBits(const std::vector<T>& a, const std::vector<T>& b) {
    return a.size() == b.size() && (a.empty() || std::memcmp(a.data(), b.data(), a.size() * sizeof(T)) == 0);
}

struct Particles {
    std::vector<float> fields;   // 15 per particle: pos, impulse, matT
    std::vector<double> times;
};
static Particles ReadParticles(air::AirSolver& solver) {
    Particles p;
    air::ParticleState(solver, p.fields, p.times);
    return p;
}
static bool SameParticles(const Particles& a, const Particles& b) { return SameBits(a.fields, b.fields) && SameBits(a.times, b.times); }

// the newest grid's leaf cells and the channels (d) compares
constexpr int kGridChannels[6] = {4, 5, 6, 7, 8, 10};
struct GridRecord {
    std::vector<air::LeafCell> cells;
    std::vector<float> channel[6];
};
static GridRecord ReadGrid(air::AirSolver& solver) {
    GridRecord g;
    g.cells = air::LeafCells(solver);
    for (int c = 0; c < 6; ++c) g.channel[c] = air::ReadLeafChannel(solver, kGridChannels[c]);
    return g;
}
static bool SameGrid(const GridRecord& a, const GridRecord& b, const char* what) {
    bool cells = a.cells.size() == b.cells.size();
    for (size_t i = 0; cells && i < a.cells.size(); ++i)
        cells = a.cells[i].level == b.cells[i].level && a.cells[i].type == b.cells[i].type &&
                std::memcmp(a.cells[i].ijk, b.cells[i].ijk, sizeof(a.cells[i].ijk)) == 0;
    bool same = cells;
    for (int c = 0; c < 6; ++c) {
        const bool s = SameBits(a.channel[c], b.channel[c]);
        if (!s) std::fflush(stdout), std::fprintf(stderr, "(d) %s: channel %d differs\n", what, kGridChannels[c]);
        same = same && s;
    }
    if (!cells) std::fflush(stdout), std::fprintf(stderr, "(d) %s: the leaf cells differ (%zu and %zu)\n", what, a.cells.size(), b.cells.size());
    return same;
}

// the two dumps of a step: the leaf tiles (matched by level and coordinate), their cell types, and per channel the relative
// L2 and the largest difference over the cells INTERIOR in both (tool/air_compare.py's measure)
struct DumpDiff {
    size_t tiles_a = 0, tiles_b = 0, missing = 0, type_differs = 0, identical = 0;
    double rel[air::kDumpChannels] = {}, max_abs[air::kDumpChannels] = {};
};
static DumpDiff CompareDumps(const fs::path& path_a, const fs::path& path_b) {
    const air::Dump a = air::ReadDump(path_a), b = air::ReadDump(path_b);
    assert(a.h0 == b.h0 && a.max_level == b.max_level && !a.tiles.empty());
    using Key = std::tuple<int, int, int, int>;
    std::map<Key, const air::DumpTile*> b_tiles;
    for (const auto& t : b.tiles) b_tiles[Key(t.level, t.coord[0], t.coord[1], t.coord[2])] = &t;
    DumpDiff d;
    d.tiles_a = a.tiles.size(), d.tiles_b = b.tiles.size();
    double num[air::kDumpChannels] = {}, den[air::kDumpChannels] = {};
    for (const auto& ta : a.tiles) {
        const auto it = b_tiles.find(Key(ta.level, ta.coord[0], ta.coord[1], ta.coord[2]));
        if (it == b_tiles.end()) {
            ++d.missing;
            continue;
        }
        const air::DumpTile& tb = *it->second;
        if (std::memcmp(ta.type, tb.type, sizeof ta.type) != 0) ++d.type_differs;
        d.identical += std::memcmp(ta.data, tb.data, sizeof ta.data) == 0;
        for (int c = 0; c < air::kDumpChannels; ++c)
            for (int i = 0; i < air::kDumpCells; ++i) {
                if (!(ta.type[i] & kInterior) || !(tb.type[i] & kInterior)) continue;
                const double x = ta.data[c][i], dx = double(tb.data[c][i]) - x;
                num[c] += dx * dx, den[c] += x * x;
                d.max_abs[c] = std::max(d.max_abs[c], std::abs(dx));
            }
    }
    for (int c = 0; c < air::kDumpChannels; ++c) d.rel[c] = std::sqrt(num[c]) / (std::sqrt(den[c]) + 1e-30);
    return d;
}

// the counts of two runs of one step, all deterministic: faces_replaced_sl among them, which would show a redo whose
// back-march saw other wall bits on the chain grids
static bool SameCounts(const air::StepInfo& a, const air::StepInfo& b) {
    const bool same = a.n_leaf_cells == b.n_leaf_cells && a.n_particles == b.n_particles && a.n_band_tiles == b.n_band_tiles && a.n_walls == b.n_walls &&
                      a.n_components == b.n_components && a.n_pockets == b.n_pockets && a.n_solid_faces == b.n_solid_faces &&
                      a.particles_removed_at_walls == b.particles_removed_at_walls && a.faces_replaced_sl == b.faces_replaced_sl &&
                      a.scatter_skips == b.scatter_skips;
    if (!same)
        std::fflush(stdout), std::fprintf(stderr, "counts: leaf cells %d %d, particles %lld %lld, removed %lld %lld, replaced %lld %lld, skips %lld %lld\n",
                                          a.n_leaf_cells, b.n_leaf_cells, a.n_particles, b.n_particles, a.particles_removed_at_walls,
                                          b.particles_removed_at_walls, a.faces_replaced_sl, b.faces_replaced_sl, a.scatter_skips, b.scatter_skips);
    return same;
}

// the particles that entered a step from before it (seeded before t) and are alive after it, which the snapshot's restore put
// back for a second run of the step
static long long SeededBefore(const Particles& p, double t) {
    return (long long)std::count_if(p.times.begin(), p.times.end(), [t](double s) { return s < t; });
}

// two runs of one step, each with the particles after it and its dump: the same walls, warm start J0, particles (bit for
// bit), counts, leaf tiles and cell types, and u, v and w within kFieldTolerance (air_compare.py's measure). Returns the
// dumps' comparison
static DumpDiff CompareRuns(const char* what, const StepRecord& a, const StepRecord& b, const Particles& pa, const Particles& pb, const fs::path& dump_a,
                            const fs::path& dump_b) {
    assert(SameWalls(a.walls, b.walls));
    assert(SameBits(a.J0, b.J0));
    const bool particles = SameParticles(pa, pb);
    if (!particles) std::fflush(stdout), std::fprintf(stderr, "%s: the particles after the redo differ from the first run's\n", what);
    assert(particles);
    assert(SameCounts(a.begin, b.begin));
    const DumpDiff diff = CompareDumps(dump_a, dump_b);
    const bool within = diff.rel[0] <= kFieldTolerance && diff.rel[1] <= kFieldTolerance && diff.rel[2] <= kFieldTolerance;
    if (diff.tiles_a != diff.tiles_b || diff.missing || diff.type_differs || !within) {
        std::fflush(stdout);
        std::fprintf(stderr, "%s: the dumps: %zu and %zu leaf tiles, %zu missing, %zu with other cell types\n", what, diff.tiles_a, diff.tiles_b, diff.missing,
                     diff.type_differs);
        for (int c = 0; c < air::kDumpChannels; ++c) std::fprintf(stderr, "  channel %d: relative L2 %.3e, max |difference| %.3e\n", c, diff.rel[c], diff.max_abs[c]);
    }
    assert(diff.tiles_a == diff.tiles_b && diff.missing == 0 && diff.type_differs == 0);
    assert(within);
    return diff;
}

// ------------------------------------------------------------------------------------------------------------ misuse

static int g_misuse = 0;   // the misuses checked

// f must throw std::logic_error whose message holds every part
template <class F> static void ExpectLogicError(const char* what, std::initializer_list<const char*> parts, F&& f) {
    ++g_misuse;
    try {
        f();
    } catch (const std::logic_error& e) {
        bool ok = true;
        for (const char* p : parts) ok = ok && Contains(e.what(), p);
        if (!ok) std::fflush(stdout), std::fprintf(stderr, "(c) %s: the message: %s\n", what, e.what());
        assert(ok);
        return;
    }
    std::fflush(stdout), std::fprintf(stderr, "(c) %s: no std::logic_error\n", what);
    assert(false);
}

// (c) on a scene without a sheet (fine_level 4): the order checks of begin_step(t, h) and commit(), and a snapshot, a discard
// and the redo
static void TestWithoutSheet() {
    air::AirSolver solver(Scene(false, 4, "no_sheet"));
    ExpectLogicError("commit() without begin_step", {"AirSolver::commit", "without begin_step"}, [&] { solver.commit(); });
    ExpectLogicError("restore() without a snapshot", {"AirSolver::restore", "restore without snapshot"}, [&] { solver.restore(); });
    ExpectLogicError("snapshot() before the ring is full", {"AirSolver::snapshot", "step 1", "1 of its 7 grids"}, [&] { solver.snapshot(); });
    double t = 0;
    solver.begin_step(t, kStep);
    ExpectLogicError("begin_step during a step", {"AirSolver::begin_step", "step 1 is in progress"}, [&] { solver.begin_step(t, kStep); });
    ExpectLogicError("snapshot() during a step", {"AirSolver::snapshot", "step 1 is in progress"}, [&] { solver.snapshot(); });
    assert(solver.commit().solve.converged == 1);
    ExpectLogicError("a second commit()", {"AirSolver::commit", "step 1 is committed already", "second commit"}, [&] { solver.commit(); });
    ExpectLogicError("discard() after the commit", {"AirSolver::discard", "step 1 is committed already"}, [&] { solver.discard(); });
    t += kStep;
    for (int n = 2; n <= kRing; ++n, t += kStep) {
        solver.begin_step(t, kStep);
        assert(solver.commit().solve.converged == 1);
    }
    assert(solver.ring_size() == kRing);
    // a snapshot before step 8, step 8 discarded after its begin_step, step 8 again
    const Particles before = ReadParticles(solver);
    const std::vector<const void*> ring = air::RingGrids(solver);
    solver.snapshot();
    solver.begin_step(t, kStep);
    solver.discard();
    assert(air::RingGrids(solver) == ring && SameParticles(ReadParticles(solver), before));
    ExpectLogicError("commit() after the discard", {"AirSolver::commit", "without begin_step"}, [&] { solver.commit(); });
    const air::StepInfo redo = solver.begin_step(t, kStep);
    assert(redo.restore_ms > 0 && redo.snapshot_ms == 0);
    assert(solver.commit().solve.converged == 1);
    t += kStep;
    solver.begin_step(t, kStep);
    assert(solver.commit().solve.converged == 1);
    ExpectLogicError("restore() two steps after the snapshot", {"AirSolver::restore", "goes back one step"}, [&] { solver.restore(); });
    t += kStep;
    // a begin_step that throws after the adaptation (the tile-hash load check at a test-only capacity of 4 entries at
    // fine_level) leaves a failed step: commit() and begin_step throw until discard() takes the run back to the snapshot
    const std::vector<const void*> ring_failure = air::RingGrids(solver);
    solver.snapshot();
    air::SetTileHashCapacity(solver, 4, 4);
    bool threw = false;
    try {
        solver.begin_step(t, kStep);
    } catch (const std::runtime_error& e) {
        threw = Contains(e.what(), "tile hash");
    }
    assert(threw && air::RingGrids(solver) != ring_failure);
    air::SetTileHashCapacity(solver, 4, 0);
    ExpectLogicError("commit() after a failed begin_step", {"AirSolver::commit", "failed in begin_step"}, [&] { solver.commit(); });
    ExpectLogicError("begin_step after a failed begin_step", {"AirSolver::begin_step", "failed in begin_step"}, [&] { solver.begin_step(t, kStep); });
    solver.discard();
    assert(air::RingGrids(solver) == ring_failure);
    solver.begin_step(t, kStep);   // the run goes on
    assert(solver.commit().solve.converged == 1 && solver.ring_size() == kRing);
}

// ------------------------------------------------------------------------------------------------------------ main

int main() {
    fs::remove_all(kOut);
    fs::create_directories(kOut);
    TestWithoutSheet();

    air::AirSolver solver(Scene(true, 5, "plate"));
    const double h = kStep;
    // (c) on the new solver
    ExpectLogicError("restore() without a snapshot", {"AirSolver::restore", "restore without snapshot"}, [&] { solver.restore(); });
    ExpectLogicError("discard() without begin_step", {"AirSolver::discard", "without begin_step"}, [&] { solver.discard(); });
    ExpectLogicError("commit without begin_step", {"AirSolver::commit", "without begin_step"}, [&] { solver.commit(nullptr, nullptr); });
    ExpectLogicError("robin_solve without begin_step", {"AirSolver::robin_solve", "without begin_step"},
                     [&] { solver.robin_solve(nullptr, nullptr, nullptr, nullptr, nullptr); });
    ExpectLogicError("snapshot() before step 1", {"AirSolver::snapshot", "before step 1", "1 of its 7 grids"}, [&] { solver.snapshot(); });

    // steps 1 to 9, with misuses on the way
    double t = 0;
    for (int n = 1; n < kSnapshotStep; ++n, t += h) {
        if (n == 6) ExpectLogicError("snapshot() before step 6", {"AirSolver::snapshot", "before step 6", "6 of its 7 grids"}, [&] { solver.snapshot(); });
        if (n == 3) {   // begin_step and snapshot() during a step, a second commit, robin_solve after the commit
            Begin(solver, t, h);
            ExpectLogicError("begin_step during a step", {"AirSolver::begin_prescribed", "step 3 is in progress"}, [&] { solver.begin_prescribed(t, h); });
            ExpectLogicError("snapshot() during a step", {"AirSolver::snapshot", "step 3 is in progress"}, [&] { solver.snapshot(); });
            assert(Commit(solver).solve.converged == 1);
            ExpectLogicError("a second commit", {"AirSolver::commit", "step 3 is committed already", "second commit"}, [&] { Commit(solver); });
            ExpectLogicError("robin_solve after the commit", {"AirSolver::robin_solve", "step 3 is committed already"},
                             [&] { solver.robin_solve(nullptr, nullptr, nullptr, nullptr, nullptr); });
        } else {
            Step(solver, t, h);
        }
        assert(solver.ring_size() == std::min(n + 1, kRing));
    }

    // (a) the snapshot before step 10, step 10, restore, step 10 again
    const double t10 = t;
    int query0 = -1;
    const std::vector<const void*> ring0 = air::RingGrids(solver, &query0);
    assert(int(ring0.size()) == kRing && query0 >= 1);
    const Particles particles0 = ReadParticles(solver);
    const GridRecord grid0 = ReadGrid(solver);   // (d): the grid of step 9, the next step's previous grid
    const air::WallList walls9_list = solver.walls();   // (d): step 9's walls, whose slots that grid's side table holds
    const std::vector<air::Wall> walls9(walls9_list.host_walls, walls9_list.host_walls + walls9_list.n);
    assert(SameSlots(solver, walls9, "before step 10"));
    const void* table9 = air::SideTableIdentity(solver);   // (d): step 9's side table, which every step 10 builds beside
    float max_xc = 0, max_pc = 0;
    for (float x : grid0.channel[0]) max_xc = std::max(max_xc, std::abs(x));
    for (float p : grid0.channel[1]) max_pc = std::max(max_pc, std::abs(p));
    assert(max_xc > 0 && max_pc > 0);   // channels 4 and 5 hold the committed x and the pressure impulse of step 9
    solver.snapshot();

    const StepRecord first = Step(solver, t10, h);
    assert(first.begin.snapshot_ms > 0 && first.begin.restore_ms == 0 && !first.walls.empty());
    assert(air::SideTableIdentity(solver) != table9);
    {   // the step's rotation: the spare (grid 0) became the new grid
        const std::vector<const void*> ring1 = air::RingGrids(solver);
        for (int i = 0; i < kRing; ++i) assert(ring1[i] == ring0[(i + 1) % kRing]);
    }
    const Particles particles1 = ReadParticles(solver);
    const long long reseeded = (long long)std::count(particles1.times.begin(), particles1.times.end(), t10);
    assert(reseeded > 0);   // step 10 drew new particles from the RNG
    solver.dump((kOut / "step10_first.airdump").string());
    const air::ParticleStorage storage1 = air::ParticleStorageOf(solver);

    solver.restore();
    int query2 = -1;
    assert(air::RingGrids(solver, &query2) == ring0 && query2 == query0 && solver.ring_size() == kRing);
    const air::ParticleStorage storage2 = air::ParticleStorageOf(solver);
    assert(storage2.size == (long long)particles0.times.size() && storage2.capacity == storage1.capacity && storage2.data == storage1.data);
    const bool particles_restored = SameParticles(ReadParticles(solver), particles0);
    assert(particles_restored);
    assert(solver.walls().n == 0 && solver.components(nullptr, 0) == 0);
    assert(SameGrid(ReadGrid(solver), grid0, "after the restore"));   // (d)
    assert(SameSlots(solver, walls9, "after the restore") && air::SideTableIdentity(solver) == table9);

    const StepRecord second = Step(solver, t10, h);
    assert(second.begin.restore_ms > 0 && second.begin.snapshot_ms == 0);
    assert(first.no_predecessor == 0 && second.no_predecessor == 0);   // the trace of step 10 (phase 4) found every wall's predecessor
    assert(air::SideTableIdentity(solver) != table9);
    assert(MaxAbs(first.J0) > 0);   // the warm start read the committed x of step 9
    solver.dump((kOut / "step10_second.airdump").string());
    const DumpDiff diff = CompareRuns("(a) step 10", first, second, particles1, ReadParticles(solver), kOut / "step10_first.airdump",
                                      kOut / "step10_second.airdump");

    // (b) back before step 10 again, step 10 begun and discarded, step 10 with h/2, and on
    solver.restore();
    assert(air::RingGrids(solver) == ring0 && SameParticles(ReadParticles(solver), particles0));
    assert(SameGrid(ReadGrid(solver), grid0, "after the second restore"));   // (d)
    assert(SameSlots(solver, walls9, "after the second restore") && air::SideTableIdentity(solver) == table9);
    const StepRecord dropped = Begin(solver, t10, h);   // a third run of step 10's first half, as the first
    assert(air::SideTableIdentity(solver) != table9);
    assert(SameWalls(dropped.walls, first.walls) && SameBits(dropped.J0, first.J0) && dropped.no_predecessor == 0);
    solver.discard();
    assert(solver.walls().n == 0 && solver.components(nullptr, 0) == 0 && air::RingGrids(solver) == ring0);
    assert(SameParticles(ReadParticles(solver), particles0));
    assert(SameGrid(ReadGrid(solver), grid0, "after the discard"));   // (d)
    assert(SameSlots(solver, walls9, "after the discard") && air::SideTableIdentity(solver) == table9);
    ExpectLogicError("discard() after the discard", {"AirSolver::discard", "without begin_step"}, [&] { solver.discard(); });
    const StepRecord half = Step(solver, t10, h / 2);
    assert(half.begin.restore_ms > 0 && half.begin.n_walls > 0 && half.commit.dt_cfl > 0);
    assert(MaxAbs(half.J0) > 0);   // the discard kept the warm start: the committed x of step 9 is still there and found
    t = t10 + h / 2;
    // step 11 (time_step_counter 10: flow-map phase 0, which makes the newest grid the NFM query grid) twice around a
    // snapshot. The particles of step 10 (seeded at t10, h/2 old) are alive in it, so the redo starts from restored positions
    // and start times (phase 0 resets every impulse and matT from the grid); the restore puts the query grid back
    int query3 = -1, query4 = -1, query5 = -1;
    const std::vector<const void*> ring3 = air::RingGrids(solver, &query3);
    solver.snapshot();
    const StepRecord step11a = Step(solver, t, h);
    air::RingGrids(solver, &query4);
    assert(query4 == kRing - 2 && query3 != kRing - 1);   // the step's previous grid, which a restore rotates to kRing - 1
    const Particles particles11 = ReadParticles(solver);
    solver.dump((kOut / "step11_first.airdump").string());
    solver.restore();
    assert(air::RingGrids(solver, &query5) == ring3 && query5 == query3);
    const StepRecord step11b = Step(solver, t, h);
    solver.dump((kOut / "step11_second.airdump").string());
    const DumpDiff diff11 = CompareRuns("(b) step 11", step11a, step11b, particles11, ReadParticles(solver), kOut / "step11_first.airdump",
                                        kOut / "step11_second.airdump");
    const long long kept11 = SeededBefore(particles11, t);
    assert(kept11 > 0);
    t += h;
    // step 12 (phase 1) twice around a snapshot: its particles, still those of step 10, carry the impulse and the matT of
    // step 11, which the redo's advection and P2G read
    solver.snapshot();
    const StepRecord step12a = Step(solver, t, h);
    const Particles particles12 = ReadParticles(solver);
    solver.dump((kOut / "step12_first.airdump").string());
    solver.restore();
    const StepRecord step12b = Step(solver, t, h);
    solver.dump((kOut / "step12_second.airdump").string());
    const DumpDiff diff12 = CompareRuns("(b) step 12", step12a, step12b, particles12, ReadParticles(solver), kOut / "step12_first.airdump",
                                        kOut / "step12_second.airdump");
    const long long kept12 = SeededBefore(particles12, t);
    assert(kept12 > 0);
    t += h;
    Step(solver, t, h);   // step 13, the second step since the restore
    t += h;
    ExpectLogicError("restore() two steps after the restore", {"AirSolver::restore", "goes back one step"}, [&] { solver.restore(); });
    Step(solver, t, h);   // the run goes on
    t += h;
    assert(solver.ring_size() == kRing);

    // a begin_step that throws midway: the tile-hash load check at a test-only capacity of 4 entries at fine_level throws
    // before the adaptation's first pass, after the ring's rotation and the particles' advection. The step is failed: the
    // step calls and snapshot() throw (a snapshot of the half-changed state would replace the good one), until restore()
    // goes back to the snapshot taken before it; then a fresh begin_step runs
    const Particles before_failure = ReadParticles(solver);
    const std::vector<const void*> ring_failure = air::RingGrids(solver);
    solver.snapshot();
    air::SetTileHashCapacity(solver, 5, 4);
    bool threw = false;
    try {
        solver.begin_prescribed(t, h);
    } catch (const std::runtime_error& e) {
        threw = Contains(e.what(), "tile hash");
    }
    assert(threw && air::RingGrids(solver) != ring_failure);                  // the ring had rotated
    assert(!SameParticles(ReadParticles(solver), before_failure));           // and the particles moved
    air::SetTileHashCapacity(solver, 5, 0);
    ExpectLogicError("snapshot() after a failed begin_step", {"AirSolver::snapshot", "failed in begin_step", "discard() or restore() first"},
                     [&] { solver.snapshot(); });
    ExpectLogicError("begin_prescribed after a failed begin_step", {"AirSolver::begin_prescribed", "failed in begin_step"},
                     [&] { solver.begin_prescribed(t, h); });
    ExpectLogicError("begin_step after a failed begin_step", {"AirSolver::begin_step", "failed in begin_step"},
                     [&] { solver.begin_step(t, h, nullptr, nullptr, nullptr); });
    ExpectLogicError("commit after a failed begin_step", {"AirSolver::commit", "failed in begin_step"}, [&] { solver.commit(nullptr, nullptr); });
    ExpectLogicError("robin_solve after a failed begin_step", {"AirSolver::robin_solve", "failed in begin_step"},
                     [&] { solver.robin_solve(nullptr, nullptr, nullptr, nullptr, nullptr); });
    ExpectLogicError("warm_start_J after a failed begin_step", {"AirSolver::warm_start_J", "failed in begin_step"}, [&] { solver.warm_start_J(nullptr); });
    ExpectLogicError("walls() after a failed begin_step", {"AirSolver::walls", "failed in begin_step"}, [&] { solver.walls(); });
    ExpectLogicError("components() after a failed begin_step", {"AirSolver::components", "failed in begin_step"},
                     [&] { solver.components(nullptr, 0); });
    ExpectLogicError("initial_dt_cfl() after a failed begin_step", {"AirSolver::initial_dt_cfl", "failed in begin_step"},
                     [&] { solver.initial_dt_cfl(); });
    solver.restore();
    assert(air::RingGrids(solver) == ring_failure && SameParticles(ReadParticles(solver), before_failure));
    Step(solver, t, h);   // a fresh begin_step
    t += h;

    // the costs with the pinned buffer in place (the first snapshot above allocated it): five snapshots, then five restores of
    // the last one with no step between (no rotation), which the next begin_step reports summed
    const long long timed_particles = air::ParticleStorageOf(solver).size;
    for (int k = 0; k < 5; ++k) solver.snapshot();
    for (int k = 0; k < 5; ++k) solver.restore();
    const StepRecord timed = Step(solver, t, h);
    assert(timed.begin.snapshot_ms > 0 && timed.begin.restore_ms > 0);

    std::printf("test_air_snapshot: OK (%lld particles of 68 B: snapshot %.3f ms (the first, with the pinned buffer's allocation), restore after the "
                "step %.3f ms; %lld particles: snapshot %.3f ms, restore %.3f ms, the means of five; step 10 redone: %zu walls, the warm start and the "
                "particles (%lld of %zu reseeded in it) bit for bit, %zu leaf tiles of which %zu bit-identical, relative L2 u %.1e v %.1e w %.1e; "
                "steps 11 and 12 redone with %lld and %lld particles from before them: the same bit for bit, relative L2 u %.1e and %.1e (bound %.0e); "
                "step 10 at h/2 committed; %d misuses threw; the previous grid's %zu leaf cells bit for bit, max |x_c| %.3e)\n",
                (long long)particles0.times.size(), first.begin.snapshot_ms, second.begin.restore_ms, timed_particles, timed.begin.snapshot_ms / 5,
                timed.begin.restore_ms / 5, first.walls.size(), reseeded, particles1.times.size(), diff.tiles_a, diff.identical, diff.rel[0], diff.rel[1],
                diff.rel[2], kept11, kept12, diff11.rel[0], diff12.rel[0], kFieldTolerance, g_misuse, grid0.cells.size(), double(max_xc));
    return 0;
}
