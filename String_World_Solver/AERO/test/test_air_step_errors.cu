// S7 A2, A12, A14 (the plan's Task 5): (a) a wall without its bit, made by clearing the bit after begin_step: robin_solve no longer
// throws at the datum write; the step's commit does, with today's message (robin.cu:588); (b) an injected error of each other kind
// (a wall's lower cell not a leaf, the probe's right-hand side, the gauge, a ghost neighbour whose parent is not a leaf, 2:1 balance)
// reported by the commit with the message the synchronous check gave; (c) the ledger written through LedgerWriter (buffered, flushed
// once) byte for byte AppendLedgerRow's (opened and closed per row), and (c') its file between two flushes whole lines only (S7 Task
// 17's fix round: the header and the flushed rows, nothing of the rows appended since); (d) the commit's max_speed and dt_cfl equal the synchronous
// VelocityLinfSync and CFL_Time of the same u^{n+1}, bit for bit; (e) a step whose record carries an error and that is then discarded
// (the ring full after 6 steps of the plate, a snapshot, the datum error of (a)) reports the error at the discard with its full message,
// the wall's (tile, cell, axis) read before the discard drops the walls (Task 5's re-review N1, Task 6's review M-3), once: a restore
// after it throws nothing and the run goes on.
#undef NDEBUG
#include "Common.h"
#include "air_ledger.h"
#include "air_solver.h"
#include "air_step_record.h"
#include "air_test_hooks.h"
#include <cassert>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

json plate_scene() {   // V2's impulsive plate: the 10 x 10 cm interface plate moving at 0.2 m/s in an open 1 m box, fine_level 5
    std::ifstream in(std::string(CS_TEST_CONFIG_DIR) + "air/v2_plate_impulsive_l5.json");
    json s = json::parse(in, nullptr, true, true);
    s["scene"]["box"]["ledger"] = false;
    // the scene names its mesh relative to the repository root, which ctest's working directory is not (the other tests do the same)
    s["scene"]["box"]["sheets"][0]["mesh"] = std::string(CS_TEST_ASSET_DIR) + "air/plate_10x10.obj";
    return s;
}

std::string commit_error(air::AirSolver& solver) {
    std::vector<double> w(solver.walls().n, 0.0);
    try {
        (void)solver.commit(w.data(), nullptr);
    } catch (const std::exception& e) {
        return e.what();
    }
    return "";
}

}  // namespace

int main() {
    // (a) the real path: a wall's bit cleared
    {
        air::AirSolver solver(plate_scene());
        (void)solver.begin_prescribed(0.0, 1e-3);
        const int n = solver.walls().n;
        assert(n > 10);
        air::ClearWallBit(solver, 7);
        std::vector<double> sig(n, 0.1), beta(n, 1e-3), J(n), nu(n);
        solver.robin_solve(sig.data(), beta.data(), J.data(), nu.data(), nullptr);   // no throw here any more (A2)
        const std::string e = commit_error(solver);
        std::printf("(a) %s\n", e.c_str());
        assert(e.find("air robin: the datum write: wall 7 (tile ") != std::string::npos);
        assert(e.find("has no wall bit or no block on the grid") != std::string::npos);
    }
    // (b) the other kinds, injected into the step's record
    const struct { int kind; const char* text; } kinds[] = {
        {air::kErrSidesNotLeaf, "its lower cell is not a leaf cell of level"},
        {air::kErrProbeRhs, "the probe's right-hand side: wall 3: its lower cell is not a leaf cell of level"},
        {air::kErrGaugeNotLeaf, "the walls' gauge: wall 3: its lower cell is not a leaf cell of level"},
        {air::kErrLinkGhostParent, "a ghost neighbour whose parent is not a leaf"},
        {air::kErrLinkFineChild, "2:1 balance"}};
    for (const auto& k : kinds) {
        air::AirSolver solver(plate_scene());
        (void)solver.begin_prescribed(0.0, 1e-3);
        air::InjectStepError(solver, k.kind, k.kind >= air::kErrLinkGhostParent ? 0 : 3);
        const std::string e = commit_error(solver);
        std::printf("(b) kind %d: %s\n", k.kind, e.c_str());
        assert(e.find(k.text) != std::string::npos);
    }
    // (c) the ledger file, buffered
    {
        air::LedgerHeader h;
        h.fine_level = 5;
        h.dx_band = 3.90625e-3;
        const std::string a = std::string(CS_TEST_OUTPUT_DIR) + "s7_ledger_a.csv", b = std::string(CS_TEST_OUTPUT_DIR) + "s7_ledger_b.csv";
        std::remove(a.c_str());
        std::remove(b.c_str());
        air::LedgerWriter w;
        for (int s = 1; s <= 5; ++s) {
            air::LedgerRow r;
            r.step = s;
            r.t = 1e-3 * s;
            r.max_speed = 0.1 * s;
            r.n_particles = 1000 + s;
            air::AppendLedgerRow(a, h, r);
            w.append(b, h, r);
        }
        w.flush();
        std::ifstream fa(a, std::ios::binary), fb(b, std::ios::binary);
        const std::string sa((std::istreambuf_iterator<char>(fa)), {}), sb((std::istreambuf_iterator<char>(fb)), {});
        assert(!sa.empty() && sa == sb);
    }
    // (c') S7 Task 17's fix round (its review's I-1): the writer's file holds whole lines only. 3 rows appended and flushed, 40 more
    // appended (past an ofstream's buffer: before the fix part of them, and half a line, reached the file between two flushes), then
    // the "crash": the file read while those rows are still the writer's (a killed process never runs the destructor) is the header
    // and the 3 rows, byte for byte AppendLedgerRow's 3; the flush after it gives the 43, byte for byte AppendLedgerRow's 43
    {
        air::LedgerHeader h;
        h.fine_level = 5;
        h.dx_band = 3.90625e-3;
        const std::string a = std::string(CS_TEST_OUTPUT_DIR) + "s7_ledger_crash_a.csv", b = std::string(CS_TEST_OUTPUT_DIR) + "s7_ledger_crash_b.csv";
        std::remove(a.c_str());
        std::remove(b.c_str());
        auto read = [](const std::string& p) {
            std::ifstream f(p, std::ios::binary);
            return std::string((std::istreambuf_iterator<char>(f)), {});
        };
        air::LedgerWriter* w = new air::LedgerWriter;   // released below, after the "crash" image is read
        std::string image;
        for (int s = 1; s <= 43; ++s) {
            air::LedgerRow r;
            r.step = s;
            r.t = 1e-3 * s;
            r.max_speed = 0.1 * s + 1.0 / 3.0;
            r.n_particles = 1000 + s;
            air::AppendLedgerRow(a, h, r);
            w->append(b, h, r);
            if (s == 3) {
                w->flush();
                image = read(a);   // AppendLedgerRow's file after 3 rows
            }
        }
        const std::string crash = read(b);
        assert(!crash.empty() && crash == image && crash.back() == '\n');
        w->flush();
        assert(read(b) == read(a));
        std::printf("(c') the crash image: the header and 3 whole rows (%zu bytes) after 40 unflushed rows; the flush: all 43, %zu bytes\n",
                    crash.size(), read(b).size());
        delete w;
    }
    // (d) the commit's maxima from the record
    {
        air::AirSolver solver(plate_scene());
        const auto [info, commit] = solver.step_prescribed(0.0, 1e-3);
        const double reference = air::VelocityLinfNow(solver);
        assert(solver.ledger_values().max_speed == reference);
        assert(commit.dt_cfl == solver.initial_dt_cfl());   // CFL_Time(cfl) of the same u^{n+1}: the same expression
    }
    // (e) the error of a discarded step
    {
        air::AirSolver solver(plate_scene());
        const double h = 1e-3;
        for (int k = 0; k < 6; ++k) (void)solver.step_prescribed(k * h, h);   // flowmap_stride 5: the ring full after 6 steps
        solver.snapshot();
        (void)solver.begin_prescribed(6 * h, h);
        const int n = solver.walls().n;
        assert(n > 10);
        air::ClearWallBit(solver, 7);
        std::vector<double> sig(n, 0.1), beta(n, 1e-3);
        solver.robin_solve(sig.data(), beta.data(), nullptr, nullptr, nullptr);   // the datum error into the record, no throw
        std::string e;
        try {
            solver.discard();
        } catch (const std::logic_error& x) {
            e = x.what();
        }
        std::printf("(e) the discard: %s\n", e.c_str());
        assert(e.find("air robin: the datum write: wall 7 (tile ") != std::string::npos && e.find(", cell ") != std::string::npos &&
               e.find(", axis ") != std::string::npos && e.find("has no wall bit or no block on the grid") != std::string::npos);
        solver.restore();   // the error was thrown once: the snapshot again, nothing thrown
        (void)solver.step_prescribed(6 * h, h);   // the run goes on from the snapshot
    }
    std::printf("test_air_step_errors: OK\n");
    return 0;
}
