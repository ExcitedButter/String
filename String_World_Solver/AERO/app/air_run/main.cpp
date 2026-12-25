// Headless runner for the air solver: air_run <scene.json>
// Cirrus's src/main.cpp without the VTK include, with exit codes and its diagnostics on stderr
// (src/air/README.md, "Run a scene"; src/cirrus/IMPORT.md).
// A box scene with sheets or solids runs through air::AirSolver (src/air/air_solver.h): step_prescribed, driven by the Driver's
// own frame and step loop (DriverFunc::Advance, src/cirrus/common/Driver.cpp) through the Simulator below, with the added-mass
// probe every probe_stride steps, a ledger row per step when the scene's ledger is true (ledger.csv; with sheets also a row of
// J_per_step.csv, the step's pressure impulse on the sheet, S2 section 7 test 11, CM section 7.7) and a dump every dump_stride frames in the
// scene's dump_format (S2 sections 3.2, 4.8, 4.10, 4.12). Every other scene (SMOKESPHERE, a box scene without sheets or solids)
// runs through Run_FluidEuler, the Driver stepping FluidEuler::Advance, as before. Either way a box scene's driver and scene keys
// are checked first (air::CheckKnownKeys, S2 section 4.12: an unknown one is an error, which Cirrus would ignore).
#include "Common.h"
#include "Driver.h"
#include "FluidEulerInitializer.h"
#include "air_solver.h"
#include "sheets.h"
#include <cmath>
#include <cstdio>
#include <exception>
#include <fmt/core.h>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

// the scene is a box scene with sheets or solids: air::AirSolver steps it (FluidEuler::init refuses it for the Driver)
bool SteppedByAirSolver(const json& j) {
    if (!j.contains("scene") || !j.at("scene").is_object()) return false;
    const json& s = j.at("scene");
    if (!s.contains("test") || s.at("test") != "box" || !s.contains("box") || !s.at("box").is_object()) return false;
    const json& b = s.at("box");
    return b.contains("sheets") || b.contains("solids");
}

// the impulse the air gave the sheet in the step just committed (S2 section 7 test 11, V2): sum_f J_c,f n_t(f) over the step's
// walls, J_c,f the commit's J of wall f, the step's pressure impulse (AirSolver::last_commit_J; CM section 7.7, S2 section 4.3's sign:
// the air's impulse on the sheet along the normal of the wall's triangle) and n_t(f) the unit normal of its triangle at the step's
// start time t, (B - A) x (C - A) normalised in double from
// the scene's sheets (the triangle the wall build took at x^n; tau_f = n_t(f) . e_axis); and sum_f |J_c,f|, the ledger's J_norm
// (the same sum in the walls' order). One CSV line of J_per_step.csv: step, t, h, Jx, Jy, Jz, J_norm, n_walls
std::string ImpulseLine(air::AirSolver& solver, const air::SheetSet& sheets) {
    const air::WallList walls = solver.walls();
    const std::vector<double>& J = solver.last_commit_J();
    if (int(J.size()) != walls.n)
        throw std::logic_error(fmt::format("air_run: the committed J has {} values for {} walls", J.size(), walls.n));
    const air::LedgerRow& row = solver.ledger_values();   // the step just committed: its number, t and h
    const std::vector<double> x = sheets.positions(row.t);
    double sum[3] = {0, 0, 0}, norm = 0;
    for (int f = 0; f < walls.n; ++f) {
        const int* v = &sheets.tris[3 * walls.host_walls[f].triangle];
        const double* A = &x[3 * v[0]];
        const double* B = &x[3 * v[1]];
        const double* C = &x[3 * v[2]];
        const double e1[3] = {B[0] - A[0], B[1] - A[1], B[2] - A[2]}, e2[3] = {C[0] - A[0], C[1] - A[1], C[2] - A[2]};
        const double n[3] = {e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0]};
        const double len = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);   // > 0: the upload refuses a triangle of no area
        for (int a = 0; a < 3; ++a) sum[a] += J[f] * n[a] / len;
        norm += std::abs(J[f]);
    }
    char buf[256];
    std::snprintf(buf, sizeof buf, "%d,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%d\n", row.step, row.t, row.h, sum[0], sum[1], sum[2], norm, walls.n);
    return buf;
}

// air::AirSolver as Cirrus's Simulator, so that the Driver's loop steps it: the frame and step rule (a step of the CFL step size,
// the last two of a frame shortened to land on its end), the frame logs and the per-step timing lines are the Driver's
class AirSolverSimulator : public Simulator {
public:
    // impulses: J_per_step.csv, written when the ledger is (sheets: the scene's sheets, nullptr without)
    AirSolverSimulator(air::AirSolver& solver, const fs::path& ledger, const fs::path& impulses, std::unique_ptr<air::SheetSet> sheets)
        : mSolver(solver), mSettings(solver.run_settings()), mLedger(ledger), mImpulses(impulses), mSheets(std::move(sheets)) {}

    // the CFL step size of the newest grid with the scene's cfl, the number the Driver passes
    double CFL_Time(const double /*cfl*/) override { return mSolver.initial_dt_cfl(); }

    // one step: step_prescribed at the Driver's time and step size, with the probe on every probe_stride-th step from the first
    // (S2 section 4.8), then the ledger's row
    void Advance(DriverMetaData& meta) override {
        mSolver.set_frame(meta.current_frame);   // the frame of the step's log lines
        const bool probe = mSettings.probe_stride > 0 && mStep % mSettings.probe_stride == 0;
        air::ProbeInfo p;
        mSolver.step_prescribed(meta.current_time, meta.dt, probe ? &p : nullptr);
        ++mStep;
        if (p.probed)
            Info("probe at step {}: tr M_a {:.6e} kg (M_xx {:.6e}, M_yy {:.6e}, M_zz {:.6e}), sum of m_a {:.6e} kg, {}/{}/{} PCG iterations", mStep, p.trace,
                 p.M[0], p.M[1], p.M[2], p.m_a_sum, p.solve[0].iters, p.solve[1].iters, p.solve[2].iters);
        if (mSettings.ledger) mSolver.ledger_row(mLedger.string());
        if (mSettings.ledger && mSheets) {   // the step's impulse on the sheet (V2), a line per step as the ledger's row
            std::ofstream out(mImpulses, std::ios::binary | std::ios::app);
            if (!out) throw std::runtime_error("air_run: cannot open " + mImpulses.string());
            if (mStep == 1) out << "step,t,h,Jx,Jy,Jz,J_norm,n_walls\n";
            out << ImpulseLine(mSolver, *mSheets);
            out.close();
            if (!out) throw std::runtime_error("air_run: write failed " + mImpulses.string());
        }
    }

    // the frame's dump (every dump_stride frames; a dump that cannot be written is reported and the run goes on, as the Driver's
    // runs do) and logs/simulator_stat_NNNN.txt
    void Output(DriverMetaData& meta) override {
        if (mSettings.dump_stride > 0 && meta.current_frame % mSettings.dump_stride == 0) {
            const fs::path path = meta.base_path / fmt::format("fluid{:04d}.airdump", meta.current_frame);
            try {
                mSolver.dump(path.string());
            } catch (const std::exception& e) {
                fmt::print(stderr, "air::WriteDump failed: {}\n", e.what());
            }
        }
        mSolver.set_frame(meta.current_frame);
        mSolver.write_frame_stats();
        mSolver.flush_ledger();   // S7 A14: the ledger's buffered rows out every frame (the solver's destruction flushes the rest)
    }

private:
    air::AirSolver& mSolver;
    air::RunSettings mSettings;
    fs::path mLedger, mImpulses;
    std::unique_ptr<air::SheetSet> mSheets;   // the scene's sheets (J_per_step.csv's normals), nullptr without
    long long mStep = 0;
};

// the AirSolver path: the solver built from the scene, config.json written as the Driver writes it (the scene with the defaults
// filled in), a new ledger.csv and, for a scene with sheets, a new J_per_step.csv, then the Driver's loop
void RunAirSolver(const json& j) {
    air::AirSolver solver(j);
    json config = solver.config();
    DriverMetaData meta;
    meta.Init(config.at("driver"));
    fs::create_directories(meta.base_path);
    {
        std::ofstream out(meta.base_path / "config.json");
        out << config.dump(4);
    }
    const fs::path ledger = meta.base_path / "ledger.csv", impulses = meta.base_path / "J_per_step.csv";
    fs::remove(ledger);   // a run's ledger starts with its first step
    fs::remove(impulses);
    const json& box = config.at("scene").at("box");
    std::unique_ptr<air::SheetSet> sheets;
    if (box.contains("sheets")) sheets = std::make_unique<air::SheetSet>(air::LoadSheets(box.at("sheets")));
    AirSolverSimulator simulator(solver, ledger, impulses, std::move(sheets));
    DriverFunc::Advance(simulator, meta);
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 2) {   // upstream runs a built-in default scene when no file is given
        fmt::print(stderr, "usage: air_run <scene.json>\n");
        return 2;
    }
    try {
        fmt::print("Read json file {}\n", argv[1]);
        std::ifstream json_input(argv[1]);
        if (!json_input) { fmt::print(stderr, "cannot open {}\n", argv[1]); return 2; }
        json j;
        json_input >> j;
        std::string simulator = Json::Value(j, "simulator", std::string("euler"));
        if (simulator != "euler") { fmt::print(stderr, "unknown simulator {}\n", simulator); return 2; }
        air::CheckKnownKeys(j);   // a box scene's driver and scene keys (S2 section 4.12; AirSolver's constructor checks them too)
        if (SteppedByAirSolver(j)) RunAirSolver(j);
        else Run_FluidEuler(j);
    } catch (const nlohmann::json::exception& e) {
        fmt::print(stderr, "json exception {}\n", e.what());
        return 1;
    } catch (const std::string& msg) {     // Cirrus's Error() throws a std::string
        fmt::print(stderr, "{}", msg);
        return 1;
    } catch (const std::exception& e) {    // std::invalid_argument (an unknown key), std::runtime_error from file I/O or air::AirSolver, ...
        fmt::print(stderr, "error: {}\n", e.what());
        return 1;
    }
    return 0;
}
