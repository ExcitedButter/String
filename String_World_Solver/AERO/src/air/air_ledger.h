// The per-step ledger of the air (doc/aero-s2-spec.md section 4.10, P14; CM section 10): one CSV row per committed step of
// air::AirSolver (AirSolver::ledger_row, air_run's loop with the scene key ledger), after comment lines with the run's settings.
// The columns are one table, AIR_LEDGER_COLUMNS below: the struct's fields, the CSV header and the rows are all generated from
// it, so they cannot drift apart. Header-only, standard library only (no Cirrus header).
//
// The columns (SI; ms are wall-clock milliseconds; src/air/README.md has the same list):
//   step, t, h                  the step's number (from 1), its start time and size (s)
//   phase                       the step's flow-map phase, FluidEuler's time_step_counter % flowmap_stride (0: the cycle's
//                               reinitialisation; CM section 7.7)
//   n_leaf_cells, n_particles   the new grid's leaf cells and the particles after the step's advection (StepInfo)
//   n_band_tiles                leaf tiles of fine_level with a triangle list (the sheet's band)
//   n_locked_tiles              leaf tiles whose lock is set (the band's and the solids', every level)
//   n_walls, n_solid_faces      the step's walls, and the faces whose velocity a solid prescribes next to the fluid
//   n_components, n_pockets     the components and those without a DIRICHLET cell (0 without a sheet: no labelling)
//   poisson_iters               PCG iterations summed over the step's Robin solves and its commit (the probe's are probe_iters)
//   poisson_residual            the largest final relative residual |r|/|b| of those solves (1e-6 is the tolerance)
//   commit_iters                the commit's solve alone (the projection that gives u^{n+1})
//   probe                       1 when the step ran the added-mass probe (S2 section 4.8) on its walls, else 0 (and the next three 0)
//   probe_iters                 the probe's three solves' PCG iterations, summed
//   m_a_trace                   sum_f m_a,f, the probe's per-wall added masses after the clamp at 0 (kg; CM section 10's m_a, tr M_a
//                               when no wall's term is negative)
//   m_a_heave                   M_zz = nu^(z)^T A nu^(z), the z probe's own added mass (kg; V2 compares it with the impulsive m_a)
//   leak_sum_m3, leak_max_m3    h |Q_P| per pocket before the commit's correction: the sum and the maximum (CommitInfo)
//   J_norm                      sum_f |J_c,f| over the walls (kg m/s; CM section 10), J_c the step's pressure impulse (CM section 7.7),
//                               0 without walls
//   mom_tan                     CM section 10's tangential staircase mismatch |sum_f J_c,f n_f - sum_f A_f (q(c-) - q(c+)) e_f| with
//                               q the step's pressure impulse (kg m/s), 0 without walls
//   trace_no_predecessor        the step's walls without a predecessor in the gauge's material trace (S2 section 4.3 v0.5: no wall of
//                               the previous grid in the column within a face whose material point lies at x^n within half a cell of
//                               the wall's triangle plane; such a wall takes v0.4's clamp); 0 when the step traces nothing (phase 0)
//   trace_shared_face           the step's cells whose two walls along an axis have one predecessor, a face of the previous grid (a
//                               layer thinner than half a cell, whose two sheets' crossings shared that face; Task 17's fix round 4):
//                               such a cell's trace samples the mean of the previous commit's two one-sided values at that face; one
//                               per cell (a pair of walls); 0 when the step traces nothing (phase 0)
//   max_speed                   the largest |u| on the faces of u^{n+1} (m/s), the speed the next CFL step size uses
//   hash_load_max               the largest tiles / hash entries over the levels after the adaptation (the run stops above 3/4)
//   snapshot_ms, restore_ms     the snapshots' and restores' cost since the previous step (StepInfo)
//   labelling_passes            the component labelling's passes (0 without a sheet)
//   particles_removed_at_walls, faces_replaced_sl, scatter_skips   the advection at walls' counters (StepInfo)
//   reseeding_ms, particle_advection_ms, adaptive_ms, p2g_ms, nfm_ms   Cirrus's phase timers of the step (whole ms); adaptive_ms
//                               includes the wall build, which runs inside the adaptation
//   walls_ms                    the wall build, the walls' upload and their gauge data (part of adaptive_ms and after it)
//   components_ms               the labelling, the component table and the solids' flux per component
//   robin_ms                    the step's Robin solves
//   probe_ms                    the step's probe
//   commit_ms                   the commit (the pocket correction, the solve, the per-cell pressure impulse P with its trace, the
//                               gradient, J_c, x_c, the vorticity)
//   cg_graph                    1 when the step's solves replayed the CG graph (S7 A4)
//   particles_erased_level, particles_erased_outside   the particles erased by a level mismatch and outside the fluid region (S7 A15)
//   nfm_samples, nfm_samples_unresolved, nfm_samples_coarser   the NFM pass's velocity samples, those no level resolved and those
//                               resolved coarser than their face's tile (S7 A15)
//   adapt_passes                the step's refine and coarsen passes (S7 A8; section 4.3)
//   growth_calls                the allocation calls (cudaMalloc, cudaFree, cudaMallocHost, cudaFreeHost) of the air's noted high-water
//                               growths since the previous row (the process's tally, air::Growths(): S7 P1's allocation gate, whose
//                               counting run sets the coupled ledger's api_allocs against it; S7 Task 9, Task 8's review M-4)
#pragma once
#include <cstdio>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

#define AIR_LEDGER_COLUMNS(X)                \
    X(int, step)                             \
    X(double, t)                             \
    X(double, h)                             \
    X(int, phase)                            \
    X(long long, n_leaf_cells)               \
    X(long long, n_particles)                \
    X(int, n_band_tiles)                     \
    X(int, n_locked_tiles)                   \
    X(int, n_walls)                          \
    X(int, n_solid_faces)                    \
    X(int, n_components)                     \
    X(int, n_pockets)                        \
    X(int, poisson_iters)                    \
    X(double, poisson_residual)              \
    X(int, commit_iters)                     \
    X(int, probe)                            \
    X(int, probe_iters)                      \
    X(double, m_a_trace)                     \
    X(double, m_a_heave)                     \
    X(double, leak_sum_m3)                   \
    X(double, leak_max_m3)                   \
    X(double, J_norm)                        \
    X(double, mom_tan)                       \
    X(int, trace_no_predecessor)             \
    X(int, trace_shared_face)                \
    X(double, max_speed)                     \
    X(double, hash_load_max)                 \
    X(double, snapshot_ms)                   \
    X(double, restore_ms)                    \
    X(int, labelling_passes)                 \
    X(long long, particles_removed_at_walls) \
    X(long long, faces_replaced_sl)          \
    X(long long, scatter_skips)              \
    X(double, reseeding_ms)                  \
    X(double, particle_advection_ms)         \
    X(double, adaptive_ms)                   \
    X(double, p2g_ms)                        \
    X(double, nfm_ms)                        \
    X(double, walls_ms)                      \
    X(double, components_ms)                 \
    X(double, robin_ms)                      \
    X(double, probe_ms)                      \
    X(double, commit_ms)                     \
    X(int, cg_graph)                         \
    X(long long, particles_erased_level)     \
    X(long long, particles_erased_outside)   \
    X(long long, nfm_samples)                \
    X(long long, nfm_samples_unresolved)     \
    X(long long, nfm_samples_coarser)        \
    X(int, adapt_passes)                     \
    X(long long, growth_calls)

namespace air {

// one row: a field per column of AIR_LEDGER_COLUMNS, every field 0 by default
struct LedgerRow {
#define AIR_LEDGER_FIELD(type, name) type name = 0;
    AIR_LEDGER_COLUMNS(AIR_LEDGER_FIELD)
#undef AIR_LEDGER_FIELD
};

// the run's settings, the comment lines above the column names
struct LedgerHeader {
    double floor_z = 0;           // the air's floor (m), the top of the z- side's layer; NaN when z- is open (no floor)
    int fine_level = 0;           // L_b, the band's level
    double dx_band = 0;           // its cell size (m)
    int particles_per_cell = 0;   // the reseeding's particles per empty cell
    double particle_life = 0;     // s
    int flowmap_stride = 0;
    double rho = 0;               // kg/m^3
};

namespace ledger_detail {
inline void Append(std::string& s, int v) { s += std::to_string(v); }
inline void Append(std::string& s, long long v) { s += std::to_string(v); }
inline void Append(std::string& s, double v) {
    char buf[32];
    std::snprintf(buf, sizeof buf, "%.10g", v);
    s += buf;
}
}  // namespace ledger_detail

// the column names, in the table's order
inline std::vector<std::string> LedgerColumns() {
    std::vector<std::string> names;
#define AIR_LEDGER_NAME(type, name) names.push_back(#name);
    AIR_LEDGER_COLUMNS(AIR_LEDGER_NAME)
#undef AIR_LEDGER_NAME
    return names;
}

// the header's comment lines and the line of column names, each ending in a newline
inline std::string LedgerHeaderLines(const LedgerHeader& h) {
    std::string s = "# air ledger (doc/aero-s2-spec.md section 4.10): one row per committed step; columns in src/air/air_ledger.h\n";
    auto line = [&](const char* key, auto value) {
        s += std::string("# ") + key + " ";
        ledger_detail::Append(s, value);
        s += "\n";
    };
    line("floor_z", h.floor_z);
    line("fine_level", h.fine_level);
    line("dx_band", h.dx_band);
    line("particles_per_cell", h.particles_per_cell);
    line("particle_life", h.particle_life);
    line("flowmap_stride", h.flowmap_stride);
    line("rho", h.rho);
    const std::vector<std::string> names = LedgerColumns();
    for (size_t c = 0; c < names.size(); ++c) s += (c ? "," : "") + names[c];
    return s + "\n";
}

// one row as a CSV line (integers as such, doubles with 10 significant digits), ending in a newline
inline std::string LedgerRowLine(const LedgerRow& row) {
    std::string s;
    bool first = true;
#define AIR_LEDGER_VALUE(type, name)        \
    if (!first) s += ",";                   \
    first = false;                          \
    ledger_detail::Append(s, row.name);
    AIR_LEDGER_COLUMNS(AIR_LEDGER_VALUE)
#undef AIR_LEDGER_VALUE
    return s + "\n";
}

// appends row to the ledger at path; a file that does not exist or is empty gets the header's lines first. Throws
// std::runtime_error when the file cannot be written
inline void AppendLedgerRow(const std::string& path, const LedgerHeader& header, const LedgerRow& row) {
    bool empty = true;
    {
        std::ifstream in(path, std::ios::binary | std::ios::ate);
        if (in) empty = in.tellg() <= 0;
    }
    std::ofstream out(path, std::ios::binary | std::ios::app);
    if (!out) throw std::runtime_error("air ledger: cannot open " + path);
    if (empty) out << LedgerHeaderLines(header);
    out << LedgerRowLine(row);
    out.close();
    if (!out) throw std::runtime_error("air ledger: write failed " + path);
}

// S7 A14: the ledger as one stream per run, buffered: rows appended to the writer's own buffer, written out by flush() (the runner:
// every frame, at exit, on an error), close() and the destructor, in one unbuffered write each. The first row of a file that does not
// exist or is empty is preceded by the header's lines, as AppendLedgerRow writes them: the bytes are AppendLedgerRow's. The file holds
// whole lines only: a process killed between two flushes loses the rows since the last one, never leaves half a row (S7 Task 17's fix
// round, its review's I-1).
class LedgerWriter {
public:
    LedgerWriter() = default;
    ~LedgerWriter() { WritePending(); }
    LedgerWriter(const LedgerWriter&) = delete;
    LedgerWriter& operator=(const LedgerWriter&) = delete;
    void append(const std::string& path, const LedgerHeader& header, const LedgerRow& row) {
        if (path != mPath) open(path, header);
        if (!mOut) throw std::runtime_error("air ledger: write failed " + mPath);   // at the last flush
        mPending += LedgerRowLine(row);
    }
    void flush() {
        if (!mOut.is_open()) return;
        WritePending();
        if (!mOut) throw std::runtime_error("air ledger: write failed " + mPath);
    }
    void close() {
        WritePending();
        if (mOut.is_open()) mOut.close();
        mPath.clear();
    }

private:
    void open(const std::string& path, const LedgerHeader& header) {
        close();
        bool empty = true;
        {
            std::ifstream in(path, std::ios::binary | std::ios::ate);
            if (in) empty = in.tellg() <= 0;
        }
        mOut.clear();
        mOut.open(path, std::ios::binary | std::ios::app);
        if (!mOut) throw std::runtime_error("air ledger: cannot open " + path);
        // no stream buffer (the MSVC runtime takes this after the open): one write a flush (binary mode: one WriteFile). A runtime that
        // refuses keeps its default buffer: the lines are still whole at each flush
        if (mOut.rdbuf()->pubsetbuf(nullptr, 0) == nullptr)
            std::fprintf(stderr, "air ledger: '%s': the stream keeps its default buffer (pubsetbuf refused)\n", path.c_str());
        if (empty) mPending = LedgerHeaderLines(header);   // written out with the first rows, at the next flush
        mPath = path;
    }
    // the pending lines to the file in one write; no throw (a failure leaves the stream bad: flush() and the next append() report it)
    void WritePending() {
        if (!mOut.is_open()) {
            mPending.clear();
            return;
        }
        if (!mPending.empty()) {
            mOut.write(mPending.data(), std::streamsize(mPending.size()));
            mPending.clear();
        }
        mOut.flush();
    }
    std::ofstream mOut;
    std::string mPath;
    std::string mPending;   // the lines since the last flush, whole lines
};

}  // namespace air
