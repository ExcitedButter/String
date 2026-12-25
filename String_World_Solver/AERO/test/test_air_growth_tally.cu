// S7 P1, the controller's ruling of 2026-10-22 on the allocation gate (spec section 4.6, "allocations a step 0 after step 10" read with
// P1's "at a high-water growth (logged; the only allocation)"), and the review of Task 7, M-2 (folded into the plan's Task 8): the air's
// tally of its high-water growths (air::Growths(), air::GrowthNotes(): the lines NoteGrowth logs under AIR_DEBUG_LOG=1) against the
// allocation calls CUPTI counts, as aero_run --api-counts counts them (app/aero_run/api_counts.cpp, the same source: cudaMalloc,
// cudaFree, cudaMallocHost, cudaFreeHost and their async and per-thread variants), in one process.
// (a) v6b_folded_jet.json's air with its folded A4 moving (P-R12), 16 steps: from step 3 on (the ring full: no grid is made any more)
//     every step's allocation calls are the tally's calls of that step (every allocation of the air's step is a noted growth; a step
//     that allocates outside the tally fails, named), the notes' calls sum to the tally's, and no site is noted twice at one size.
//     S7 Task 9, folded from Task 8's review (M-4, M-5): the air ledger's growth_calls of every step equal the tally's calls; one growth
//     is forced at step 9 (the arena's raw slot 4, the reseeding's selection, freed before it), so that the equality is not vacuous;
//     the site-size rule is per grid (the upload staging's site names its grid).
// (b) growths forced at two sites: the labelling's scratch (keys, slot_leaf) and the wall build's band keys freed between two steps
//     (ReleaseLabellingAndWallBuildScratch), then one step: each regrown once (three notes, a cudaMalloc each, at the two sites), and
//     the step's allocation calls equal the tally's again.
#undef NDEBUG
#include "Common.h"
#include "air_arena.h"
#include "air_solver.h"
#include "air_test_hooks.h"
#include "air_test_scenes.h"
#include "api_counts.h"   // app/aero_run (the CMake case of this test): s7::ApiCounter, CUPTI
#include <cassert>
#include <cstdio>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace {

// the notes the tally made since it held `before` of them (the kept list is far from its 4,096 here)
std::vector<air::GrowthNote> NotesSince(size_t before) {
    const std::vector<air::GrowthNote> all = air::GrowthNotes();
    assert(air::GrowthNotesDropped() == 0 && all.size() >= before);
    return std::vector<air::GrowthNote>(all.begin() + long(before), all.end());
}

long long CallsOf(const std::vector<air::GrowthNote>& notes) {
    long long calls = 0;
    for (const air::GrowthNote& n : notes) calls += n.calls;
    return calls;
}

}  // namespace

int main() {
    s7::ApiCounter counter;   // subscribed before the solver: every allocation call of the process from here on
    air::AirSolver solver(air_test::V6bAirMoving());
    const double h = 2.5e-4;
    int k = 0;
    for (; k < 3; ++k) (void)solver.step_prescribed(k * h, h);   // the ring fills: its grids are made (allocations, no growths)

    // (a)
    (void)counter.take();
    long long api_total = 0, tally_total = 0;
    std::map<std::string, int> sites;
    std::set<std::pair<std::string, size_t>> site_sizes;
    const int forced_step = 9;   // S7 Task 9, folded from Task 8's review (M-5): (a) forces one growth, so that its equality has teeth
    long long forced_calls = 0;
    for (; k < 16; ++k) {
        if (k == forced_step) {   // the reseeding's raw slot (the arena's slot 4, Task 9) freed: the step's reseeding regrows it, noted
            air::ReleaseArenaSlot(4);
            (void)counter.take();   // the release's cudaFree is not the step's
        }
        const air::GrowthTally before = air::Growths();
        const size_t notes_before = air::GrowthNotes().size();
        (void)solver.step_prescribed(k * h, h);
        const long long api = counter.take().allocs;
        const air::GrowthTally after = air::Growths();
        const std::vector<air::GrowthNote> notes = NotesSince(notes_before);
        const long long tally = after.calls - before.calls;
        if (api != tally) std::printf("(a) step %d: %lld allocation calls, the tally %lld (%zu notes)\n", k, api, tally, notes.size());
        assert(api == tally && CallsOf(notes) == tally && (long long)notes.size() == after.growths - before.growths);
        assert(solver.ledger_values().growth_calls == tally);   // Task 8's review M-4: the ledger's column is the tally's calls of the step
        for (const air::GrowthNote& n : notes) {
            ++sites[n.site];
            if (k == forced_step && n.site == "the air arena's slot 4") {   // the forced regrowth: its own rule, not the high water's
                forced_calls += n.calls;
                continue;
            }
            // no site noted twice at one size (Task 8's review M-5: per grid, the upload staging's site naming its grid)
            assert(site_sizes.insert({n.site, n.bytes}).second);
        }
        api_total += api, tally_total += tally;
    }
    std::printf("(a) v6b's air, steps 3-15: %lld allocation calls, the tally's %lld, in %zu sites; the forced regrowth at step %d: %lld call(s)\n",
                api_total, tally_total, sites.size(), forced_step, forced_calls);
    assert(forced_calls >= 1 && tally_total >= forced_calls);
    for (const auto& s : sites) std::printf("    %s: %d growth(s)\n", s.first.c_str(), s.second);

    // (b)
    const int freed = air::ReleaseLabellingAndWallBuildScratch(solver);
    (void)counter.take();   // the frees of the release itself (three cudaFree) are not the step's
    const air::GrowthTally before = air::Growths();
    const size_t notes_before = air::GrowthNotes().size();
    (void)solver.step_prescribed(k * h, h);
    ++k;
    const long long api = counter.take().allocs;
    const std::vector<air::GrowthNote> notes = NotesSince(notes_before);
    const long long tally = air::Growths().calls - before.calls;
    std::map<std::string, int> forced;
    for (const air::GrowthNote& n : notes) ++forced[n.site];
    std::printf("(b) %d arrays freed, one step: %lld allocation calls, the tally's %lld, %zu notes:", freed, api, tally, notes.size());
    for (const air::GrowthNote& n : notes) std::printf(" [%s: %zu bytes, %d call(s)]", n.site.c_str(), n.bytes, n.calls);
    std::printf("\n");
    assert(freed == 3 && api == tally && CallsOf(notes) == tally);
    assert(forced["the labelling's keys"] == 1 && forced["the labelling's slot map"] == 1 && forced["the wall build's band_key"] == 1);
    std::printf("test_air_growth_tally: OK\n");
    return 0;
}
