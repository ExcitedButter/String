// IS §12.3 item 15, bounded hit storage: when a CCD pass reports more hits than the storage
// cap, the pass is repeated with the earliest-impact tie filter applied at report time against
// the completed per-vertex T_v, so only the hits the merge would keep are stored. The merged
// active set, and hence the whole trajectory, must be bitwise the same as with unbounded storage.
// Scene: the 2+2 card shuffle probe (cards release from frame 50 and land on each other and the
// floor: a few hundred hits per pass), run with the default cap and with a cap of 8 entries.
#include <core/log.h>
#include <scene/scene.h>
#include <scene/scene_desc.h>
#include <solver/stepper.h>
#include <contact/contact_system.cuh>
#include <Eigen/Dense>
#include <cstdio>
#include <string>

namespace {
int failures = 0;
void check(bool ok, const char* what, double got = 0.0, double want = 0.0) {
    if (!ok) { ++failures; std::printf("  FAIL %s (got %.12g, want %.12g)\n", what, got, want); }
    else std::printf("  ok   %s (%.12g)\n", what, got);
}
}  // namespace

int main() {
    cs::set_log_level("warn");
    cs::SceneDesc desc = cs::load_scene_desc(std::string(CS_TEST_CONFIG_DIR) + "card_shuffle_probe2.json");
    desc.simulation.save_bgeo = false;
    desc.simulation.frames = 58;
    const cs::Scene scene = cs::build_scene(desc);
    cs::Stepper ref(scene), capped(scene);
    check(capped.contact_system() != nullptr, "scene has contact");
    capped.contact_system()->debug_set_hit_capacity(8);

    Eigen::Matrix3Xd Xr, Xc;
    long long filtered_ref = 0, filtered_capped = 0, hits_ref = 0, hits_capped = 0;
    int mismatched_frames = 0, first_mismatch = -1, frames_with_hits = 0;
    for (int f = 0; f < desc.simulation.frames; ++f) {
        ref.step(); capped.step();
        ref.positions(Xr); capped.positions(Xc);
        const cs::StepStats& sr = ref.last_stats();
        const cs::StepStats& sc = capped.last_stats();
        filtered_ref += sr.ccd_filtered; filtered_capped += sc.ccd_filtered;
        hits_ref += sr.hits; hits_capped += sc.hits;
        if (sr.hits) ++frames_with_hits;
        bool same = (Xr.cols() == Xc.cols()) && sr.pairs_pt == sc.pairs_pt && sr.pairs_ee == sc.pairs_ee &&
                    sr.pairs_ph == sc.pairs_ph && sr.outer_iters == sc.outer_iters && sr.kept == sc.kept &&
                    sr.removed == sc.removed;
        if (same) for (Eigen::Index i = 0; i < Xr.size() && same; ++i) same = (Xr.data()[i] == Xc.data()[i]);
        if (!same) { ++mismatched_frames; if (first_mismatch < 0) first_mismatch = f; }
    }
    std::printf("frames with hits %d; hits ref %lld capped %lld; filtered passes ref %lld capped %lld\n",
                frames_with_hits, hits_ref, hits_capped, filtered_ref, filtered_capped);
    check(frames_with_hits >= 5, "the scene produces CCD hits", frames_with_hits, 5);
    check(filtered_ref == 0, "default cap: no filtered pass", double(filtered_ref), 0);
    check(filtered_capped >= 5, "cap of 8: filtered passes happen", double(filtered_capped), 5);
    check(hits_capped <= hits_ref, "filtered passes store no more hits than the unbounded path", double(hits_capped),
          double(hits_ref));
    check(mismatched_frames == 0, "trajectory, active set and kept/removed counts bitwise equal to the unbounded path",
          mismatched_frames, first_mismatch);
    std::printf(failures ? "FAILED (%d)\n" : "PASSED\n", failures);
    return failures ? 1 : 0;
}
