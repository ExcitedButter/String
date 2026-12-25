// MS §7 optional rule: newton.increment_velocity_tol keeps the inner Newton loop going after an
// accepted full step while the RMS increment velocity is above the tolerance. On the same first
// step, the tight run takes at least as many Newton steps as the default rule and ends at an
// incremental potential no higher than the default's.
#include <core/log.h>
#include <scene/scene.h>
#include <scene/scene_desc.h>
#include <solver/stepper.h>
#include <cmath>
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
    cs::SceneDesc desc = cs::load_scene_desc(std::string(CS_TEST_CONFIG_DIR) + "cloth_hang.json");
    desc.simulation.save_bgeo = false;
    desc.simulation.frames = 1;
    cs::SceneDesc tight_desc = desc;
    tight_desc.newton.increment_velocity_tol = 1e-7;   // m/s: far below anything a first step leaves
    tight_desc.newton.inner_max_iters = 50;
    cs::Stepper loose(cs::build_scene(desc)), tight(cs::build_scene(tight_desc));
    loose.step(); tight.step();
    const cs::StepStats& sl = loose.last_stats();
    const cs::StepStats& st = tight.last_stats();
    std::printf("default rule: %d Newton steps, energy %.12e; tolerance 1e-7 m/s: %d Newton steps, energy %.12e\n",
                sl.inner_newton, sl.energy, st.inner_newton, st.energy);
    check(st.inner_newton > sl.inner_newton, "the tolerance keeps Newton iterating past the accepted full step",
          st.inner_newton, sl.inner_newton);
    check(st.inner_newton <= 50 * 3, "bounded by the inner cap per outer iteration", st.inner_newton, 150);
    check(st.energy <= sl.energy + 1e-9 * std::fabs(sl.energy) + 1e-15, "converged further: energy no higher",
          st.energy, sl.energy);
    std::printf(failures ? "FAILED (%d)\n" : "PASSED\n", failures);
    return failures ? 1 : 0;
}
