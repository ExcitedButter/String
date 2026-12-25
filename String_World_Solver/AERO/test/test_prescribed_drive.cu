// IS §5.x (prescribed motion driven into a boundary): pairs whose primitives are all prescribed
// are never contact candidates (MS §4.1), so a Dirichlet region driven into a collider or a
// plane passes through it. The CCD now counts such hits and the stepper reports them
// (StepStats::prescribed_hits, a warning per step). A fully prescribed cube pushed down through
// the ground plane (PH path) and through a triangle sheet (PT/EE path) must count hits from
// the crossing frame on; a free cube dropped on the plane must count none while it does make
// plane contact.
#include <core/log.h>
#include <scene/scene.h>
#include <scene/scene_desc.h>
#include <solver/stepper.h>
#include <cstdio>
#include <string>
#include <vector>

namespace {
int failures = 0;
void check(bool ok, const char* what, double got = 0.0, double want = 0.0) {
    if (!ok) { ++failures; std::printf("  FAIL %s (got %.6g, want %.6g)\n", what, got, want); }
    else std::printf("  ok   %s (%.6g)\n", what, got);
}

cs::SceneDesc base_desc() {
    cs::SceneDesc d = cs::load_scene_desc(std::string(CS_TEST_CONFIG_DIR) + "sphere_drop_plane.json");
    d.simulation.save_bgeo = false;
    d.simulation.frames = 10;
    d.simulation.dt = 0.01;
    cs::BodyDesc& b = d.bodies[0];
    b.file = std::string(CS_TEST_ASSET_DIR) + "basic/cube_tet.bgeo";
    b.placement.move_to_origin = true;
    b.placement.scale = cs::Vec3(0.1, 0.1, 0.1);
    b.placement.translation = cs::Vec3(0, 0.08, 0);   // bottom face 3 cm above the plane y = 0
    b.initial_velocity = cs::Vec3::Zero();
    b.dirichlet.clear();
    return d;
}

void drive_whole_body(cs::SceneDesc& d) {
    cs::DirichletDesc dd;
    dd.select.mode = cs::SelectionDesc::Mode::Bbox;
    dd.select.bbox_min = cs::Vec3(0, 0, 0);
    dd.select.bbox_max = cs::Vec3(1, 1, 1);
    dd.motion.type = cs::MotionDesc::Type::Translation;
    dd.motion.velocity = cs::Vec3(0, -1.0, 0);         // 1 cm per frame: the bottom face crosses y = 0 at frame 3
    d.bodies[0].dirichlet.push_back(dd);
}

struct Run {
    std::vector<long long> pres;
    std::vector<int> pairs;
};
Run run(const cs::SceneDesc& d) {
    const cs::Scene scene = cs::build_scene(d);
    cs::Stepper st(scene);
    Run r;
    for (int f = 0; f < d.simulation.frames; ++f) {
        st.step();
        const cs::StepStats& s = st.last_stats();
        r.pres.push_back(s.prescribed_hits);
        r.pairs.push_back(s.pairs_pt + s.pairs_ee + s.pairs_ph);
    }
    return r;
}
long long sum_from(const std::vector<long long>& v, int from) { long long s = 0; for (int i = from; i < int(v.size()); ++i) s += v[i]; return s; }
}  // namespace

int main() {
    cs::set_log_level("warn");
    // A. prescribed cube through the ground plane (PH path)
    {
        cs::SceneDesc d = base_desc();
        drive_whole_body(d);
        const cs::Scene sc = cs::build_scene(d);
        check(sc.n_free == 0, "A: every body vertex is prescribed", sc.n_free, 0);
        const Run r = run(d);
        std::printf("A prescribed hits per frame:"); for (long long p : r.pres) std::printf(" %lld", p); std::printf("\n");
        check(r.pres[0] == 0 && r.pres[1] == 0, "A: no hit before the crossing (frames 1-2)", double(r.pres[0] + r.pres[1]), 0);
        check(sum_from(r.pres, 2) > 0, "A: hits counted from the crossing frame on", double(sum_from(r.pres, 2)));
        check(r.pres[3] > 0 && r.pres[9] > 0, "A: a vertex below the plane keeps counting", double(r.pres[9]));
        check(sum_from(std::vector<long long>(r.pairs.begin(), r.pairs.end()), 0) == 0, "A: no pair admitted (MS §4.1)", double(sum_from(std::vector<long long>(r.pairs.begin(), r.pairs.end()), 0)), 0);
    }
    // B. prescribed cube through a triangle collider (PT / EE path), no plane
    {
        cs::SceneDesc d = base_desc();
        drive_whole_body(d);
        d.planes.clear();
        cs::ColliderDesc c;
        c.name = "sheet";
        c.type = "tri";
        c.file = std::string(CS_TEST_ASSET_DIR) + "basic/sheet_20x20.obj";   // 0.4 m square in y = 0
        c.placement.scale = cs::Vec3(2, 2, 2);
        d.colliders.push_back(c);
        const Run r = run(d);
        std::printf("B prescribed hits per frame:"); for (long long p : r.pres) std::printf(" %lld", p); std::printf("\n");
        check(r.pres[0] == 0 && r.pres[1] == 0, "B: no hit before the crossing", double(r.pres[0] + r.pres[1]), 0);
        check(sum_from(r.pres, 2) > 0, "B: PT/EE hits counted from the crossing frame on", double(sum_from(r.pres, 2)));
        long long pairs = 0; for (int q : r.pairs) pairs += q;
        check(pairs == 0, "B: no pair admitted", double(pairs), 0);
    }
    // C. free cube dropped on the plane: contact happens, nothing prescribed is hit
    {
        cs::SceneDesc d = base_desc();
        d.bodies[0].initial_velocity = cs::Vec3(0, -1.0, 0);
        const Run r = run(d);
        long long pres = 0, pairs = 0; for (long long p : r.pres) pres += p; for (int q : r.pairs) pairs += q;
        check(pres == 0, "C: a free body counts no prescribed-only hits", double(pres), 0);
        check(pairs > 0, "C: the free cube does make plane contact", double(pairs));
    }
    std::printf(failures ? "FAILED (%d)\n" : "PASSED\n", failures);
    return failures ? 1 : 0;
}
