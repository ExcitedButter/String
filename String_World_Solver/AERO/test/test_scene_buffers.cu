// test_scene_buffers: SceneBuffers::upload on a hand-built Scene (two tets sharing a face, one
// prescribed vertex, a plane, one material, a 2x2 contact table), download of every array, the
// vertex->tet CSR, PrimInfo packing, per-primitive thickness, targets and validation.
#include <gpu/scene_buffers.cuh>
#include <scene/scene.h>

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#define CHECK(cond)                                                                            \
    do {                                                                                       \
        if (!(cond)) {                                                                         \
            std::fprintf(stderr, "CHECK failed at %s:%d: %s\n", __FILE__, __LINE__, #cond);   \
            return false;                                                                      \
        }                                                                                      \
    } while (0)

namespace {

using cs::real;
using cs::real3;

bool same3(const real3& a, double x, double y, double z) { return a.x == real(x) && a.y == real(y) && a.z == real(z); }
bool near3(const real3& a, double x, double y, double z, double tol)
{
    return std::abs(double(a.x) - x) <= tol && std::abs(double(a.y) - y) <= tol && std::abs(double(a.z) - z) <= tol;
}

// Two tets (0,1,2,3) and (0,2,1,4) sharing the face (0,1,2); vertex 4 is prescribed and last.
cs::Scene make_scene()
{
    cs::Scene s;
    s.desc.simulation.dt = 0.02;
    s.desc.simulation.gravity = cs::Vec3(0.5, -9.81, 0.25);

    s.n_vertices = 5;
    s.n_free = 4;
    s.n_body_vertices = 5;
    s.x0.resize(3, 5);
    s.x0.col(0) = cs::Vec3(0, 0, 0);
    s.x0.col(1) = cs::Vec3(1, 0, 0);
    s.x0.col(2) = cs::Vec3(0, 1, 0);
    s.x0.col(3) = cs::Vec3(0, 0, 1);
    s.x0.col(4) = cs::Vec3(0.1, 0.2, -1);
    s.v0.resize(3, 5);
    for (int i = 0; i < 5; ++i) s.v0.col(i) = cs::Vec3(0.1 * i, -0.2 * i, 0.3 * i);
    s.mass = {1.0, 2.0, 3.0, 4.0, 7.0};  // the prescribed vertex must come out with mass 0
    s.thickness = {0.01, 0.05, 0.03, 0.04, 0.02};
    s.body_id = {0, 0, 0, 0, 0};
    s.contact_id = {0, 0, 0, 0, 0};
    s.is_prescribed = {0, 0, 0, 0, 1};

    s.n_tets = 2;
    s.tets = {{0, 1, 2, 3}, {0, 2, 1, 4}};
    s.DmInv.resize(18);
    s.volume.resize(2);
    for (int t = 0; t < 2; ++t) {
        Eigen::Matrix3d Dm;
        for (int j = 0; j < 3; ++j) Dm.col(j) = s.x0.col(s.tets[t][j + 1]) - s.x0.col(s.tets[t][0]);
        const Eigen::Matrix3d inv = Dm.inverse();
        for (int c = 0; c < 3; ++c)
            for (int r = 0; r < 3; ++r) s.DmInv[9 * t + 3 * c + r] = inv(r, c);  // column-major
        s.volume[t] = Dm.determinant() / 6.0;
    }
    s.tet_material = {0, 0};

    cs::MaterialDesc m;
    m.name = "rubber";
    m.model = cs::MaterialModel::SNH;
    m.E = 1e6;
    m.nu = 0.3;
    m.density = 1000.0;
    m.mu_lame = m.E / (2.0 * (1.0 + m.nu));
    m.lambda_lame = m.E * m.nu / ((1.0 + m.nu) * (1.0 - 2.0 * m.nu));
    m.lambda_hat = m.lambda_lame + m.mu_lame;
    m.alpha_hat = 1.0 + m.mu_lame / m.lambda_hat;
    s.materials = {m};

    s.surf_vertices = {0, 1, 2, 3, 4};
    s.surf_edges = {{0, 1}, {0, 2}, {1, 2}, {0, 3}, {1, 3}, {2, 3}, {4, 0}, {1, 4}, {4, 2}};  // (4,0),(4,2) unsorted on purpose
    s.surf_tris = {{0, 3, 1}, {1, 3, 2}, {0, 2, 3}, {0, 1, 4}, {1, 2, 4}, {0, 4, 2}};
    s.surf_vertex_body.assign(s.surf_vertices.size(), 0);
    s.surf_edge_body.assign(s.surf_edges.size(), 0);
    s.surf_tri_body.assign(s.surf_tris.size(), 0);

    cs::PlaneDesc plane;
    plane.point = cs::Vec3(0, -2, 0);
    plane.normal = cs::Vec3(0, 2, 0);  // not unit: upload must normalize
    plane.friction = 0.3;
    s.planes = {plane};
    s.plane_contact_id = {1};

    cs::BodyInfo body;
    body.name = "wedge";
    body.kind = cs::BodyKind::Deformable;
    body.contact_id = 0;
    body.vertex_begin = 0;
    body.vertex_end = 5;
    body.self_collision = true;
    body.thickness = 0.01;
    body.friction = 0.2;
    body.material_id = 0;
    body.local_to_global = {0, 1, 2, 3, 4};
    s.bodies = {body};

    s.contact_table.n = 2;
    s.contact_table.enabled = {1, 1, 1, 0};
    s.contact_table.friction = {0.2, 0.25, 0.25, 0.0};
    s.body_needs_inversion_guard = {0};
    s.bbox_diagonal = std::sqrt(1.0 + 1.0 + 4.0);
    return s;
}

bool test_sizes_and_vertex_state()
{
    const cs::Scene s = make_scene();
    cs::SceneBuffers b;
    b.upload(s);
    CHECK(b.n_vertices == 5 && b.n_free == 4 && b.n_body_vertices == 5 && b.n_tets == 2);
    CHECK(b.n_surf_v == 5 && b.n_surf_e == 9 && b.n_surf_t == 6 && b.n_planes == 1);
    CHECK(b.n_contact_ids == 2 && b.n_materials == 1);
    CHECK(b.dt == real(0.02));
    CHECK(same3(b.gravity, 0.5, -9.81, 0.25));

    for (const cs::DeviceArray<real3>* arr : {&b.x_prev, &b.x_anchor, &b.x_hat, &b.x_tilde, &b.x_ls0, &b.x_target}) {
        std::vector<real3> h = arr->download();
        CHECK(h.size() == 5);
        for (int i = 0; i < 5; ++i) CHECK(same3(h[i], s.x0(0, i), s.x0(1, i), s.x0(2, i)));
    }
    std::vector<real3> hv = b.v.download();
    CHECK(hv.size() == 5);
    for (int i = 0; i < 5; ++i) CHECK(same3(hv[i], s.v0(0, i), s.v0(1, i), s.v0(2, i)));

    const std::vector<real> hm = b.mass.download();
    const std::vector<real> hxi = b.thickness.download();
    const std::vector<int> hb = b.body_id.download();
    const std::vector<int> hc = b.contact_id.download();
    const std::vector<unsigned char> hp = b.is_prescribed.download();
    CHECK(hm.size() == 5 && hxi.size() == 5 && hb.size() == 5 && hc.size() == 5 && hp.size() == 5);
    for (int i = 0; i < 4; ++i) CHECK(hm[i] == real(s.mass[i]));
    CHECK(hm[4] == real(0));  // prescribed: mass forced to zero
    for (int i = 0; i < 5; ++i) {
        CHECK(hxi[i] == real(s.thickness[i]));
        CHECK(hb[i] == 0 && hc[i] == 0);
        CHECK(hp[i] == (i == 4 ? 1 : 0));
    }
    return true;
}

bool test_tets_and_materials()
{
    const cs::Scene s = make_scene();
    cs::SceneBuffers b;
    b.upload(s);
    const std::vector<int4> ht = b.tet.download();
    const std::vector<real> hdm = b.DmInv.download();
    const std::vector<real> hvol = b.volume.download();
    const std::vector<int> hmat = b.tet_material.download();
    CHECK(ht.size() == 2 && hdm.size() == 18 && hvol.size() == 2 && hmat.size() == 2);
    for (int t = 0; t < 2; ++t) {
        CHECK(ht[t].x == s.tets[t][0] && ht[t].y == s.tets[t][1] && ht[t].z == s.tets[t][2] && ht[t].w == s.tets[t][3]);
        for (int k = 0; k < 9; ++k) CHECK(hdm[9 * t + k] == real(s.DmInv[9 * t + k]));
        CHECK(hvol[t] == real(s.volume[t]));
        CHECK(hmat[t] == 0);
    }
    // the first tet is the unit tet: DmInv = I, volume 1/6
    for (int c = 0; c < 3; ++c)
        for (int r = 0; r < 3; ++r) CHECK(hdm[3 * c + r] == real(r == c ? 1 : 0));
    CHECK(std::abs(double(hvol[0]) - 1.0 / 6.0) <= 8.0 * double(std::numeric_limits<real>::epsilon()));
    CHECK(hvol[1] > real(0));

    const std::vector<cs::MaterialParams> mats = b.materials.download();
    CHECK(mats.size() == 1);
    CHECK(mats[0].model == 0);
    CHECK(mats[0].mu == real(s.materials[0].mu_lame));
    CHECK(mats[0].lambda == real(s.materials[0].lambda_lame));
    CHECK(mats[0].lambda_hat == real(s.materials[0].lambda_hat));
    CHECK(mats[0].alpha_hat == real(s.materials[0].alpha_hat));

    // the model enum maps 0/1/2
    cs::Scene s2 = make_scene();
    s2.materials[0].model = cs::MaterialModel::NH;
    s2.materials.push_back(s2.materials[0]);
    s2.materials[1].model = cs::MaterialModel::COR;
    s2.tet_material = {1, 0};
    cs::SceneBuffers b2;
    b2.upload(s2);
    const std::vector<cs::MaterialParams> mats2 = b2.materials.download();
    CHECK(mats2.size() == 2 && mats2[0].model == 1 && mats2[1].model == 2);
    const std::vector<int> hmat2 = b2.tet_material.download();
    CHECK(hmat2[0] == 1 && hmat2[1] == 0);
    return true;
}

bool test_vertex_tet_csr()
{
    const cs::Scene s = make_scene();
    cs::SceneBuffers b;
    b.upload(s);
    const std::vector<int> ptr = b.vt_ptr.download();
    const std::vector<int> vt = b.vt_tet.download();
    const std::vector<int> vs = b.vt_slot.download();
    CHECK(ptr.size() == 5);  // n_free + 1
    const std::vector<int> expect_ptr = {0, 2, 4, 6, 7};
    CHECK(ptr == expect_ptr);
    CHECK(vt.size() == 7 && vs.size() == 7);

    // brute force: every free vertex lists exactly its incident (tet, slot) pairs, sorted by tet then slot
    for (int v = 0; v < s.n_free; ++v) {
        std::vector<std::pair<int, int>> want;
        for (int t = 0; t < s.n_tets; ++t)
            for (int k = 0; k < 4; ++k)
                if (s.tets[t][k] == v) want.emplace_back(t, k);
        std::sort(want.begin(), want.end());
        CHECK(ptr[v + 1] - ptr[v] == int(want.size()));
        for (int k = ptr[v]; k < ptr[v + 1]; ++k) {
            CHECK(vt[k] == want[k - ptr[v]].first);
            CHECK(vs[k] == want[k - ptr[v]].second);
            CHECK(s.tets[vt[k]][vs[k]] == v);
        }
    }
    // the explicit expectation for this mesh
    CHECK(vt[0] == 0 && vs[0] == 0 && vt[1] == 1 && vs[1] == 0);  // vertex 0
    CHECK(vt[2] == 0 && vs[2] == 1 && vt[3] == 1 && vs[3] == 2);  // vertex 1
    CHECK(vt[4] == 0 && vs[4] == 2 && vt[5] == 1 && vs[5] == 1);  // vertex 2
    CHECK(vt[6] == 0 && vs[6] == 3);                              // vertex 3
    // the prescribed vertex 4 (slot 3 of tet 1) appears nowhere
    for (std::size_t k = 0; k < vt.size(); ++k) CHECK(s.tets[vt[k]][vs[k]] != 4);
    return true;
}

bool test_priminfo_pack()
{
    struct Case {
        int contact_id, body_id;
        bool all_prescribed, self_collision;
    } cases[] = {{0, 0, false, false}, {1, 0, true, false}, {65535, 4095, true, true}, {1234, 77, false, true}, {65535, 0, false, false},
                 {0, 4095, true, false}};
    for (const Case& c : cases) {
        cs::PrimInfo p{cs::PrimInfo::pack(c.contact_id, c.body_id, c.all_prescribed, c.self_collision)};
        CHECK(p.contact_id() == c.contact_id);
        CHECK(p.body_id() == c.body_id);
        CHECK(p.all_prescribed() == c.all_prescribed);
        CHECK(p.self_collision() == c.self_collision);
    }
    // the two flag bits do not alias the id fields
    cs::PrimInfo a{cs::PrimInfo::pack(0, 0, true, false)}, b{cs::PrimInfo::pack(0, 0, false, true)};
    CHECK(a.packed == (1u << 28) && b.packed == (1u << 29));
    return true;
}

bool test_surface()
{
    cs::Scene s = make_scene();
    s.bodies[0].contact_id = 0;
    cs::SceneBuffers b;
    b.upload(s);

    const std::vector<int> sv = b.surf_vert.download();
    const std::vector<int2> se = b.surf_edge.download();
    const std::vector<int3> st = b.surf_tri.download();
    CHECK(sv.size() == 5 && se.size() == 9 && st.size() == 6);
    for (int i = 0; i < 5; ++i) CHECK(sv[i] == s.surf_vertices[i]);
    for (int e = 0; e < 9; ++e) {
        const int a = std::min(s.surf_edges[e][0], s.surf_edges[e][1]);
        const int c = std::max(s.surf_edges[e][0], s.surf_edges[e][1]);
        CHECK(se[e].x == a && se[e].y == c && se[e].x < se[e].y);
    }
    for (int f = 0; f < 6; ++f) CHECK(st[f].x == s.surf_tris[f][0] && st[f].y == s.surf_tris[f][1] && st[f].z == s.surf_tris[f][2]);

    // PrimInfo per primitive: contact id / body id of the body, all-prescribed only for the
    // vertex primitive of vertex 4, self-collision from the body
    const std::vector<cs::PrimInfo> iv = b.surf_vert_info.download();
    const std::vector<cs::PrimInfo> ie = b.surf_edge_info.download();
    const std::vector<cs::PrimInfo> it = b.surf_tri_info.download();
    CHECK(iv.size() == 5 && ie.size() == 9 && it.size() == 6);
    for (int i = 0; i < 5; ++i) {
        CHECK(iv[i].contact_id() == 0 && iv[i].body_id() == 0 && iv[i].self_collision());
        CHECK(iv[i].all_prescribed() == (s.surf_vertices[i] == 4));
    }
    for (int e = 0; e < 9; ++e) CHECK(ie[e].contact_id() == 0 && ie[e].body_id() == 0 && ie[e].self_collision() && !ie[e].all_prescribed());
    for (int f = 0; f < 6; ++f) CHECK(it[f].contact_id() == 0 && it[f].body_id() == 0 && it[f].self_collision() && !it[f].all_prescribed());

    // thickness per primitive = max over its vertices
    const std::vector<real> tv = b.surf_vert_thickness.download();
    const std::vector<real> te = b.surf_edge_thickness.download();
    const std::vector<real> tt = b.surf_tri_thickness.download();
    CHECK(tv.size() == 5 && te.size() == 9 && tt.size() == 6);
    for (int i = 0; i < 5; ++i) CHECK(tv[i] == real(s.thickness[s.surf_vertices[i]]));
    for (int e = 0; e < 9; ++e) CHECK(te[e] == real(std::max(s.thickness[s.surf_edges[e][0]], s.thickness[s.surf_edges[e][1]])));
    for (int f = 0; f < 6; ++f) {
        const double m = std::max({s.thickness[s.surf_tris[f][0]], s.thickness[s.surf_tris[f][1]], s.thickness[s.surf_tris[f][2]]});
        CHECK(tt[f] == real(m));
    }
    CHECK(te[0] == real(0.05));  // edge (0,1): max(0.01, 0.05)
    CHECK(tt[2] == real(0.04));  // tri (0,2,3): max(0.01, 0.03, 0.04)

    // a second body id / contact id and self_collision off show up in the packing; a
    // primitive whose vertices are all prescribed is flagged (edges and triangles too)
    cs::Scene s2 = make_scene();
    s2.bodies.push_back(s2.bodies[0]);
    s2.bodies[1].name = "collider";
    s2.bodies[1].kind = cs::BodyKind::Collider;
    s2.bodies[1].contact_id = 1;
    s2.bodies[1].self_collision = false;
    s2.surf_tri_body[5] = 1;
    s2.surf_edge_body[8] = 1;
    s2.surf_vertex_body[4] = 1;
    s2.is_prescribed = {0, 0, 1, 1, 1};
    s2.n_free = 2;
    cs::SceneBuffers b2;
    b2.upload(s2);
    const std::vector<cs::PrimInfo> it2 = b2.surf_tri_info.download();
    const std::vector<cs::PrimInfo> ie2 = b2.surf_edge_info.download();
    const std::vector<cs::PrimInfo> iv2 = b2.surf_vert_info.download();
    CHECK(it2[5].contact_id() == 1 && it2[5].body_id() == 1 && !it2[5].self_collision());
    CHECK(it2[4].contact_id() == 0 && it2[4].body_id() == 0 && it2[4].self_collision());
    CHECK(ie2[8].contact_id() == 1 && ie2[8].body_id() == 1 && !ie2[8].self_collision());
    CHECK(iv2[4].contact_id() == 1 && iv2[4].body_id() == 1 && !iv2[4].self_collision());
    // tri (1,2,4): vertex 1 free -> not all prescribed; edge (2,3): both prescribed; tri (0,2,3): no
    CHECK(!it2[4].all_prescribed());
    CHECK(ie2[5].all_prescribed());   // edge (2,3)
    CHECK(!ie2[0].all_prescribed());  // edge (0,1)
    CHECK(!it2[2].all_prescribed());  // tri (0,2,3)
    CHECK(iv2[2].all_prescribed() && iv2[3].all_prescribed() && iv2[4].all_prescribed() && !iv2[0].all_prescribed());
    // and the CSR shrank to the two free vertices
    const std::vector<int> ptr2 = b2.vt_ptr.download();
    CHECK(ptr2.size() == 3 && ptr2[0] == 0 && ptr2[1] == 2 && ptr2[2] == 4);
    return true;
}

bool test_planes_and_table()
{
    const cs::Scene s = make_scene();
    cs::SceneBuffers b;
    b.upload(s);
    const std::vector<real3> po = b.plane_o.download();
    const std::vector<real3> pn = b.plane_n.download();
    const std::vector<int> pc = b.plane_contact_id.download();
    CHECK(po.size() == 1 && pn.size() == 1 && pc.size() == 1);
    CHECK(same3(po[0], 0, -2, 0));
    CHECK(near3(pn[0], 0, 1, 0, 1e-12));  // normalized
    CHECK(pc[0] == 1);

    const std::vector<unsigned char> en = b.table_enabled.download();
    const std::vector<real> fr = b.table_friction.download();
    CHECK(en.size() == 4 && fr.size() == 4);
    for (int i = 0; i < 4; ++i) {
        CHECK(en[i] == s.contact_table.enabled[i]);
        CHECK(fr[i] == real(s.contact_table.friction[i]));
    }
    CHECK(en[0 * 2 + 1] == 1 && en[1 * 2 + 1] == 0);
    CHECK(fr[0 * 2 + 1] == real(0.25));
    return true;
}

bool test_targets_and_download()
{
    const cs::Scene s = make_scene();
    cs::SceneBuffers b;
    b.upload(s);

    std::vector<real3> target(5);
    for (int i = 0; i < 5; ++i) target[i] = cs::make_real3(real(10 + i), real(20 + i), real(30 + i));
    b.upload_targets(target);
    const std::vector<real3> t = b.x_target.download();
    CHECK(t.size() == 5);
    for (int i = 0; i < 5; ++i) CHECK(same3(t[i], 10 + i, 20 + i, 30 + i));
    // the other state arrays are untouched
    const std::vector<real3> xh = b.x_hat.download();
    for (int i = 0; i < 5; ++i) CHECK(same3(xh[i], s.x0(0, i), s.x0(1, i), s.x0(2, i)));

    // download_positions reads x_anchor (not x_hat), download_velocities reads v
    std::vector<real3> moved(5), vel(5);
    for (int i = 0; i < 5; ++i) {
        moved[i] = cs::make_real3(real(-i), real(2 * i), real(0.5) * real(i));
        vel[i] = cs::make_real3(real(1), real(i), real(-1));
    }
    b.x_anchor.upload(moved);
    b.v.upload(vel);
    std::vector<real3> x, v;
    b.download_positions(x);
    b.download_velocities(v);
    CHECK(x.size() == 5 && v.size() == 5);
    for (int i = 0; i < 5; ++i) {
        CHECK(same3(x[i], -i, 2 * i, 0.5 * i));
        CHECK(same3(v[i], 1, i, -1));
    }

    // the six position arrays are distinct allocations: writing x_anchor leaves the rest alone
    const std::vector<real3> xp = b.x_prev.download();
    const std::vector<real3> xt2 = b.x_tilde.download();
    const std::vector<real3> xl = b.x_ls0.download();
    const std::vector<real3> t2 = b.x_target.download();
    for (int i = 0; i < 5; ++i) {
        CHECK(same3(xp[i], s.x0(0, i), s.x0(1, i), s.x0(2, i)));
        CHECK(same3(xt2[i], s.x0(0, i), s.x0(1, i), s.x0(2, i)));
        CHECK(same3(xl[i], s.x0(0, i), s.x0(1, i), s.x0(2, i)));
        CHECK(same3(t2[i], 10 + i, 20 + i, 30 + i));  // x_target still holds the uploaded targets
    }

    // wrong target count is rejected
    bool caught = false;
    try {
        b.upload_targets(std::vector<real3>(4));
    } catch (const std::runtime_error&) {
        caught = true;
    }
    CHECK(caught);

    // uploading again (a fresh run) resizes and refreshes everything
    cs::Scene s2 = make_scene();
    s2.x0.col(0) = cs::Vec3(5, 6, 7);
    b.upload(s2);
    b.download_positions(x);
    CHECK(x.size() == 5 && same3(x[0], 5, 6, 7));
    return true;
}

bool test_rejects_inconsistent_scenes()
{
    auto throws = [](cs::Scene s) {
        cs::SceneBuffers b;
        try {
            b.upload(s);
        } catch (const std::runtime_error& e) {
            std::printf("  rejected as expected: %s\n", e.what());
            return true;
        }
        return false;
    };
    {
        cs::Scene s = make_scene();
        s.tets[1][3] = 5;  // out of range
        CHECK(throws(s));
    }
    {
        cs::Scene s = make_scene();
        s.is_prescribed[3] = 1;  // disagrees with n_free
        CHECK(throws(s));
    }
    {
        cs::Scene s = make_scene();
        s.DmInv.pop_back();
        CHECK(throws(s));
    }
    {
        cs::Scene s = make_scene();
        s.tet_material[0] = 3;
        CHECK(throws(s));
    }
    {
        cs::Scene s = make_scene();
        s.contact_table.enabled.resize(3);
        CHECK(throws(s));
    }
    {
        cs::Scene s = make_scene();
        s.plane_contact_id[0] = 2;
        CHECK(throws(s));
    }
    {
        cs::Scene s = make_scene();
        s.surf_tris[0][1] = 9;
        CHECK(throws(s));
    }
    {
        cs::Scene s = make_scene();
        s.surf_tri_body[2] = 4;  // no such body
        CHECK(throws(s));
    }
    // the valid scene still uploads after all that
    cs::SceneBuffers ok;
    ok.upload(make_scene());
    CHECK(ok.n_vertices == 5);
    return true;
}

}  // namespace

int main()
{
    try {
        struct {
            const char* name;
            bool (*fn)();
        } tests[] = {
            {"sizes and vertex state", test_sizes_and_vertex_state},
            {"tets and materials", test_tets_and_materials},
            {"vertex->tet CSR", test_vertex_tet_csr},
            {"PrimInfo packing", test_priminfo_pack},
            {"surface primitives", test_surface},
            {"planes and contact table", test_planes_and_table},
            {"targets and download", test_targets_and_download},
            {"rejects inconsistent scenes", test_rejects_inconsistent_scenes},
        };
        int failed = 0;
        for (const auto& t : tests) {
            const bool ok = t.fn();
            std::printf("[%s] %s\n", ok ? " OK " : "FAIL", t.name);
            if (!ok) ++failed;
        }
        if (failed) {
            std::printf("test_scene_buffers: %d test(s) FAILED\n", failed);
            return 1;
        }
        std::printf("test_scene_buffers: OK\n");
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "test_scene_buffers: exception: %s\n", e.what());
        return 2;
    }
}
