// Mesh loaders and operations: bgeo tets/tris, obj, gmsh (the animal_well asset from the main
// tree when present), TetGen round trip, placement, selection, surface extraction invariants.
#include "geometry/mesh.h"

#include <Eigen/Geometry>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace fs = std::filesystem;

static int g_failures = 0;
#define CHECK(cond)                                                                        \
    do {                                                                                   \
        if (!(cond)) {                                                                     \
            std::fprintf(stderr, "CHECK failed: %s (%s:%d)\n", #cond, __FILE__, __LINE__); \
            ++g_failures;                                                                  \
        }                                                                                  \
    } while (0)

static bool near(double a, double b, double rel = 1e-9)
{
    return std::fabs(a - b) <= rel * std::max(1.0, std::max(std::fabs(a), std::fabs(b)));
}

static double now_ms()
{
    using namespace std::chrono;
    return duration<double, std::milli>(steady_clock::now().time_since_epoch()).count();
}

static double tet_volume(const cs::TetMesh& m, Eigen::Index t)
{
    const cs::Vec3 a = m.V.col(m.T(0, t));
    return (m.V.col(m.T(1, t)) - a).dot((m.V.col(m.T(2, t)) - a).cross(m.V.col(m.T(3, t)) - a)) / 6.0;
}

static double total_volume(const cs::TetMesh& m)
{
    double v = 0;
    for (Eigen::Index t = 0; t < m.n_tets(); ++t) v += tet_volume(m, t);
    return v;
}

// Divergence-theorem volume of a closed triangle surface; positive for outward orientation.
static double surface_signed_volume(const Eigen::Matrix3Xd& V, const Eigen::Matrix3Xi& F)
{
    double v = 0;
    for (Eigen::Index f = 0; f < F.cols(); ++f)
        v += V.col(F(0, f)).dot(V.col(F(1, f)).cross(V.col(F(2, f)))) / 6.0;
    return v;
}

// Every edge of F in exactly two faces, with opposite direction (consistently oriented, closed).
static bool surface_closed(const Eigen::Matrix3Xi& F)
{
    std::map<std::pair<int, int>, int> directed;
    for (Eigen::Index f = 0; f < F.cols(); ++f)
        for (int k = 0; k < 3; ++k) ++directed[{F(k, f), F((k + 1) % 3, f)}];
    for (const auto& [e, c] : directed) {
        if (c != 1) return false;
        const auto rev = directed.find({e.second, e.first});
        if (rev == directed.end() || rev->second != 1) return false;
    }
    return true;
}

static void check_tet_mesh(const char* label, cs::TetMesh& m, double density)
{
    CHECK(m.n_vertices() > 0 && m.n_tets() > 0);
    cs::orient_tets(m);
    for (Eigen::Index t = 0; t < m.n_tets(); ++t) CHECK(tet_volume(m, t) > 0);
    cs::extract_surface(m);
    CHECK(m.F.cols() > 0);
    CHECK(surface_closed(m.F));
    CHECK(m.E.cols() * 2 == m.F.cols() * 3);  // closed manifold: E = 3F/2
    for (Eigen::Index e = 0; e < m.E.cols(); ++e) CHECK(m.E(0, e) < m.E(1, e));
    std::set<int> fv(m.F.data(), m.F.data() + m.F.size());
    CHECK(size_t(m.surf_vertices.size()) == fv.size());
    for (Eigen::Index i = 1; i < m.surf_vertices.size(); ++i) CHECK(m.surf_vertices[i - 1] < m.surf_vertices[i]);
    const double vol = total_volume(m);
    const double svol = surface_signed_volume(m.V, m.F);
    CHECK(svol > 0);
    CHECK(near(svol, vol));
    const std::vector<double> mass = cs::lumped_masses(m, density);
    double sum = 0;
    for (double x : mass) sum += x;
    CHECK(near(sum, density * vol));
    std::vector<double> DmInv, volume;
    cs::tet_rest_data(m, DmInv, volume);
    CHECK(DmInv.size() == size_t(9 * m.n_tets()) && volume.size() == size_t(m.n_tets()));
    double vsum = 0;
    for (double v : volume) vsum += v;
    CHECK(near(vsum, vol));
    // DmInv * Dm == I for the first tet (column-major storage).
    {
        Eigen::Matrix3d Dm;
        for (int k = 0; k < 3; ++k) Dm.col(k) = m.V.col(m.T(k + 1, 0)) - m.V.col(m.T(0, 0));
        const Eigen::Map<const Eigen::Matrix3d> inv(DmInv.data());
        CHECK((inv * Dm - Eigen::Matrix3d::Identity()).norm() < 1e-9);
    }
    std::printf("%s: %d vertices, %d tets, surface %ld tris / %ld edges / %ld vertices, volume %.6g\n", label,
                m.n_vertices(), m.n_tets(), long(m.F.cols()), long(m.E.cols()), long(m.surf_vertices.size()), vol);
}

static void write_tetgen(const cs::TetMesh& m, const std::string& stem, int base)
{
    std::ofstream node(stem + ".node");
    node.precision(17);
    node << "# TetGen node file written by test_mesh_load\n";
    node << m.n_vertices() << " 3 0 1\n";
    for (int i = 0; i < m.n_vertices(); ++i)
        node << i + base << " " << m.V(0, i) << " " << m.V(1, i) << " " << m.V(2, i) << " 0\n";
    std::ofstream ele(stem + ".ele");
    ele << m.n_tets() << " 4 0\n";
    for (int t = 0; t < m.n_tets(); ++t) {
        ele << t + base;
        for (int k = 0; k < 4; ++k) ele << " " << m.T(k, t) + base;
        ele << "   # tet " << t << "\n";
    }
}

int main()
{
    const std::string asset = CS_TEST_ASSET_DIR;
    const std::string out_dir = CS_TEST_OUTPUT_DIR;
    fs::create_directories(out_dir);

    // 1. bgeo tetrahedral meshes.
    cs::TetMesh cube = cs::load_tet_mesh(asset + "basic/cube_tet.bgeo");
    check_tet_mesh("cube_tet.bgeo", cube, 1000.0);
    {
        cs::TetMesh sphere = cs::load_tet_mesh(asset + "basic/sphere_tet.bgeo");
        check_tet_mesh("sphere_tet.bgeo", sphere, 1000.0);
    }
    {
        // Flipping tets is undone by orient_tets; the surface is unaffected.
        cs::TetMesh flipped = cube;
        for (Eigen::Index t = 0; t < flipped.n_tets(); ++t) std::swap(flipped.T(0, t), flipped.T(1, t));
        cs::orient_tets(flipped);
        for (Eigen::Index t = 0; t < flipped.n_tets(); ++t) CHECK(tet_volume(flipped, t) > 0);
        cs::extract_surface(flipped);
        CHECK(flipped.F.cols() == cube.F.cols());
        CHECK(near(surface_signed_volume(flipped.V, flipped.F), total_volume(cube)));
    }

    // 2. Triangle meshes: obj (pool1: 8 vertices, 10 faces), bgeo.
    {
        cs::TriMesh pool = cs::load_tri_mesh(asset + "animal_well/pool1.obj");
        CHECK(pool.n_vertices() == 8);
        CHECK(pool.n_faces() == 10);
        cs::compute_edges(pool);
        CHECK(pool.E.cols() > 0);
        for (Eigen::Index e = 0; e < pool.E.cols(); ++e) CHECK(pool.E(0, e) < pool.E(1, e));
        CHECK(pool.F.minCoeff() >= 0 && pool.F.maxCoeff() < pool.n_vertices());
        std::printf("pool1.obj: %d vertices, %d faces, %ld edges\n", pool.n_vertices(), pool.n_faces(), long(pool.E.cols()));
        cs::TriMesh pool2 = cs::load_tri_mesh(asset + "animal_well/pool.obj");
        CHECK(pool2.n_faces() == 6760);
        CHECK(pool2.F.maxCoeff() < pool2.n_vertices());
        // Quads and negative indices are split / resolved.
        const std::string quad_path = out_dir + "quad.obj";
        {
            std::ofstream o(quad_path);
            o << "# quad\nv 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nvn 0 0 1\nvt 0 0\nf 1/1/1 2/1/1 3/1/1 4/1/1\nf -4 -3 -2\n";
        }
        cs::TriMesh quad = cs::load_tri_mesh(quad_path);
        CHECK(quad.n_vertices() == 4 && quad.n_faces() == 3);
        CHECK(quad.F(0, 0) == 0 && quad.F(1, 0) == 1 && quad.F(2, 0) == 2);
        CHECK(quad.F(0, 1) == 0 && quad.F(1, 1) == 2 && quad.F(2, 1) == 3);
        CHECK(quad.F(0, 2) == 0 && quad.F(1, 2) == 1 && quad.F(2, 2) == 2);
    }
    for (const char* name : {"basic/cube.bgeo", "basic/sphere.bgeo", "funnel/container.bgeo"}) {
        cs::TriMesh m = cs::load_tri_mesh(asset + name);
        cs::compute_edges(m);
        CHECK(m.n_vertices() > 0 && m.n_faces() > 0);
        CHECK(m.F.minCoeff() >= 0 && m.F.maxCoeff() < m.n_vertices());
        std::printf("%s: %d vertices, %d faces, %ld edges\n", name, m.n_vertices(), m.n_faces(), long(m.E.cols()));
    }
    {
        bool threw = false;
        try {
            cs::load_tet_mesh(asset + "basic/cube.bgeo");  // a triangle mesh is not a tet mesh
        } catch (const std::runtime_error&) {
            threw = true;
        }
        CHECK(threw);
        threw = false;
        try {
            cs::load_tri_mesh(asset + "nope.obj");
        } catch (const std::runtime_error&) {
            threw = true;
        }
        CHECK(threw);
    }

    // 3. gmsh: a small hand-written file, then the animal_well asset from the main tree.
    {
        const std::string msh_path = out_dir + "two_tets.msh";
        {
            std::ofstream o(msh_path);
            o << "$MeshFormat\n2.2 0 8\n$EndMeshFormat\n$PhysicalNames\n1\n3 1 \"vol\"\n$EndPhysicalNames\n";
            o << "$Nodes\n5\n10 0 0 0\n11 1 0 0\n12 0 1 0\n13 0 0 1\n14 1 1 1\n$EndNodes\n";
            o << "$Elements\n3\n1 2 2 0 1 10 11 12\n2 4 2 0 1 10 11 12 13\n3 4 2 0 1 13 12 11 14\n$EndElements\n";
        }
        cs::TetMesh m = cs::load_tet_mesh(msh_path);
        CHECK(m.n_vertices() == 5 && m.n_tets() == 2);
        CHECK(m.T(0, 0) == 0 && m.T(3, 0) == 3 && m.T(3, 1) == 4);
        check_tet_mesh("two_tets.msh", m, 1.0);
    }

    // 3b. MEDIT / INRIA .mesh: the format of the [Z25] supplementary assets. Same two tets, with
    // the comment lines those files carry and a Triangles section that must be skipped.
    {
        const std::string mesh_path = out_dir + "two_tets.mesh";
        {
            std::ofstream o(mesh_path);
            o << "MeshVersionFormatted 1\n\nDimension\n3\n\n\n# Set of mesh vertices\nVertices\n5\n";
            o << "0 0 0    0\n1 0 0    0\n0 1 0    0\n0 0 1    0\n1 1 1    0\n\n";
            o << "# Set of Triangles\nTriangles\n1\n1 2 3    0\n\n";
            o << "# Set of Tetrahedra\nTetrahedra\n2\n1 2 3 4    0\n4 3 2 5    0\n\nEnd\n";
        }
        cs::TetMesh m = cs::load_tet_mesh(mesh_path);
        CHECK(m.n_vertices() == 5 && m.n_tets() == 2);
        CHECK(m.T(0, 0) == 0 && m.T(3, 0) == 3 && m.T(3, 1) == 4);
        check_tet_mesh("two_tets.mesh", m, 1.0);
    }

    // 3c. The same tets in the header-less, reference-less MEDIT variant of the authors'
    // Arm13K.mesh (no MeshVersionFormatted/Dimension, no per-record reference numbers).
    {
        const std::string mesh_path = out_dir + "two_tets_noref.mesh";
        {
            std::ofstream o(mesh_path);
            o << "Vertices\n5\n0 0 0\n1 0 0\n0 1 0\n0 0 1\n1 1 1\n";
            o << "Tetrahedra\n2\n1 2 3 4\n4 3 2 5\n";
        }
        cs::TetMesh m = cs::load_tet_mesh(mesh_path);
        CHECK(m.n_vertices() == 5 && m.n_tets() == 2);
        CHECK(m.T(0, 0) == 0 && m.T(3, 0) == 3 && m.T(3, 1) == 4);
        check_tet_mesh("two_tets_noref.mesh", m, 1.0);
    }
    {
        // Preferred: this checkout's own asset (asset/animal_well/fetch.sh). Fallback: the copy in
        // the main worktree, which is where the 71 MB file is normally kept (it is gitignored).
        std::string msh = asset + "animal_well/animal_well.msh";
        if (!fs::exists(msh)) msh = "/home/birdpeople/Github/contact_solver/asset/animal_well/animal_well.msh";
        if (!fs::exists(msh)) {
            std::printf("animal_well.msh not found: skipping (fetch with asset/animal_well/fetch.sh)\n");
        } else {
            double t0 = now_ms();
            cs::TetMesh m = cs::load_tet_mesh(msh);
            double t1 = now_ms();
            CHECK(m.n_vertices() == 432450);
            CHECK(m.n_tets() > 0);
            cs::orient_tets(m);
            double t2 = now_ms();
            cs::extract_surface(m);
            double t3 = now_ms();
            CHECK(surface_closed(m.F));
            CHECK(m.E.cols() * 2 == m.F.cols() * 3);
            const double vol = total_volume(m);
            CHECK(vol > 0);
            CHECK(near(surface_signed_volume(m.V, m.F), vol, 1e-6));
            std::printf("animal_well.msh: %d vertices, %d tets, surface %ld tris / %ld edges / %ld vertices; "
                        "load %.0f ms, orient %.0f ms, surface %.0f ms\n",
                        m.n_vertices(), m.n_tets(), long(m.F.cols()), long(m.E.cols()), long(m.surf_vertices.size()),
                        t1 - t0, t2 - t1, t3 - t2);
        }
    }

    // 4. TetGen writer + reader round trip on the cube, 1-based and 0-based.
    for (int base : {1, 0}) {
        const std::string stem = out_dir + "tetgen_cube_" + std::to_string(base);
        write_tetgen(cube, stem, base);
        cs::TetMesh m = cs::load_tet_mesh(stem + ".node");
        CHECK(m.n_vertices() == cube.n_vertices() && m.n_tets() == cube.n_tets());
        CHECK(m.V == cube.V);
        CHECK(m.T == cube.T);
        cs::TetMesh m2 = cs::load_tet_mesh(stem + ".ele");  // the .ele path is accepted too
        CHECK(m2.T == cube.T);
    }

    // 5. Placement: bbox recentering, scale, Euler XYZ order (X, then Y, then Z), translation.
    {
        Eigen::Matrix3Xd V(3, 1);
        cs::PlacementDesc p;
        V.col(0) = cs::Vec3(1, 0, 0);
        p.rotation_deg = cs::Vec3(0, 0, 90);
        cs::apply_placement(V, p);
        CHECK((V.col(0) - cs::Vec3(0, 1, 0)).norm() < 1e-12);
        V.col(0) = cs::Vec3(0, 1, 0);
        p.rotation_deg = cs::Vec3(90, 0, 0);
        cs::apply_placement(V, p);
        CHECK((V.col(0) - cs::Vec3(0, 0, 1)).norm() < 1e-12);
        V.col(0) = cs::Vec3(0, 1, 0);
        p.rotation_deg = cs::Vec3(90, 0, 90);  // Rx first: (0,0,1); then Rz: unchanged
        cs::apply_placement(V, p);
        CHECK((V.col(0) - cs::Vec3(0, 0, 1)).norm() < 1e-12);
        V.col(0) = cs::Vec3(1, 0, 0);
        p.rotation_deg = cs::Vec3(90, 90, 0);  // Rx: (1,0,0); Ry 90: (0,0,-1)
        cs::apply_placement(V, p);
        CHECK((V.col(0) - cs::Vec3(0, 0, -1)).norm() < 1e-12);

        Eigen::Matrix3Xd C = cube.V;
        cs::PlacementDesc q;
        q.move_to_origin = true;
        q.scale = cs::Vec3(2, 3, 4);
        q.translation = cs::Vec3(1, 2, 3);
        cs::apply_placement(C, q);
        const cs::Vec3 lo = C.rowwise().minCoeff(), hi = C.rowwise().maxCoeff();
        CHECK((0.5 * (lo + hi) - q.translation).norm() < 1e-12);
        const cs::Vec3 lo0 = cube.V.rowwise().minCoeff(), hi0 = cube.V.rowwise().maxCoeff();
        CHECK(((hi - lo) - q.scale.cwiseProduct(hi0 - lo0)).norm() < 1e-12);
    }

    // 6. Selection on the cube: bbox top slab, indices (deduplicated), all, out of range.
    {
        cs::SelectionDesc sel;
        sel.mode = cs::SelectionDesc::Mode::Bbox;
        sel.bbox_min = cs::Vec3(0, 1, 0);
        sel.bbox_max = cs::Vec3(1, 1, 1);
        const std::vector<int> top = cs::select_vertices(sel, cube.V);
        const double ymax = cube.V.row(1).maxCoeff();
        int expected = 0;
        for (int i = 0; i < cube.n_vertices(); ++i) expected += cube.V(1, i) == ymax;
        CHECK(!top.empty() && int(top.size()) == expected);
        for (int v : top) CHECK(cube.V(1, v) == ymax);

        sel.mode = cs::SelectionDesc::Mode::Indices;
        sel.indices = {3, 1, 1, 0};
        const std::vector<int> idx = cs::select_vertices(sel, cube.V);
        CHECK(idx == std::vector<int>({0, 1, 3}));
        sel.indices = {cube.n_vertices()};
        bool threw = false;
        try {
            cs::select_vertices(sel, cube.V);
        } catch (const std::runtime_error&) {
            threw = true;
        }
        CHECK(threw);
        sel.mode = cs::SelectionDesc::Mode::All;
        CHECK(int(cs::select_vertices(sel, cube.V).size()) == cube.n_vertices());
    }

    if (g_failures) {
        std::fprintf(stderr, "test_mesh_load: %d failure(s)\n", g_failures);
        return 1;
    }
    std::printf("test_mesh_load: OK\n");
    return 0;
}
