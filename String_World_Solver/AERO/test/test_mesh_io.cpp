// test_mesh_io: bgeo tet/tri writers re-read through HouGeoIO, the obj writer parsed back, and
// the CSV statistics writer. Files go to CS_TEST_OUTPUT_DIR.
#include <io/mesh_io.h>

#include <HouGeo.h>

#include <Eigen/Core>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#define CHECK(cond)                                                                            \
    do {                                                                                       \
        if (!(cond)) {                                                                         \
            std::fprintf(stderr, "CHECK failed at %s:%d: %s\n", __FILE__, __LINE__, #cond);   \
            return false;                                                                      \
        }                                                                                      \
    } while (0)

namespace {

const std::string kOutDir = std::string(CS_TEST_OUTPUT_DIR) + "mesh_io/";

// Positions written in float: compare with a float-relative tolerance.
bool near_float(double a, double b) { return std::abs(a - b) <= 1e-6 * std::max(1.0, std::abs(b)); }

Eigen::Matrix3Xd make_points()
{
    Eigen::Matrix3Xd V(3, 5);
    V.col(0) = Eigen::Vector3d(0, 0, 0);
    V.col(1) = Eigen::Vector3d(1.25, 0, 0);
    V.col(2) = Eigen::Vector3d(0, 1, 0.1);
    V.col(3) = Eigen::Vector3d(0, 0, 1);
    V.col(4) = Eigen::Vector3d(-0.3, 0.2, -1);
    return V;
}

std::vector<std::string> read_lines(const std::string& path)
{
    std::ifstream in(path);
    std::vector<std::string> lines;
    std::string line;
    while (std::getline(in, line)) lines.push_back(line);
    return lines;
}

bool test_bgeo_tets()
{
    const Eigen::Matrix3Xd V = make_points();
    Eigen::Matrix4Xi T(4, 2);
    T.col(0) << 0, 1, 2, 3;
    T.col(1) << 0, 2, 1, 4;
    Eigen::VectorXd mass(5);
    mass << 1.5, 2, 3, 4, 0;
    Eigen::Matrix3Xd vel(3, 5);
    for (int i = 0; i < 5; ++i) vel.col(i) = Eigen::Vector3d(0.5 * i, -i, 2.0 * i);

    const std::string path = kOutDir + "tets.bgeo";
    cs::write_bgeo_tets(path, V, T, {{"mass", mass}}, {{"v", vel}});
    CHECK(std::filesystem::exists(path));
    CHECK(std::filesystem::file_size(path) > 0);

    hou::HTetrahedra mesh;
    CHECK(hou::HouIO::ImportHouGeo(path, &mesh));
    Eigen::Matrix3Xd P;
    CHECK(mesh.GetPointAttributeT("P", &P));
    CHECK(P.cols() == 5 && P.rows() == 3);
    for (int i = 0; i < 5; ++i)
        for (int k = 0; k < 3; ++k) CHECK(near_float(P(k, i), V(k, i)));
    Eigen::Matrix4Xi Tr;
    CHECK(mesh.GetTetTopology(&Tr));
    CHECK(Tr.cols() == 2);
    CHECK(Tr == T);

    Eigen::VectorXd mass_r;
    CHECK(mesh.GetPointAttribute("mass", &mass_r));
    CHECK(mass_r.size() == 5);
    for (int i = 0; i < 5; ++i) CHECK(near_float(mass_r(i), mass(i)));
    Eigen::Matrix3Xd vel_r;
    CHECK(mesh.GetPointAttributeT("v", &vel_r));
    CHECK(vel_r.cols() == 5);
    for (int i = 0; i < 5; ++i)
        for (int k = 0; k < 3; ++k) CHECK(near_float(vel_r(k, i), vel(k, i)));
    Eigen::VectorXd none;
    CHECK(!mesh.GetPointAttribute("does_not_exist", &none));

    // no attributes at all
    const std::string bare = kOutDir + "tets_bare.bgeo";
    cs::write_bgeo_tets(bare, V, T);
    hou::HTetrahedra m2;
    CHECK(hou::HouIO::ImportHouGeo(bare, &m2));
    CHECK(m2.GetTetTopology(&Tr) && Tr == T);
    return true;
}

bool test_bgeo_tris()
{
    const Eigen::Matrix3Xd V = make_points();
    Eigen::Matrix3Xi F(3, 4);
    F.col(0) << 0, 1, 2;
    F.col(1) << 0, 3, 1;
    F.col(2) << 1, 3, 2;
    F.col(3) << 2, 3, 4;
    Eigen::VectorXd id(5);
    id << 0, 1, 2, 3, 4;

    const std::string path = kOutDir + "tris.bgeo";
    cs::write_bgeo_tris(path, V, F, {{"id", id}}, {{"x0", V}});
    CHECK(std::filesystem::exists(path));

    hou::HTriangleMesh mesh;
    CHECK(hou::HouIO::ImportHouGeo(path, &mesh));
    Eigen::Matrix3Xd P;
    CHECK(mesh.GetPointAttributeT("P", &P));
    CHECK(P.cols() == 5);
    for (int i = 0; i < 5; ++i)
        for (int k = 0; k < 3; ++k) CHECK(near_float(P(k, i), V(k, i)));
    Eigen::Matrix3Xi Fr;
    CHECK(mesh.GetTriangleTopology(&Fr));
    CHECK(Fr.cols() == 4);
    CHECK(Fr == F);
    Eigen::VectorXd id_r;
    CHECK(mesh.GetPointAttribute("id", &id_r));
    for (int i = 0; i < 5; ++i) CHECK(id_r(i) == double(i));
    Eigen::Matrix3Xd x0_r;
    CHECK(mesh.GetPointAttributeT("x0", &x0_r));
    for (int i = 0; i < 5; ++i)
        for (int k = 0; k < 3; ++k) CHECK(near_float(x0_r(k, i), V(k, i)));
    return true;
}

bool test_obj()
{
    const Eigen::Matrix3Xd V = make_points();
    Eigen::Matrix3Xi F(3, 3);
    F.col(0) << 0, 1, 2;
    F.col(1) << 0, 3, 1;
    F.col(2) << 2, 3, 4;
    const std::string path = kOutDir + "tris.obj";
    cs::write_obj_tris(path, V, F);

    // tiny parser: "v x y z" and "f a b c" (1-based)
    std::ifstream in(path);
    CHECK(in.good());
    std::vector<Eigen::Vector3d> verts;
    std::vector<Eigen::Vector3i> faces;
    std::string line;
    while (std::getline(in, line)) {
        std::istringstream ss(line);
        std::string tag;
        ss >> tag;
        if (tag == "v") {
            Eigen::Vector3d p;
            ss >> p.x() >> p.y() >> p.z();
            CHECK(!ss.fail());
            verts.push_back(p);
        } else if (tag == "f") {
            Eigen::Vector3i f;
            ss >> f.x() >> f.y() >> f.z();
            CHECK(!ss.fail());
            faces.push_back(f.array() - 1);
        } else {
            CHECK(false && "unexpected obj line");
        }
    }
    CHECK(verts.size() == 5 && faces.size() == 3);
    for (int i = 0; i < 5; ++i) CHECK(verts[i] == V.col(i));  // shortest round-trip text: exact
    for (int f = 0; f < 3; ++f) CHECK(faces[f] == F.col(f));

    // missing parent directories are created by the writer
    const std::string nested = kOutDir + "nested/deep/tris.obj";
    std::filesystem::remove_all(kOutDir + "nested");
    cs::write_obj_tris(nested, V, F);
    CHECK(std::filesystem::exists(nested));
    CHECK(read_lines(nested).size() == 8);
    return true;
}

bool test_csv()
{
    const std::string path = kOutDir + "stats.csv";
    cs::CsvWriter w;
    CHECK(!w.is_open());
    w.open(path, {"frame", "outer_iters", "alpha_min", "mu"});
    CHECK(w.is_open() && w.path() == path);
    w.row({0, 3, 0.5, 1e-3});
    w.row({1, 12, 0.25, 2.5e-3});
    w.flush();
    std::vector<std::string> lines = read_lines(path);
    CHECK(lines.size() == 3);
    CHECK(lines[0] == "frame,outer_iters,alpha_min,mu");
    CHECK(lines[1] == "0,3,0.5,0.001");
    CHECK(lines[2] == "1,12,0.25,0.0025");

    // flush makes rows visible without closing; a wrong-sized row is rejected and writes nothing
    w.row({2, 1, 0.125, 0});
    w.flush();
    lines = read_lines(path);
    CHECK(lines.size() == 4 && lines[3] == "2,1,0.125,0");
    bool caught = false;
    try {
        w.row({1, 2});
    } catch (const std::runtime_error&) {
        caught = true;
    }
    CHECK(caught);
    w.flush();
    CHECK(read_lines(path).size() == 4);

    // re-opening truncates and writes the header once
    w.open(path, {"a", "b"});
    w.row({7, 8});
    w.flush();
    lines = read_lines(path);
    CHECK(lines.size() == 2 && lines[0] == "a,b" && lines[1] == "7,8");

    // row before open throws
    cs::CsvWriter fresh;
    caught = false;
    try {
        fresh.row({1});
    } catch (const std::runtime_error&) {
        caught = true;
    }
    CHECK(caught);

    // move-assigning onto an open writer flushes its pending rows first (the defaulted assignment dropped them): final review, Task 17's N-3
    const std::string path2 = kOutDir + "stats_moved.csv";
    {
        cs::CsvWriter a, b;
        a.open(path, {"p", "q"});
        a.row({5, 6});   // pending, never flushed by hand
        b.open(path2, {"r"});
        b.row({9});
        a = std::move(b);
        lines = read_lines(path);
        CHECK(lines.size() == 2 && lines[0] == "p,q" && lines[1] == "5,6");
        CHECK(a.is_open() && a.path() == path2 && !b.is_open());
        a.row({10});
        a.flush();
        lines = read_lines(path2);
        CHECK(lines.size() == 3 && lines[1] == "9" && lines[2] == "10");
    }
    return true;
}

// S7 Task 17's fix round (its review's I-1): the writer's file holds whole rows only. N rows written and flushed, M more written (about
// 55 KB, far past an ofstream's buffer, which before the fix spilled part of them, and half a row, into the file between two flushes),
// then the process's "crash": the file read while those rows are still the writer's (a killed process never runs the destructor's
// flush) holds the header and the N rows, every one whole, and ends in a newline; the flush after it writes the M rows whole.
bool test_csv_crash()
{
    const std::string path = kOutDir + "crash.csv";
    std::vector<std::string> cols;
    for (int c = 0; c < 63; ++c) cols.push_back("c" + std::to_string(c));   // the coupled ledger's width
    auto values = [](int r) {
        std::vector<double> v(63);
        for (int c = 0; c < 63; ++c) v[size_t(c)] = (r + 1) * 1.234567890123457e-5 * (c + 1) + 1.0 / 3.0;   // 17 significant digits
        return v;
    };
    auto check_file = [&](size_t rows) {
        std::ifstream in(path, std::ios::binary);
        const std::string bytes((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        CHECK(!bytes.empty() && bytes.back() == '\n');
        const std::vector<std::string> lines = read_lines(path);
        CHECK(lines.size() == rows + 1);
        for (size_t k = 1; k < lines.size(); ++k) {
            size_t commas = 0;
            for (char ch : lines[k]) commas += ch == ',';
            CHECK(commas == 62);   // 63 fields: no row cut short
        }
        return true;
    };
    const int N = 5, M = 40;
    cs::CsvWriter* w = new cs::CsvWriter;   // released below, after the "crash" image is read
    w->open(path, cols);
    for (int r = 0; r < N; ++r) w->row(values(r));
    w->flush();
    for (int r = N; r < N + M; ++r) w->row(values(r));
    CHECK(check_file(size_t(N)));       // the crash image: N whole rows
    w->flush();
    CHECK(check_file(size_t(N + M)));   // the next flush: every row, whole
    delete w;
    std::printf("  crash image: %d whole rows after %d unflushed ones of %zu bytes each; %d after the flush\n", N, M,
                read_lines(path)[1].size() + 1, N + M);
    return true;
}

bool test_errors()
{
    const Eigen::Matrix3Xd V = make_points();
    Eigen::Matrix3Xi F(3, 1);
    F.col(0) << 0, 1, 5;  // vertex 5 does not exist
    bool caught = false;
    try {
        cs::write_bgeo_tris(kOutDir + "bad.bgeo", V, F);
    } catch (const std::runtime_error& e) {
        caught = true;
        std::printf("  rejected as expected: %s\n", e.what());
    }
    CHECK(caught);
    CHECK(!std::filesystem::exists(kOutDir + "bad.bgeo"));

    F.col(0) << 0, 1, 2;
    Eigen::VectorXd wrong(3);
    caught = false;
    try {
        cs::write_bgeo_tris(kOutDir + "bad.bgeo", V, F, {{"s", wrong}});
    } catch (const std::runtime_error&) {
        caught = true;
    }
    CHECK(caught);

    // an unwritable location is an exception, not a crash (HouGeoIO would terminate). A regular
    // file where a directory is needed cannot be written under on any platform; a "/proc/..."
    // path is unwritable only on Linux (on Windows it is a folder that can be created at the
    // root of the current drive).
    const std::string blocker = kOutDir + "not_a_directory";
    {
        std::ofstream f(blocker);
        f << "a file, not a directory\n";
        CHECK(bool(f));
    }
    caught = false;
    try {
        cs::write_bgeo_tris(blocker + "/x.bgeo", V, F);
    } catch (const std::runtime_error& e) {
        caught = true;
        std::printf("  rejected as expected: %s\n", e.what());
    }
    CHECK(caught);
    caught = false;
    try {
        cs::CsvWriter w;
        w.open(blocker + "/x.csv", {"a"});
    } catch (const std::runtime_error&) {
        caught = true;
    }
    CHECK(caught);
    return true;
}

}  // namespace

int main()
{
    try {
        std::filesystem::create_directories(kOutDir);
        struct {
            const char* name;
            bool (*fn)();
        } tests[] = {
            {"bgeo tets", test_bgeo_tets}, {"bgeo tris", test_bgeo_tris}, {"obj", test_obj},
            {"csv", test_csv},             {"csv crash", test_csv_crash}, {"errors", test_errors},
        };
        int failed = 0;
        for (const auto& t : tests) {
            const bool ok = t.fn();
            std::printf("[%s] %s\n", ok ? " OK " : "FAIL", t.name);
            if (!ok) ++failed;
        }
        if (failed) {
            std::printf("test_mesh_io: %d test(s) FAILED\n", failed);
            return 1;
        }
        std::printf("test_mesh_io: OK\n");
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "test_mesh_io: exception: %s\n", e.what());
        return 2;
    }
}
