// The facade's header in a C++20 translation unit (S2 P15, section 8): S3's C++20 code includes src/air/air_facade.h.
#undef NDEBUG   // the Release preset defines NDEBUG; without this every assert below is compiled out
// Built as C++20 against the target air_facade (test/CMakeLists.txt, the test_air_facade* tests), whose usage requirements are
// the include directory src/air alone: air is linked PRIVATE, so neither Cirrus's include directories nor nlohmann json's are on
// this file's include path, and the header would not compile here if it reached one of their headers. This file includes
// air_facade.h and the standard library only; it checks the declarations of air::Air against S2 section 8 (in unevaluated
// contexts: no symbol of air_facade is referenced) and instantiates every struct of the API with its defaults and with C++20
// designated initializers, as S3's code and its mock air will. It calls nothing, so it uses no GPU.
#include "air_facade.h"
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <type_traits>

#if !((defined(_MSVC_LANG) && _MSVC_LANG >= 202002L) || __cplusplus >= 202002L)
#error "test_air_facade_cxx20 must be compiled as C++20"
#endif

using air::Air;

// S2 section 8's class: built from a SceneDesc (explicitly), not copyable, and its calls' signatures
static_assert(std::is_constructible_v<Air, const air::SceneDesc&> && !std::is_convertible_v<const air::SceneDesc&, Air>);
static_assert(!std::is_copy_constructible_v<Air> && !std::is_copy_assignable_v<Air> && !std::is_default_constructible_v<Air>);
static_assert(std::is_same_v<decltype(&Air::set_sheet), void (Air::*)(const air::SheetMesh&)>);
static_assert(std::is_same_v<decltype(&Air::initial_dt_cfl), double (Air::*)() const>);
// S7 section 9.2 (the plan's Task 10): begin_step is overloaded (the band's motion horizon h_band), so each signature is selected by a
// cast that compiles only when that overload exists (in sizeof: unevaluated, no symbol referenced)
static_assert(sizeof(static_cast<air::StepInfo (Air::*)(double, double, const air::SheetState&)>(&Air::begin_step)) > 0);
static_assert(sizeof(static_cast<air::StepInfo (Air::*)(double, double, const air::SheetState&, double)>(&Air::begin_step)) > 0);
// and the device calls (S7 section 9.2, P-R19, P-R22)
static_assert(std::is_same_v<decltype(&Air::walls_device), air::DeviceWallList (Air::*)() const>);
static_assert(std::is_same_v<decltype(&Air::robin_solve_device), void (Air::*)(const double*, const double*, double*, double*, double, int)>);
static_assert(std::is_same_v<decltype(&Air::warm_start_J_device), void (Air::*)(double*) const>);
static_assert(std::is_same_v<decltype(&Air::probe_device), void (Air::*)(double*)>);
static_assert(std::is_same_v<decltype(&Air::step_record_device), const void* (Air::*)() const>);
static_assert(std::is_same_v<decltype(&Air::step_record_bytes), std::size_t (Air::*)() const>);
static_assert(std::is_same_v<decltype(&Air::robin_sweep_words_device), const air::RobinSweepWords* (Air::*)() const>);
static_assert(std::is_same_v<decltype(&Air::record_solves), int (Air::*)(const void*, air::SolveInfo*, int) const>);
static_assert(std::is_same_v<decltype(&Air::step_limit_counts), air::StepLimitCounts (Air::*)() const>);   // S7 A15 (Task 11)
static_assert(std::is_same_v<decltype(&Air::walls), air::WallList (Air::*)() const>);
static_assert(std::is_same_v<decltype(&Air::components), int (Air::*)(air::Component*, int) const>);
static_assert(std::is_same_v<decltype(&Air::robin_solve), void (Air::*)(const double*, const double*, double*, double*, air::SolveInfo*)>);
static_assert(std::is_same_v<decltype(&Air::probe), void (Air::*)(double*)>);
static_assert(std::is_same_v<decltype(&Air::warm_start_J), void (Air::*)(double*) const>);
static_assert(std::is_same_v<decltype(&Air::flowmap_phase), int (Air::*)() const>);
static_assert(std::is_same_v<decltype(&Air::commit), air::CommitInfo (Air::*)(const double*, double*)>);
static_assert(std::is_same_v<decltype(&Air::snapshot), void (Air::*)()>);
static_assert(std::is_same_v<decltype(&Air::restore), void (Air::*)()>);
static_assert(std::is_same_v<decltype(&Air::discard), void (Air::*)()>);
static_assert(std::is_same_v<decltype(&Air::dump), void (Air::*)(const char*) const>);
static_assert(std::is_same_v<decltype(&Air::ledger_row), void (Air::*)(const char*) const>);

// the structs are plain data: aggregates, trivially copyable (S3 copies the wall list and its mock fills them)
template <class T> constexpr bool kPlain = std::is_aggregate_v<T> && std::is_trivially_copyable_v<T> && std::is_standard_layout_v<T>;
static_assert(kPlain<air::SceneDesc> && kPlain<air::SheetMesh> && kPlain<air::SheetState> && kPlain<air::Wall> && kPlain<air::WallList>);
static_assert(kPlain<air::Component> && kPlain<air::SolveInfo> && kPlain<air::StepInfo> && kPlain<air::CommitInfo>);
static_assert(kPlain<air::DeviceWallList> && kPlain<air::SolveSlot> && kPlain<air::RobinSweepWords>);   // S7 Task 10
static_assert(kPlain<air::StepLimitCounts>);                                                            // S7 Task 11
static_assert(std::is_same_v<decltype(air::SheetState::d_known), const uint8_t*> && std::is_same_v<decltype(air::Wall::pocket_side), int>);

int main() {
    // every struct with its defaults: zeros and null pointers
    const air::SceneDesc scene;
    const air::SheetMesh mesh;
    const air::SheetState state;
    const air::Wall wall;
    const air::WallList walls;
    const air::Component component;
    const air::SolveInfo solve;
    const air::StepInfo step;
    const air::CommitInfo commit;
    assert(scene.json_text == nullptr && mesh.n_vertices == 0 && mesh.n_triangles == 0 && mesh.triangles == nullptr);
    assert(state.d_x == nullptr && state.d_v == nullptr && state.d_known == nullptr);
    assert(wall.tile == 0 && wall.cell == 0 && wall.axis == 0 && wall.triangle == 0 && wall.b[0] == 0 && wall.b[1] == 0 && wall.b[2] == 0);
    assert(wall.tau == 0 && wall.area == 0 && wall.pocket_side == 0 && walls.n == 0 && walls.host_walls == nullptr);
    assert(component.cells == 0 && component.open == 0 && component.area_W == 0 && component.area_internal == 0 && component.Q == 0 &&
           component.mean_x == 0);
    assert(solve.iters == 0 && solve.residual == 0 && solve.converged == 0);
    assert(step.dx_band == 0 && step.n_leaf_cells == 0 && step.n_particles == 0 && step.n_band_tiles == 0 && step.n_walls == 0 &&
           step.n_components == 0 && step.n_pockets == 0);
    assert(commit.solve.iters == 0 && commit.dt_cfl == 0 && commit.leak_sum_m3 == 0 && commit.leak_max_m3 == 0);

    // C++20 designated initializers, in the order of S2 section 8's fields
    static const int triangle[3] = {0, 1, 2};
    static const char text[] = "{}";
    const air::SceneDesc scene20{.json_text = text};
    const air::SheetMesh mesh20{.n_vertices = 3, .n_triangles = 1, .triangles = triangle};
    const air::Wall wall20{.tile = 4, .cell = 511, .axis = 2, .triangle = 7, .b = {0.25, 0.25, 0.5}, .tau = -1, .area = 1.0 / 65536,
                           .pocket_side = 1};
    const air::WallList walls20{.n = 1, .host_walls = &wall20};
    const air::Component component20{.cells = 8, .open = 1, .area_W = 0, .area_internal = 2.0 / 65536, .Q = 0, .mean_x = 0};
    const air::CommitInfo commit20{.solve = {.iters = 15, .residual = 5e-7, .converged = 1}, .dt_cfl = 0.01};
    assert(scene20.json_text == text && mesh20.triangles[2] == 2 && walls20.host_walls->pocket_side == 1 && walls20.host_walls->b[2] == 0.5);
    assert(component20.open == 1 && commit20.solve.converged == 1 && commit20.leak_max_m3 == 0);
    std::puts("test_air_facade_cxx20: OK (air_facade.h compiles as C++20 without Cirrus's or json's include directories; S2 section 8's "
              "signatures; nine plain structs)");
    return 0;
}
