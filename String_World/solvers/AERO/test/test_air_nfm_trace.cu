// S7 phase 2 Task 10b: the silent-zero NFM trace (a diagnostic build). In the default build: exit 77 (ctest's skip, test/CMakeLists.txt:85-86).
// In the trace build: 5 steps of v6b's air moving (air_test_scenes.h, P-R12) with AERO_NFM_TRACE_OUT set: every step's traced samples equal
// A15's counter of unresolved samples (the trace sees each one), the class shares printed
#undef NDEBUG
#include "Common.h"
#include "air_solver.h"
#include "air_test_scenes.h"
#include "nfm_trace.h"
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>
#include <string>

int main() {
    if (!air::NfmTraceCompiled()) {
        std::printf("test_air_nfm_trace: the default build (AERO_NFM_TRACE off): skipped\n");
        return 77;
    }
    const std::string dir = air_test::OutputDir("nfm_trace");
    _putenv_s("AERO_NFM_TRACE_OUT", dir.c_str());
    air::AirSolver s(air_test::V6bAirMoving());
    for (int k = 0; k < 5; ++k) (void)s.step_prescribed(k * 2.5e-4, 2.5e-4);
    std::ifstream in(dir + "/nfm_trace_steps.csv");
    std::string line;
    std::getline(in, line);   // the header
    int rows = 0;
    long long total = 0;
    std::map<int, long long> traced_by_step;
    while (std::getline(in, line)) {
        std::stringstream ss(line);
        std::string step, counter, traced;
        std::getline(ss, step, ','), std::getline(ss, counter, ','), std::getline(ss, traced, ',');
        assert(std::stoll(counter) == std::stoll(traced));
        total += std::stoll(traced), ++rows;
        if (std::stoll(traced) != 0) traced_by_step[std::stoi(step)] = std::stoll(traced);
    }
    assert(rows == 5);
    // the class level: each step's rows of nfm_trace_hist.csv (step,class,stage,face_level,count) sum to the steps file's traced count
    std::ifstream hist(dir + "/nfm_trace_hist.csv");
    std::getline(hist, line);   // the header
    std::map<int, long long> hist_by_step;
    while (std::getline(hist, line)) {
        std::stringstream ss(line);
        std::string step, cls, stage, level, count;
        std::getline(ss, step, ','), std::getline(ss, cls, ','), std::getline(ss, stage, ','), std::getline(ss, level, ','), std::getline(ss, count, ',');
        assert(std::stoi(cls) >= 0 && std::stoi(cls) < 5);
        hist_by_step[std::stoi(step)] += std::stoll(count);
    }
    assert(hist_by_step == traced_by_step);
    std::printf("test_air_nfm_trace: 5 steps, %lld unresolved samples traced, each step's equal to the counter\ntest_air_nfm_trace: OK\n", total);
    return 0;
}
