// nfm_trace.cu: S7 phase 2 Task 10b, the silent-zero NFM samples' trace (a diagnostic build: -DAERO_NFM_TRACE=ON); without the option every
// function is empty and NfmTraceCompiled() false
#include "nfm_trace.h"
#include "FlowMap.h"
#include <algorithm>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <string>
#include <vector>

namespace air {
#ifdef AERO_NFM_TRACE
namespace {
NfmTraceState* g_state = nullptr;   // device
std::string g_dir;
int g_every = 39, g_capacity = 65536;
int g_begins = 0, g_collected_begin = 0;   // fill_row_from_record may run twice for a begin_step (read_step_record, finish_step): one row a begin
}  // namespace
bool NfmTraceCompiled() { return true; }
void NfmTraceArmFromEnv() {
    const char* dir = std::getenv("AERO_NFM_TRACE_OUT");
    if (dir == nullptr || g_state != nullptr) return;
    g_dir = dir;
    std::filesystem::create_directories(g_dir);
    if (const char* e = std::getenv("AERO_NFM_TRACE_EVERY")) g_every = std::max(1, std::atoi(e));
    if (const char* c = std::getenv("AERO_NFM_TRACE_CAP")) g_capacity = std::max(1, std::atoi(c));
    NfmTraceRecord* records = nullptr;
    cudaMalloc(&g_state, sizeof(NfmTraceState));
    cudaMalloc(&records, sizeof(NfmTraceRecord) * size_t(g_capacity));
    NfmTraceState h{};
    h.capacity = unsigned(g_capacity), h.records = records;
    cudaMemcpy(g_state, &h, sizeof h, cudaMemcpyHostToDevice);
    NfmTraceSetState(g_state);
    std::FILE* f = std::fopen((g_dir + "/nfm_trace_hist.csv").c_str(), "w");
    std::fprintf(f, "step,class,stage,face_level,count\n");
    std::fclose(f);
    f = std::fopen((g_dir + "/nfm_trace_steps.csv").c_str(), "w");
    std::fprintf(f, "step,unresolved_counter,traced,records,overflow\n");
    std::fclose(f);
    std::remove((g_dir + "/nfm_trace_records.bin").c_str());
}
void NfmTraceResetStep() {
    if (g_state == nullptr) return;
    ++g_begins;   // a replay after restore_snapshot repeats a step number but is a new begin
    cudaMemsetAsync(g_state, 0, offsetof(NfmTraceState, capacity), cudaStreamPerThread);   // hist, overflow, n_records
}
void NfmTraceCollect(int step, long long unresolved_counter) {
    if (g_state == nullptr || g_collected_begin == g_begins) return;
    g_collected_begin = g_begins;
    NfmTraceState h;
    cudaMemcpy(&h, g_state, sizeof h, cudaMemcpyDeviceToHost);   // a diagnostic: synchronous
    unsigned long long traced = 0;
    std::FILE* f = std::fopen((g_dir + "/nfm_trace_hist.csv").c_str(), "a");
    for (int c = 0; c < kNfmClasses; ++c)
        for (int s = 0; s < 4; ++s)
            for (int l = 0; l < 8; ++l)
                if (h.hist[c][s][l] != 0) {
                    std::fprintf(f, "%d,%d,%d,%d,%llu\n", step, c, s, l, h.hist[c][s][l]);
                    traced += h.hist[c][s][l];
                }
    std::fclose(f);
    const unsigned int n = h.n_records < h.capacity ? h.n_records : h.capacity;
    f = std::fopen((g_dir + "/nfm_trace_steps.csv").c_str(), "a");
    std::fprintf(f, "%d,%lld,%llu,%u,%llu\n", step, unresolved_counter, traced, n, h.overflow);
    std::fclose(f);
    if (step % g_every != 0 || n == 0) return;
    std::vector<NfmTraceRecord> records(n);
    cudaMemcpy(records.data(), h.records, sizeof(NfmTraceRecord) * n, cudaMemcpyDeviceToHost);
    f = std::fopen((g_dir + "/nfm_trace_records.bin").c_str(), "ab");
    const int header[2] = {step, int(n)};
    std::fwrite(header, sizeof(int), 2, f);
    std::fwrite(records.data(), sizeof(NfmTraceRecord), n, f);
    std::fclose(f);
}
#else
bool NfmTraceCompiled() { return false; }
void NfmTraceArmFromEnv() {}
void NfmTraceResetStep() {}
void NfmTraceCollect(int, long long) {}
#endif
}  // namespace air
