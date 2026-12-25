// S7 P5: the air's stage times from cudaEvents recorded on the air's stream at the stage boundaries, read after the step's final
// synchronisation (no synchronisation of their own). An interval includes the GPU's idle time while the host works: the stage's wall
// time as the stream sees it. set_sync(true) (logging.timing, for diagnosis) makes every record synchronise the device, as the
// CPU timers did. StageEvents holds Cirrus's step marks (FluidEuler::mStageEvents: the stages of adaptAndAdvect, the projection's
// solve, the whole step); IntervalEvents the air solver's intervals (AirSolver: the wall build, the labelling, each Robin solve, the
// probe, the commit, the two gauge passes), several of a kind per step, summed. The CUDA runtime only, no Cirrus header: FluidEuler.h
// (C++17) and air_solver.cu include it.
#pragma once
#include "air_step_record.h"   // kMaxRobinSolves: the intervals' pool (S7 phase 2 Task 10; the standard library only)
#include <cuda_runtime.h>
#include <vector>

namespace air {

enum StageMark : int { kStageStart = 0, kStageReseed, kStageImpulse, kStageParticles, kStageAdapt, kStageP2G, kStageNfm,
                       kStageSolveStart, kStageSolveEnd, kStageAdvanceStart, kStageAdvanceEnd, kNumStageMarks };

class StageEvents {
public:
    StageEvents() {
        for (cudaEvent_t& e : ev_) cudaEventCreate(&e);
    }
    ~StageEvents() {
        for (cudaEvent_t& e : ev_) cudaEventDestroy(e);
    }
    StageEvents(const StageEvents&) = delete;
    StageEvents& operator=(const StageEvents&) = delete;
    void record(StageMark m) {
        cudaEventRecord(ev_[m], cudaStreamPerThread);
        recorded_[m] = true;
        if (sync_) cudaDeviceSynchronize();
    }
    void clear() {
        for (bool& r : recorded_) r = false;
    }
    float ms(StageMark a, StageMark b) const {   // 0 when either mark was not recorded since clear(), or either is not complete yet
        float t = 0.f;
        if (recorded_[a] && recorded_[b] && cudaEventElapsedTime(&t, ev_[a], ev_[b]) != cudaSuccess) {
            (void)cudaGetLastError();
            t = 0.f;
        }
        return t;
    }
    // ms(a, b) after waiting for b (a synchronisation: the debug-level log lines only, AIR_DEBUG_LOG)
    float wait_ms(StageMark a, StageMark b) const {
        if (recorded_[b]) cudaEventSynchronize(ev_[b]);
        return ms(a, b);
    }
    void set_sync(bool on) { sync_ = on; }

private:
    cudaEvent_t ev_[kNumStageMarks];
    bool recorded_[kNumStageMarks] = {};
    bool sync_ = false;
};

class IntervalEvents {
public:
    enum Kind : int { kWalls = 0, kComponents, kRobin, kProbe, kCommit, kGaugeWall, kGaugeCell, kNumKinds };
    // S7 phase 2 Task 10 (the final review's Minor 6, P-RB21): a step opens its Robin solves' intervals (at most kMaxRobinSolves) and
    // a few more (the walls twice, the components, the two gauge passes, the probe, the commit): the pool holds them all
    explicit IntervalEvents(int capacity = kMaxRobinSolves + 16) : begin_(capacity), end_(capacity), kind_(capacity, -1) {
        for (int i = 0; i < capacity; ++i) {
            cudaEventCreate(&begin_[i]);
            cudaEventCreate(&end_[i]);
        }
    }
    ~IntervalEvents() {
        for (size_t i = 0; i < begin_.size(); ++i) {
            cudaEventDestroy(begin_[i]);
            cudaEventDestroy(end_[i]);
        }
    }
    IntervalEvents(const IntervalEvents&) = delete;
    IntervalEvents& operator=(const IntervalEvents&) = delete;
    // S7 phase 2 Task 5b: an interval's two events on stream (the air's per-thread stream by default; the probe's own stream under
    // acceleration.probe_stream: then its time is the probe's on that stream, and the step's end reads it after the probe's join)
    int open(Kind k, cudaStream_t stream = cudaStreamPerThread) {   // -1 when the pool is used up: that interval is not timed (logged once by the caller)
        if (used_ >= int(begin_.size())) return -1;
        const int s = used_++;
        kind_[size_t(s)] = k;
        closed_.resize(size_t(used_), false);
        closed_[size_t(s)] = false;
        cudaEventRecord(begin_[size_t(s)], stream);
        if (sync_) cudaDeviceSynchronize();
        return s;
    }
    void close(int s, cudaStream_t stream = cudaStreamPerThread) {
        if (s < 0) return;
        cudaEventRecord(end_[size_t(s)], stream);
        closed_[size_t(s)] = true;
        if (sync_) cudaDeviceSynchronize();
    }
    void clear() {
        used_ = 0;
        closed_.clear();
    }
    double ms(Kind k) const {   // the sum over the closed intervals of kind k (0 when there is none or one is not complete yet)
        double sum = 0.0;
        for (int s = 0; s < used_; ++s) {
            if (kind_[size_t(s)] != k || !closed_[size_t(s)]) continue;
            float t = 0.f;
            if (cudaEventElapsedTime(&t, begin_[size_t(s)], end_[size_t(s)]) != cudaSuccess) {
                (void)cudaGetLastError();
                t = 0.f;
            }
            sum += t;
        }
        return sum;
    }
    void set_sync(bool on) { sync_ = on; }

private:
    std::vector<cudaEvent_t> begin_, end_;
    std::vector<int> kind_;
    std::vector<bool> closed_;
    int used_ = 0;
    bool sync_ = false;
};

}  // namespace air
