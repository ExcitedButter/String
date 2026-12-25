#pragma once
// S7 section 4.5: aero_run --api-counts subscribes a CUPTI runtime-API callback that counts the kernel launch calls, the graph
// launches, the synchronisations (cudaDeviceSynchronize, cudaStreamSynchronize, cudaEventSynchronize, the synchronous cudaMemcpy and
// cudaMemset) and the allocations (cudaMalloc, cudaFree, cudaMallocHost, cudaFreeHost, cudaMallocAsync, cudaFreeAsync), each with its
// per-thread-stream variant (the air compiles with --default-stream per-thread from Task 4). A callback costs about 0.1-0.3 us: the
// counters run in a separate short run, never in a timed one. take() is per step: the first row (step 0) also holds the scene's setup
// since the subscription and the second is a warm-up (their counts are not a step's); calls between steps (output writes) go to the
// next step. Not counted, by section 4.5's choice: cudaMallocPitch, cudaMalloc3D, cudaHostAlloc, cudaMallocManaged, cudaMemcpy2D and
// cudaMemcpyToSymbol (Thrust and CUB allocate through cudaMalloc).
namespace s7 {

struct ApiCounts {
    long long launches = 0, graph_launches = 0, syncs = 0, allocs = 0;
};

class ApiCounter {
public:
    ApiCounter();    // subscribes; throws std::runtime_error with CUPTI's message when it cannot
    ~ApiCounter();   // unsubscribes
    ApiCounter(const ApiCounter&) = delete;
    ApiCounter& operator=(const ApiCounter&) = delete;
    ApiCounts take();   // the counts since the last take (or since the subscription)

private:
    void* subscriber_ = nullptr;
};

}  // namespace s7
