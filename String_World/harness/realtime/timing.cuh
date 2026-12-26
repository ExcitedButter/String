#pragma once
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cuda_runtime.h>
#include <vector>

inline void check(cudaError_t code) {
    if (code != cudaSuccess) {
        fprintf(stderr, "CUDA: %s\n", cudaGetErrorString(code));
        exit(2);
    }
}

template <class T> T *device(size_t n, const T *src = nullptr) {
    T *p;
    check(cudaMalloc(&p, n * sizeof(T)));
    if (src)
        check(cudaMemcpy(p, src, n * sizeof(T), cudaMemcpyHostToDevice));
    else
        check(cudaMemset(p, 0, n * sizeof(T)));
    return p;
}

template <class T> T *read_device(size_t n) {
    std::vector<T> src(n);
    if (fread(src.data(), sizeof(T), n, stdin) != n) {
        fprintf(stderr, "Incomplete input\n");
        exit(2);
    }
    return device(n, src.data());
}

template <class T> void write_device(T *src, size_t n) {
    std::vector<T> dst(n);
    check(cudaMemcpy(dst.data(), src, n * sizeof(T), cudaMemcpyDeviceToHost));
    if (fwrite(dst.data(), sizeof(T), n, stdout) != n)
        exit(2);
}

// Capture one group of steps. Upload the graph before advancing the clock.
// Count all steps up to and including the first one reaching each boundary.
template <class Step> void measure(int hz, int steps, int group, Step step) {
    cudaStream_t stream;
    cudaGraph_t graph;
    cudaGraphExec_t exec;
    check(cudaStreamCreate(&stream));
    check(cudaStreamBeginCapture(stream, cudaStreamCaptureModeGlobal));
    step(stream);
    check(cudaGetLastError());
    check(cudaStreamEndCapture(stream, &graph));
    check(cudaGraphInstantiate(&exec, graph, 0));
    check(cudaGraphUpload(exec, stream));
    check(cudaStreamSynchronize(stream));
    int done = 0;
    using Clock = std::chrono::steady_clock;
    std::vector<double> times;
    while (done < steps) {
        int boundary = ((int(times.size()) + 1) * hz + 29) / 30;
        int end = std::min(steps, boundary);
        if ((end - done) % group != 0)
            exit(2);
        auto start = Clock::now();
        while (done < end) {
            check(cudaGraphLaunch(exec, stream));
            done += group;
        }
        check(cudaStreamSynchronize(stream));
        times.push_back(std::chrono::duration<double, std::milli>(Clock::now() - start).count());
    }
    if (fwrite(times.data(), sizeof(double), times.size(), stdout) != times.size())
        exit(2);
    check(cudaGraphExecDestroy(exec));
    check(cudaGraphDestroy(graph));
    check(cudaStreamDestroy(stream));
}
