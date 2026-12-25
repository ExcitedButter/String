#pragma once
// cs::DeviceSpan<T>: an owning, move-only array in device memory (cudaMalloc / cudaFree), uninitialized, with data() and size().
// It replaces cuda-api-wrappers' cuda::unique_span in typedef.cuh's DBuffer and in buffer2d.cuh: the wrappers (v0.8.2-b1 and
// v0.8.2) keep a namespace cuda::event that CUDA 13's libcu++ (CCCL 3.4, <cuda/__event/event.h>) now shadows with a class of the
// same name, so no translation unit that includes both thrust and the wrappers compiles under CUDA 13; those two headers were the
// tree's only use of the wrappers (S7, 2026-10-22). cs::DeviceArena (device_arena.cuh, S7 Task 12) is the solver's own allocator;
// this type is for the two headers above and nothing else.
#include <cuda_runtime.h>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <utility>

namespace cs {

template <typename T>
class DeviceSpan {
public:
    DeviceSpan() = default;
    explicit DeviceSpan(std::size_t n) : size_(n) {
        if (n == 0) return;
        const cudaError_t e = cudaMalloc(reinterpret_cast<void**>(&data_), n * sizeof(T));
        if (e != cudaSuccess) {
            data_ = nullptr;
            size_ = 0;
            throw std::runtime_error(std::string("DeviceSpan: cudaMalloc failed: ") + cudaGetErrorString(e));
        }
    }
    ~DeviceSpan() { release(); }
    DeviceSpan(const DeviceSpan&) = delete;
    DeviceSpan& operator=(const DeviceSpan&) = delete;
    DeviceSpan(DeviceSpan&& o) noexcept : data_(o.data_), size_(o.size_) {
        o.data_ = nullptr;
        o.size_ = 0;
    }
    DeviceSpan& operator=(DeviceSpan&& o) noexcept {
        if (this != &o) {
            release();
            data_ = o.data_;
            size_ = o.size_;
            o.data_ = nullptr;
            o.size_ = 0;
        }
        return *this;
    }
    T* data() const noexcept { return data_; }
    std::size_t size() const noexcept { return size_; }
    bool empty() const noexcept { return size_ == 0; }

private:
    void release() noexcept {
        if (data_) (void)cudaFree(data_);
        data_ = nullptr;
        size_ = 0;
    }
    T* data_ = nullptr;
    std::size_t size_ = 0;
};

// host <-> device byte copies for the spans (cudaMemcpyDefault: the kind from the pointers), throwing on an error
inline void device_copy_bytes(void* dst, const void* src, std::size_t bytes) {
    if (bytes == 0) return;
    const cudaError_t e = cudaMemcpy(dst, src, bytes, cudaMemcpyDefault);
    if (e != cudaSuccess) throw std::runtime_error(std::string("DeviceSpan: cudaMemcpy failed: ") + cudaGetErrorString(e));
}

}  // namespace cs
