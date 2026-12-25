// test_device_buffer: DeviceArray / DeviceVar semantics, the CUDA check macros and ScopedTimer.
#include <core/cuda_check.h>
#include <core/device_buffer.cuh>
#include <core/log.h>
#include <core/timer.h>
#include <core/typedef.cuh>

#include <cstdio>
#include <numeric>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#define CHECK(cond)                                                                            \
    do {                                                                                       \
        if (!(cond)) {                                                                         \
            std::fprintf(stderr, "CHECK failed at %s:%d: %s\n", __FILE__, __LINE__, #cond);   \
            return false;                                                                      \
        }                                                                                      \
    } while (0)

namespace {

__global__ void k_scale(cs::real* p, int n, cs::real s)
{
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i < n) p[i] *= s;
}

__global__ void k_sum(const int* p, int n, int* out)
{
    // single block reduction, enough for the test sizes
    __shared__ int acc[256];
    int s = 0;
    for (int i = threadIdx.x; i < n; i += blockDim.x) s += p[i];
    acc[threadIdx.x] = s;
    __syncthreads();
    for (int w = 128; w > 0; w >>= 1) {
        if (threadIdx.x < w) acc[threadIdx.x] += acc[threadIdx.x + w];
        __syncthreads();
    }
    if (threadIdx.x == 0) *out = acc[0];
}

bool test_resize_semantics()
{
    cs::DeviceArray<int> a;
    CHECK(a.size() == 0 && a.capacity() == 0 && a.data() == nullptr && a.empty());

    a.resize(100);
    CHECK(a.size() == 100 && a.capacity() == 100 && a.data() != nullptr);
    const int* p100 = a.data();

    // shrinking keeps the allocation
    a.resize(10);
    CHECK(a.size() == 10 && a.capacity() == 100 && a.data() == p100);

    // growing within capacity keeps the allocation
    a.resize(100);
    CHECK(a.size() == 100 && a.capacity() == 100 && a.data() == p100);

    // exact growth beyond capacity
    a.resize(150);
    CHECK(a.size() == 150 && a.capacity() == 150);

    // resize with keep_contents preserves the prefix
    std::vector<int> h(150);
    std::iota(h.begin(), h.end(), 0);
    a.upload(h);
    a.resize(300, true);
    CHECK(a.size() == 300 && a.capacity() == 300);
    std::vector<int> back;
    a.download(back);
    CHECK(back.size() == 300);
    for (int i = 0; i < 150; ++i) CHECK(back[i] == i);

    // loose_resize: x1.5 growth, contents kept, never shrinks
    cs::DeviceArray<int> b;
    b.loose_resize(100);
    CHECK(b.size() == 100 && b.capacity() >= 100);
    b.upload(h.data(), 100);
    const std::size_t cap0 = b.capacity();
    b.loose_resize(50);
    CHECK(b.size() == 50 && b.capacity() == cap0);
    b.loose_resize(cap0 + 1);
    CHECK(b.size() == cap0 + 1);
    CHECK(b.capacity() >= cap0 + cap0 / 2);  // geometric growth
    b.download(back);
    for (int i = 0; i < 50; ++i) CHECK(back[i] == i);  // the prefix survived the reallocation
    const std::size_t cap1 = b.capacity();
    b.loose_resize(cap1 * 4);  // a jump larger than x1.5 lands exactly on the request
    CHECK(b.size() == cap1 * 4 && b.capacity() == cap1 * 4);

    // reserve keeps size and contents
    cs::DeviceArray<int> c(h);
    c.reserve(1000);
    CHECK(c.size() == 150 && c.capacity() == 1000);
    c.download(back);
    for (int i = 0; i < 150; ++i) CHECK(back[i] == i);
    c.reserve(10);
    CHECK(c.capacity() == 1000);

    // move semantics
    const int* pc = c.data();
    cs::DeviceArray<int> d(std::move(c));
    CHECK(d.data() == pc && d.size() == 150 && c.data() == nullptr && c.size() == 0 && c.capacity() == 0);
    cs::DeviceArray<int> e;
    e = std::move(d);
    CHECK(e.data() == pc && e.size() == 150 && d.data() == nullptr);

    // release
    e.release();
    CHECK(e.size() == 0 && e.capacity() == 0 && e.data() == nullptr);
    return true;
}

bool test_fill_upload_download()
{
    const int n = 100003;  // not a multiple of the block size
    cs::DeviceArray<cs::real> a(n);
    a.fill(cs::real(2.5));
    std::vector<cs::real> h;
    a.download(h);
    CHECK(h.size() == std::size_t(n));
    for (int i = 0; i < n; ++i) CHECK(h[i] == cs::real(2.5));

    k_scale<<<(n + 255) / 256, 256>>>(a.data(), n, cs::real(2));
    CS_CUDA_KERNEL_CHECK();
    a.download(h);
    for (int i = 0; i < n; ++i) CHECK(h[i] == cs::real(5));

    a.zero();
    a.download(h);
    for (int i = 0; i < n; ++i) CHECK(h[i] == cs::real(0));

    // upload / download round trip with a struct type and the copy_from path
    std::vector<cs::real3> v(1000);
    for (int i = 0; i < 1000; ++i) v[i] = cs::make_real3(cs::real(i), cs::real(-i), cs::real(0.5) * cs::real(i));
    cs::DeviceArray<cs::real3> dv;
    dv.upload(v);
    CHECK(dv.size() == 1000);
    cs::DeviceArray<cs::real3> dw;
    dw.copy_from(dv);
    CHECK(dw.size() == 1000);
    std::vector<cs::real3> w = dw.download();
    for (int i = 0; i < 1000; ++i) CHECK(w[i].x == v[i].x && w[i].y == v[i].y && w[i].z == v[i].z);

    // fill of a vector type (kernel with a by-value struct argument)
    dw.fill(cs::make_real3(cs::real(1), cs::real(2), cs::real(3)));
    dw.download(w);
    for (int i = 0; i < 1000; ++i) CHECK(w[i].x == cs::real(1) && w[i].y == cs::real(2) && w[i].z == cs::real(3));

    // empty buffers are no-ops everywhere
    cs::DeviceArray<int> empty;
    empty.zero();
    empty.fill(1);
    std::vector<int> e;
    empty.download(e);
    CHECK(e.empty());
    empty.upload(e);
    CHECK(empty.size() == 0);
    return true;
}

bool test_device_var()
{
    cs::DeviceVar<int> total;
    total.zero();
    CHECK(total.get() == 0);
    total.set(42);
    CHECK(total.get() == 42);

    std::vector<int> h(5000);
    std::iota(h.begin(), h.end(), 1);
    cs::DeviceArray<int> d(h);
    k_sum<<<1, 256>>>(d.data(), int(h.size()), total.data());
    CS_CUDA_KERNEL_CHECK();
    CHECK(total.get() == 5000 * 5001 / 2);

    cs::DeviceVar<cs::real3> v3(cs::make_real3(cs::real(1), cs::real(2), cs::real(3)));
    const cs::real3 got = v3.get();
    CHECK(got.x == cs::real(1) && got.y == cs::real(2) && got.z == cs::real(3));

    cs::DeviceVar<int> moved(std::move(total));
    CHECK(moved.get() == 5000 * 5001 / 2 && total.data() == nullptr);
    return true;
}

bool test_check_macro()
{
    // a deliberate runtime error: invalid copy arguments
    bool caught = false;
    try {
        int dummy = 0;
        CS_CUDA_CHECK(cudaMemcpy(&dummy, nullptr, 16, cudaMemcpyDeviceToHost));
    } catch (const cs::cuda_error& e) {
        caught = true;
        const std::string what = e.what();
        CHECK(e.code() != cudaSuccess);
        CHECK(what.find("cudaMemcpy") != std::string::npos);
        CHECK(what.find("test_device_buffer.cu") != std::string::npos);
        CHECK(what.find(cudaGetErrorString(e.code())) != std::string::npos);
        std::printf("  caught as expected: %s\n", e.what());
    }
    CHECK(caught);
    // cuda_error is a std::runtime_error
    caught = false;
    try {
        CS_CUDA_CHECK(cudaMemset(nullptr, 0, 16));
    } catch (const std::runtime_error&) {
        caught = true;
    }
    CHECK(caught);
    // the error is not sticky: the device is still usable
    (void)cudaGetLastError();
    cs::DeviceArray<int> a(16);
    a.fill(7);
    CHECK(a.download()[15] == 7);

    // a launch failure (too many threads per block) surfaces through CS_CUDA_KERNEL_CHECK
    caught = false;
    try {
        k_scale<<<1, 4096>>>(nullptr, 0, cs::real(1));
        CS_CUDA_KERNEL_CHECK();
    } catch (const cs::cuda_error& e) {
        caught = true;
        std::printf("  caught as expected: %s\n", e.what());
    }
    CHECK(caught);
    (void)cudaGetLastError();
    CS_CUDA_CHECK(cudaDeviceSynchronize());
    return true;
}

bool test_scoped_timer()
{
    cs::TimerRegistry::reset();
    CHECK(cs::TimerRegistry::report().empty());

    for (int i = 0; i < 3; ++i) {
        cs::ScopedTimer t("sleep");
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    double manual_ms = 0.0;
    {
        cs::ScopedTimer t("manual");
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        const double ms = t.stop();
        manual_ms = ms;
        CHECK(ms >= 1.5);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));  // not counted after stop()
        CHECK(t.elapsed_ms() == ms);
    }
    {
        // device-synchronising timer around a kernel
        cs::DeviceArray<cs::real> a(1 << 20);
        a.fill(cs::real(1));
        cs::ScopedTimer t("kernel", true);
        for (int r = 0; r < 10; ++r) k_scale<<<(a.size() + 255) / 256, 256>>>(a.data(), int(a.size()), cs::real(1.0001));
        CS_CUDA_KERNEL_CHECK();
    }

    const auto rep = cs::TimerRegistry::report();
    CHECK(rep.size() == 3);
    CHECK(rep.at("sleep").count == 3);
    CHECK(rep.at("sleep").total_ms >= 3 * 4.5);
    CHECK(rep.at("sleep").total_ms < 3000.0);
    CHECK(rep.at("manual").count == 1);
    // The registry holds exactly what stop() returned, so the 5 ms slept after stop() is not in it.
    // (A wall-clock window such as "< 5.0" assumes a 2 ms sleep ends within 3 ms of its target; with
    // MSVC's std::this_thread::sleep_for it takes 15-17 ms, one default Windows scheduler tick.)
    CHECK(rep.at("manual").total_ms >= 1.5 && rep.at("manual").total_ms == manual_ms);
    CHECK(rep.at("kernel").count == 1);
    CHECK(rep.at("kernel").total_ms > 0.0);
    CHECK(cs::TimerRegistry::total_ms("sleep") == rep.at("sleep").total_ms);
    CHECK(cs::TimerRegistry::count("nope") == 0);

    const std::string table = cs::TimerRegistry::to_string();
    CHECK(table.find("sleep") != std::string::npos);
    CHECK(table.find("kernel") != std::string::npos);
    std::printf("%s", table.c_str());

    cs::TimerRegistry::reset();
    CHECK(cs::TimerRegistry::report().empty());
    return true;
}

bool test_log()
{
    cs::set_log_level("debug");
    cs::log().debug("log wrapper works ({} = {})", "real", sizeof(cs::real) == 8 ? "double" : "float");
    cs::set_log_level("info");
    bool caught = false;
    try {
        cs::set_log_level("loud");
    } catch (const std::invalid_argument&) {
        caught = true;
    }
    CHECK(caught);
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
            {"resize semantics", test_resize_semantics}, {"fill/upload/download", test_fill_upload_download},
            {"DeviceVar", test_device_var},              {"check macros", test_check_macro},
            {"ScopedTimer", test_scoped_timer},          {"log", test_log},
        };
        int failed = 0;
        for (const auto& t : tests) {
            const bool ok = t.fn();
            std::printf("[%s] %s\n", ok ? " OK " : "FAIL", t.name);
            if (!ok) ++failed;
        }
        if (failed) {
            std::printf("test_device_buffer: %d test(s) FAILED\n", failed);
            return 1;
        }
        std::printf("test_device_buffer: OK\n");
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "test_device_buffer: exception: %s\n", e.what());
        return 2;
    }
}
