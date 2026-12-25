// air_arena.cu - see air_arena.h.
#include "air_arena.h"
#include "air_graph.h"   // air::CaptureStream (S7 P4: the growth inside a captured region refused)
#include <cstdio>
#include <cstdlib>
#include <map>
#include <new>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace air {

namespace {

constexpr size_t kSlack = size_t(1) << 20;   // a cached block serves a request of at least (its size - 1 MB) / 2

struct Cache {
    std::multimap<size_t, char*> free;            // size -> block
    std::unordered_map<char*, size_t> used;       // block -> size
    std::vector<std::pair<void*, size_t>> slots;  // raw(): per slot
    long long growths = 0;
    uint64_t epoch = 0;                           // the raw slots' growths and releases (S7 P4)
};
Cache& C() {
    static Cache c;
    return c;
}

GrowthTally& Tally() {
    static GrowthTally t;
    return t;
}

bool DebugLog() {
    static const bool on = std::getenv("AIR_DEBUG_LOG") != nullptr;
    return on;
}

// the size a growth allocates for a request of n bytes: a quarter more, rounded up to 256 bytes
size_t Grown(size_t n) { return (n + n / 4 + 255) / 256 * 256; }

// cudaFree of a block the arena gives up: it waits for the device first, so the block has no queued user. Its error (an earlier
// kernel's, which cudaFree returns after its synchronisation, or its own) is not thrown here - a destructor path may call this - but
// logged, and left for the next launch check, which reports a sticky error
void Free(void* p, const char* what) {
    const cudaError_t err = cudaFree(p);
    if (err != cudaSuccess) std::fprintf(stderr, "[air arena] cudaFree of %s: %s\n", what, cudaGetErrorString(err));
}

[[noreturn]] void ThrowOutOfMemory(size_t bytes, cudaError_t err, const char* what) {
    (void)cudaGetLastError();   // a failed cudaMalloc's error is not sticky: cleared, carried in the exception
    throw CudaBadAlloc(std::string("air arena: cudaMalloc of ") + std::to_string(bytes) + " bytes for " + what + ": " + cudaGetErrorString(err));
}

}  // namespace

namespace {

// S7 Task 8: the notes NoteGrowth logs, the last kMaxNotes kept (a growth is rare: E4's 2 frames note a few dozen)
constexpr size_t kMaxNotes = 4096;
struct Notes {
    std::vector<GrowthNote> kept;
    long long dropped = 0;
};
Notes& TheNotes() {
    static Notes n;
    return n;
}

}  // namespace

void NoteGrowth(const char* site, size_t bytes, int calls) {
    GrowthTally& t = Tally();
    ++t.growths;
    t.calls += calls;
    t.bytes += (long long)bytes;
    Notes& n = TheNotes();
    if (n.kept.size() == kMaxNotes) n.kept.erase(n.kept.begin()), ++n.dropped;
    n.kept.push_back(GrowthNote{site, bytes, calls});
    if (DebugLog()) std::fprintf(stderr, "[air growth] %s: %zu bytes, %d allocation calls (growth %lld)\n", site, bytes, calls, t.growths);
}

GrowthTally Growths() { return Tally(); }

std::vector<GrowthNote> GrowthNotes() { return TheNotes().kept; }

long long GrowthNotesDropped() { return TheNotes().dropped; }

char* DeviceArena::allocate(std::ptrdiff_t bytes) {
    Cache& c = C();
    const size_t n = bytes > 0 ? size_t(bytes) : size_t(1);
    auto it = c.free.lower_bound(n);
    if (it != c.free.end() && it->first <= 2 * n + kSlack) {   // a cached block not more than twice the size (plus 1 MB)
        char* p = it->second;
        const size_t s = it->first;
        c.free.erase(it);
        c.used[p] = s;
        return p;
    }
    // a growth: the cached free blocks of the size class this request outgrew, [n/2, n), go back first (a call whose size crept up
    // since its block was cached would otherwise leave one block per step behind). cudaFree waits for the device, so a block whose
    // last user is still queued is not freed under it
    int calls = 1;
    for (auto f = c.free.lower_bound(n / 2); f != c.free.end() && f->first < n;) {
        Free(f->second, "a cached block");
        f = c.free.erase(f);
        ++calls;
    }
    const size_t grown = Grown(n);
    char* p = nullptr;
    const cudaError_t err = cudaMalloc(reinterpret_cast<void**>(&p), grown);
    if (err != cudaSuccess) ThrowOutOfMemory(grown, err, "a cached block");
    ++c.growths;
    NoteGrowth("the air arena's cache", grown, calls);
    c.used[p] = grown;
    return p;
}

void DeviceArena::deallocate(char* p, size_t) {
    Cache& c = C();
    const auto it = c.used.find(p);
    if (it == c.used.end()) return;
    c.free.emplace(it->second, p);
    c.used.erase(it);
}

void DeviceArena::reserve(size_t bytes, int slot) {
    Cache& c = C();
    if (slot < 0) slot = 0;
    if (slot >= int(c.slots.size())) c.slots.resize(size_t(slot) + 1, {nullptr, 0});
    auto& s = c.slots[size_t(slot)];
    if (s.first != nullptr && s.second >= bytes) return;
    // S7 P4: no allocation inside a captured region (a cudaFree or a cudaMalloc there is refused by the capture, and the address it
    // returns would not be the one the graph replays)
    cudaStreamCaptureStatus status = cudaStreamCaptureStatusNone;
    if (cudaStreamIsCapturing(CaptureStream(), &status) == cudaSuccess && status != cudaStreamCaptureStatusNone)
        throw std::logic_error("air arena: a growth inside a captured region (slot " + std::to_string(slot) + ")");
    int calls = 1;
    if (s.first) {
        Free(s.first, "a raw slot");   // waits for the device: the slot's last user is done
        ++calls;
    }
    s.first = nullptr;
    s.second = 0;
    const size_t grown = Grown(bytes > 0 ? bytes : size_t(1));
    const cudaError_t err = cudaMalloc(&s.first, grown);
    if (err != cudaSuccess) {
        s.first = nullptr;
        ++c.epoch;   // the slot moved (it is empty now)
        ThrowOutOfMemory(grown, err, "a raw slot");
    }
    s.second = grown;
    ++c.growths;
    ++c.epoch;
    NoteGrowth(("the air arena's slot " + std::to_string(slot)).c_str(), grown, calls);
}

void* DeviceArena::raw(size_t bytes, int slot) {
    if (slot < 0) slot = 0;
    reserve(bytes, slot);
    return C().slots[size_t(slot)].first;
}

uint64_t DeviceArena::epoch() const { return C().epoch; }

void DeviceArena::release(int slot) {
    Cache& c = C();
    if (slot < 0 || slot >= int(c.slots.size()) || c.slots[size_t(slot)].first == nullptr) return;
    Free(c.slots[size_t(slot)].first, "a released raw slot");
    c.slots[size_t(slot)] = {nullptr, 0};
    ++c.epoch;
}

long long DeviceArena::growths() const { return C().growths; }

size_t DeviceArena::cached_bytes() const {
    size_t total = 0;
    for (const auto& f : C().free) total += f.first;
    for (const auto& u : C().used) total += u.second;
    return total;
}

DeviceArena::~DeviceArena() {}   // the process's cache lives to its end (freed with the CUDA context at exit)

DeviceArena& Arena() {
    static DeviceArena a;
    return a;
}

namespace {
struct ScratchStore {
    double* d = nullptr;
    double* h = nullptr;
    int* i = nullptr;
    ScratchStore() {
        if (cudaMalloc(&d, sizeof(double) * SolverScratch::kDoubles) != cudaSuccess || cudaMallocHost(&h, sizeof(double) * SolverScratch::kDoubles) != cudaSuccess ||
            cudaMalloc(&i, sizeof(int) * SolverScratch::kInts) != cudaSuccess)
            throw std::bad_alloc();
        cudaMemset(d, 0, sizeof(double) * SolverScratch::kDoubles);
        cudaMemset(i, 0, sizeof(int) * SolverScratch::kInts);
        for (int k = 0; k < SolverScratch::kDoubles; ++k) h[k] = 0;
    }
};
ScratchStore& Store() {
    static ScratchStore s;   // the process's; freed with the process (the driver ends the CUDA context last)
    return s;
}
}  // namespace

double* SolverScratch::scalar(int k) { return Store().d + k; }
double* SolverScratch::host_scalar(int k) { return Store().h + k; }
int* SolverScratch::int_scalar(int k) { return Store().i + k; }
SolverScratch::~SolverScratch() {}
SolverScratch& Scratch() {
    static SolverScratch s;
    return s;
}

}  // namespace air
