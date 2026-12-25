// S7 P-R11: the test-only crosschecks of the accelerated paths against the reference paths kept in the code, counted in one place
// (air::AirSolver::crosscheck()). Each later task adds its flag's comparison: the CG graph against the loop CG (Task 7), the dirty
// hash uploads and the device-made children against the host path (Task 8), the compacted reseeding readback and the device labelling
// against the full readback and the host-checked passes (Task 9), the Robin readouts on the device against the host loops (Task 10);
// S7 phase 2 Task 10: the device commit's datum, readouts and ledger sums against the host commit's statements (kCheckCommitDevice).
// The flags are set by the test hook a later task adds with its first comparison (the plan's `air::SetCrosscheck`, P-R11; none exists
// yet). Standard library only.
#pragma once
#include <cstdint>
#include <string>

namespace air {

struct Crosscheck {
    uint32_t flags = 0;                   // the checks on, a bitmask of the flags below
    long long checks = 0, mismatches = 0; // the comparisons made and those that differed
    std::string first;                    // the first mismatch, described (empty while there is none)
};
enum : uint32_t { kCheckCgGraph = 1, kCheckAdaptUpload = 2, kCheckChildren = 4, kCheckReseed = 8, kCheckLabelling = 16, kCheckRobinDevice = 32,
                  kCheckCommitDevice = 64 };

}  // namespace air
