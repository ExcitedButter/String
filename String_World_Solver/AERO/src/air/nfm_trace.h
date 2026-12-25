// S7 phase 2 Task 10b: the silent-zero NFM samples' trace (a diagnostic build: -DAERO_NFM_TRACE=ON, src/air/CMakeLists.txt). Always
// compiled; without the option every function is empty and NfmTraceCompiled() false (P-RB16: the production code unchanged).
// Includes no Cirrus header.
#pragma once

namespace air {
bool NfmTraceCompiled();                                        // true in the diagnostic build
void NfmTraceArmFromEnv();                                      // AERO_NFM_TRACE_OUT set: the state allocated (AERO_NFM_TRACE_CAP records, 65,536)
void NfmTraceResetStep();                                       // the state's counts zeroed (cudaMemsetAsync), at each step's start
void NfmTraceCollect(int step, long long unresolved_counter);   // at the step's end (after the record's read): the CSV rows, the records
}  // namespace air
