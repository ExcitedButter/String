#pragma once
// S7 D6 (the plan's Task 17): sheet.csv's record (coupled_run.h's SheetRecord: the free vertices' mass-weighted centre and velocity, the
// largest finite speed, the finite flag) computed on the device into the step's readback (StepReadback::sheet, step_readback.h), so that
// the runner downloads no position or velocity a step. One block of 256 threads, each a strided slice of the free vertices in index
// order, then a fixed-order tree in shared memory: deterministic run to run, another order than sheet_record's sequential sum (the
// centre and velocity within 1e-12 relative of it, spec section 3.4 row D6); the speed is the host's expression without contraction, so
// speed_max and finite are the host's exactly. C++20 and CUDA (aero_couple); nothing of src/air.
#include "couple/coupled_run.h"      // couple::SheetRecord, sheet_record
#include "couple/step_readback.h"    // couple::SheetRecordDevice (Task 16)
#include "core/typedef.cuh"
#include <cuda_runtime.h>

namespace couple {

// the record of the free vertices' state into *d_out on stream s (one block): read with the step's readback. x, v and mass are the
// stepper's device arrays (n_vertices each, the first n_free the free vertices); n_free 0 writes the empty record (m_sum 0, finite 1)
void sheet_record_device(const cs::real3* x, const cs::real3* v, const cs::real* mass, int n_free, SheetRecordDevice* d_out,
                         cudaStream_t s = 0);
// the centre and velocity divided by m_sum on the host, as sheet_record does (0 when m_sum is not > 0)
SheetRecord to_sheet_record(const SheetRecordDevice&);

}  // namespace couple
