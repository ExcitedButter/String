// Compile-only check of the M1 contract headers against the core wheels (no runtime work).
#include <scene/scene_desc.h>
#include <scene/scene.h>
#include <geometry/mesh.h>
#include <gpu/scene_buffers.cuh>
#include <fem/fem.cuh>
#include <linsys/bsr.cuh>
#include <linsys/pcg.cuh>
#include <linsys/reduce.cuh>
#include <contact/contact_system.cuh>
#include <io/mesh_io.h>
#include <solver/stepper.h>
#include <solver/run.h>
#include <cstdio>

int main() {
    cs::SceneDesc desc;
    cs::ContactParams params;
    cs::PcgOptions opt;
    std::printf("test_headers_compile: OK (dt=%g, d_hat=%g, rel_tol=%g)\n", desc.simulation.dt, double(params.d_hat),
                double(opt.rel_tol));
    return 0;
}
