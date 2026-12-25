// M0 toolchain smoke test: device library links, `real` arithmetic runs on the GPU,
// assets and configs are where the build says they are.
#include <core/cuda_smoke.h>
#include <core/version.h>
#include <cassert>
#include <cstdio>
#include <filesystem>

int main() {
    std::printf("%s\n", cs::version_string().c_str());
    const int rc = cs::cuda_smoke();
    if (rc != 0) {
        std::fprintf(stderr, "cuda_smoke failed: %d\n", rc);
        return 1;
    }
    namespace fs = std::filesystem;
    if (!fs::exists(fs::path(CS_TEST_ASSET_DIR) / "basic" / "cube_tet.bgeo")) {
        std::fprintf(stderr, "asset dir not found: %s\n", CS_TEST_ASSET_DIR);
        return 1;
    }
    if (!fs::exists(fs::path(CS_TEST_CONFIG_DIR) / "sphere_drop_plane.json")) {
        std::fprintf(stderr, "config dir not found: %s\n", CS_TEST_CONFIG_DIR);
        return 1;
    }
    std::printf("test_cuda_smoke: OK\n");
    return 0;
}
