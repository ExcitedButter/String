// The Cirrus-free dump reader in a C++20 translation unit (S2 P14).
#undef NDEBUG   // the Release preset defines NDEBUG; without this every assert below is compiled out
// S3's C++20 code may include src/air/air_dump_reader.h, which includes the standard library only. Built as C++20 and linked with
// nothing of air (test/CMakeLists.txt, the *_cxx20 tests).
// One AIRDUMP1 and one AIRDUMP2 file of one tile each, written here byte by byte in the layouts of src/air/air_dump.h, read back:
// the headers, the channel tags, the raw type bytes and the values; and a .tmp name refused.
#include "air/air_dump_reader.h"
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

#if !((defined(_MSVC_LANG) && _MSVC_LANG >= 202002L) || __cplusplus >= 202002L)
#error "test_air_dump_reader_cxx20 must be compiled as C++20"
#endif

namespace fs = std::filesystem;

template <class T>
static void Put(std::ofstream& out, const T& v) { out.write(reinterpret_cast<const char*>(&v), sizeof(T)); }

// one tile at level 2, (3, 1, 2): type byte i % 256, channel c of cell i = 100 c + i
static void WriteTile(std::ofstream& out, int n_channels) {
    for (const int32_t v : {3, 1, 2, 2}) Put(out, v);
    for (int i = 0; i < 512; ++i) Put(out, uint8_t(i % 256));
    for (int c = 0; c < n_channels; ++c)
        for (int i = 0; i < 512; ++i) Put(out, float(100 * c + i));
}

int main() {
    const fs::path dir = fs::path(CS_TEST_OUTPUT_DIR) / "air_dump_reader_cxx20";
    fs::remove_all(dir);
    fs::create_directories(dir);
    const fs::path f1 = dir / "one.airdump", f2 = dir / "two.airdump";
    {
        std::ofstream out(f1, std::ios::binary);
        out.write("AIRDUMP1", 8);
        Put(out, int32_t(8)), Put(out, int32_t(5)), Put(out, int32_t(512)), Put(out, 0.125f), Put(out, int32_t(2)), Put(out, int64_t(1));
        WriteTile(out, 5);
    }
    {
        std::ofstream out(f2, std::ios::binary);
        out.write("AIRDUMP2", 8);
        Put(out, int32_t(8)), Put(out, int32_t(512)), Put(out, 0.125f), Put(out, int32_t(2)), Put(out, int64_t(1)), Put(out, int32_t(6));
        for (const char* tag : {"u", "v", "w", "vor", "dye", "xc"}) {
            char t[8] = {};
            for (int k = 0; tag[k] != '\0'; ++k) t[k] = tag[k];
            out.write(t, 8);
        }
        WriteTile(out, 6);
    }
    for (const fs::path& f : {f1, f2}) {
        std::vector<air::DumpTileData> tiles;
        const air::DumpHeader h = air::ReadDumpFile(f.string(), tiles);
        const bool two = f == f2;
        assert(h.format == (two ? 2 : 1) && h.dim == 8 && h.cells == 512 && h.h0 == 0.125f && h.max_level == 2 && h.n_tiles == 1);
        assert(h.channels.size() == (two ? 6u : 5u) && h.channels[3] == "vor" && air::DumpChannel(h, "xc") == (two ? 5 : -1));
        assert(tiles.size() == 1 && tiles[0].level == 2 && tiles[0].coord[0] == 3 && tiles[0].coord[1] == 1 && tiles[0].coord[2] == 2);
        assert(tiles[0].type[300] == uint8_t(300 % 256) && tiles[0].data[4 * 512 + 7] == 407.f);
    }
    fs::copy_file(f2, dir / "two.airdump.tmp");
    bool refused = false;
    try {
        air::ReadDumpHeader((dir / "two.airdump.tmp").string());
    } catch (const std::runtime_error&) {
        refused = true;
    }
    assert(refused);
    std::puts("test_air_dump_reader_cxx20: OK");
    return 0;
}
