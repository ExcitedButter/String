// AIRDUMP1 write/read roundtrip in a path with a space; the reader's refusals.
#undef NDEBUG   // the checks below are assert()s; CMake's Release flags define NDEBUG, which would compile them all out
#include "air_dump.h"
#include "PoissonTile.h"
#include "HAGrid.h"
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <memory>
#include <stdexcept>

namespace fs = std::filesystem;
using Tile = PoissonTile<float>;

static std::shared_ptr<HAHostTileHolder<Tile>> make_holder() {
    auto holder = std::make_shared<HAHostTileHolder<Tile>>(0.125f, 3, 2);   // h0, layers, max level
    holder->mHostTiles.resize(2);
    for (int t = 0; t < 2; ++t) {
        Tile& tile = holder->mHostTiles[t];
        for (int c = 0; c < Tile::num_channels; ++c)
            for (int idx = 0; idx < int(Tile::SIZE); ++idx) tile(c, idx) = float(1000 * t + 10 * c + idx % 7);
        for (int idx = 0; idx < int(Tile::SIZE); ++idx) tile.type(idx) = uint8_t(idx % 2 ? INTERIOR : NEUMANN);
    }
    holder->mHostLevels[1].push_back(HATileInfo<Tile>(LEAF, 1, &holder->mHostTiles[0], nanovdb::Coord(0, 0, 0)));
    holder->mHostLevels[2].push_back(HATileInfo<Tile>(LEAF, 2, &holder->mHostTiles[1], nanovdb::Coord(3, 1, 2)));
    holder->mHostLevels[0].push_back(HATileInfo<Tile>(NONLEAF, 0, nullptr, nanovdb::Coord(0, 0, 0)));  // not written
    return holder;
}

// true when ReadDump refuses the file with std::runtime_error; any other exception (std::bad_alloc from a
// corrupted tile count, say) escapes and fails the test
static bool refused(const fs::path& p) {
    try { air::ReadDump(p); } catch (const std::runtime_error&) { return true; }
    return false;
}

// an AIRDUMP1 header with the given dim and tile count, and no tile records
static void write_header(const fs::path& p, int32_t dim, int64_t n_tiles) {
    std::ofstream f(p, std::ios::binary);
    f.write(air::kDumpMagic, 8);
    const int32_t layout[3] = {dim, air::kDumpChannels, air::kDumpCells};
    const float h0 = 0.125f;
    const int32_t max_level = 2;
    f.write(reinterpret_cast<const char*>(layout), sizeof(layout));
    f.write(reinterpret_cast<const char*>(&h0), sizeof(h0));
    f.write(reinterpret_cast<const char*>(&max_level), sizeof(max_level));
    f.write(reinterpret_cast<const char*>(&n_tiles), sizeof(n_tiles));
}

int main() {
    const fs::path dir = fs::path(CS_TEST_OUTPUT_DIR) / "air dump";   // a space on purpose
    fs::remove_all(dir);
    fs::create_directories(dir);
    const fs::path file = dir / "f.airdump";

    air::WriteDump(make_holder(), file);
    assert(fs::exists(file) && !fs::exists(dir / "f.airdump.tmp"));
    assert(fs::file_size(file) == air::kDumpHeaderBytes + 2 * air::kDumpRecordBytes);

    air::Dump d = air::ReadDump(file);
    assert(d.h0 == 0.125f && d.max_level == 2 && d.tiles.size() == 2);
    assert(d.tiles[0].level == 1 && d.tiles[1].level == 2);
    assert(d.tiles[1].coord[0] == 3 && d.tiles[1].coord[1] == 1 && d.tiles[1].coord[2] == 2);
    assert(d.tiles[1].type[1] == INTERIOR && d.tiles[1].type[0] == NEUMANN);
    // dump channel c (u v w vor dye) is tile channel 6 + c, whose value is 1000*t + 10*(6 + c) + idx%7
    for (int c = 0; c < air::kDumpChannels; ++c) {
        assert(d.tiles[1].data[c][5] == 1000.f + 10.f * (6 + c) + 5.f);
        assert(d.tiles[0].data[c][0] == 10.f * (6 + c));
    }

    // refused: a complete dump under a .tmp name (an interrupted write leaves that name), by the name alone
    fs::copy_file(file, dir / "g.airdump.tmp");
    assert(refused(dir / "g.airdump.tmp"));

    // refused: a corrupted magic
    fs::copy_file(file, dir / "magic.airdump");
    { std::fstream f(dir / "magic.airdump", std::ios::in | std::ios::out | std::ios::binary); f.write("XXXXXXXX", 8); }
    assert(refused(dir / "magic.airdump"));

    // refused: a file shorter than the header
    { std::ofstream f(dir / "head.airdump", std::ios::binary); f.write(air::kDumpMagic, 8); }
    assert(refused(dir / "head.airdump"));

    // refused: a layout mismatch (dim 4)
    write_header(dir / "layout.airdump", 4, 0);
    assert(refused(dir / "layout.airdump"));

    // refused: a file cut in the middle of its second tile record
    fs::copy_file(file, dir / "short.airdump");
    fs::resize_file(dir / "short.airdump", air::kDumpHeaderBytes + air::kDumpRecordBytes + 5000);
    assert(refused(dir / "short.airdump"));

    // refused: a tile count the file cannot hold, before anything is allocated (not std::bad_alloc)
    write_header(dir / "count.airdump", air::kDumpDim, int64_t(1) << 40);
    assert(refused(dir / "count.airdump"));

    // refused: a negative tile count
    write_header(dir / "negative.airdump", air::kDumpDim, -1);
    assert(refused(dir / "negative.airdump"));

    std::puts("test_air_dump_roundtrip: OK");
    return 0;
}
