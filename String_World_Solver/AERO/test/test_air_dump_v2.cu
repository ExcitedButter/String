// AIRDUMP2 and the Cirrus-free reader (S2 section 4.10, P14; section 7 test 9; the plan's Review Focus item 3).
#undef NDEBUG   // the Release preset defines NDEBUG; without this every assert below is compiled out
// (a) a synthetic grid (two leaf tiles of levels 1 and 2, every channel and type byte known, wall bits among the types) written
//     as AIRDUMP1 (air::WriteDump) and as AIRDUMP2 (air::WriteDump2, with and without the committed x and P), read back with
//     src/air/air_dump_reader.h: the headers (format, 8^3 cells, h0, max level, tile count, the channel tags), the tiles in the
//     writers' order, the raw type bytes (wall bits kept) in both, the channels the two formats share (u, v, w, vor, dye) bit for
//     bit, xc = the tile's channel 4 and pc = its channel 5 (each 0 without); the AIRDUMP1 file byte for byte against its layout
//     built here from the README's description (the frozen format of the oracle: 36 header bytes, 10,768 per tile), the AIRDUMP2
//     file's size 92 + 14,864 per tile; air::ReadDump (the AIRDUMP1 reader) gives the same values as the new reader;
// (b) refusals (std::runtime_error naming the file) by the reader: an AIRDUMP2 under a .tmp name, shorter than its header, with a
//     wrong magic, cut inside a tile record, with a tile count of 2^40 (without allocating) or -1, with 0 or 65 channels, with an
//     empty or unprintable tag; an AIRDUMP1 with a wrong layout; and air::ReadDump refuses an AIRDUMP2 file (its magic);
// (c) a real grid: a 1 m box (z+ open) with the 10 cm plate rising at 0.1 m/s through air::AirSolver at fine_level 4, two steps:
//     solver.dump in format 1 and 2 (and 0, the scene's: 2 for a scene with a sheet) read back alike, the shared channels bit for
//     bit, the type bytes with wall bits (the newest grid's walls), xc equal to the leaf cells' channel 4 (the committed x of the
//     last step, ReadLeafChannel) and pc to their channel 5 (its pressure impulse P, CM section 7.7), neither all 0; a dump during
//     the next step (after begin_prescribed) has xc and pc all 0;
// (d) the Python tools in child processes: python tool/air_dump.py on both files of (c) (each names its format and channels) and
//     on a truncated AIRDUMP2 (refused: non-zero exit code); python tool/air_compare.py on two directories holding (c)'s
//     AIRDUMP1 and AIRDUMP2 as fluid0000.airdump: no tile only in one, type% 0.00, and relL2 and max 0 on u, v, w, vor and dye.
#include "Common.h"   // json
#include "air_dump.h"
#include "air_dump_reader.h"
#include "air_solver.h"
#include "air_test_hooks.h"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

namespace fs = std::filesystem;
using Tile = PoissonTile<float>;

static const fs::path kOut = fs::path(CS_TEST_OUTPUT_DIR) / "air_dump_v2";
static const fs::path kRoot = fs::path(CS_TEST_ASSET_DIR).parent_path().parent_path();   // the repository (CS_TEST_ASSET_DIR ends in asset/)
static const char* const kShared[5] = {"u", "v", "w", "vor", "dye"};

// ------------------------------------------------------------------------------------------------------------ helpers

static std::vector<char> ReadBytes(const fs::path& p) {
    std::ifstream in(p, std::ios::binary);
    assert(in);
    return std::vector<char>(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
}

static void WriteBytes(const fs::path& p, const std::vector<char>& bytes) {
    std::ofstream out(p, std::ios::binary);
    out.write(bytes.data(), std::streamsize(bytes.size()));
    assert(out);
}

template <class T>
static void Put(std::vector<char>& b, const T& v) {
    const char* p = reinterpret_cast<const char*>(&v);
    b.insert(b.end(), p, p + sizeof(T));
}

// true when the reader refuses the file with std::runtime_error; any other exception (std::bad_alloc from a corrupted tile count)
// escapes and fails the test
static bool Refused(const fs::path& p) {
    try {
        std::vector<air::DumpTileData> tiles;
        air::ReadDumpFile(p.string(), tiles);
    } catch (const std::runtime_error&) {
        return true;
    }
    return false;
}

static bool SameFloats(const float* a, const float* b, size_t n) { return std::memcmp(a, b, n * sizeof(float)) == 0; }

// runs a command with its stdout and stderr into log (cmd.exe on Windows); its exit code
static int Run(const std::string& cmd, const fs::path& log) {
    std::string c = cmd + " >\"" + log.string() + "\" 2>&1";
#ifdef _WIN32
    c = "\"" + c + "\"";   // cmd.exe /c removes the outer pair of quotes
#endif
    return std::system(c.c_str());
}

static std::string ReadText(const fs::path& p) {
    const std::vector<char> b = ReadBytes(p);
    return std::string(b.begin(), b.end());
}

// ------------------------------------------------------------------------------------------------------------ (a)

// two leaf tiles (level 1 at (0, 0, 0), level 2 at (3, 1, 2)) and a non-leaf one, which no dump writes; tile t's channel c at cell
// i is 1000 t + 10 c + i % 7 + 0.25, its type byte INTERIOR or NEUMANN with the wall bits (i % 8) << 4
static std::shared_ptr<HAHostTileHolder<Tile>> MakeHolder() {
    auto holder = std::make_shared<HAHostTileHolder<Tile>>(0.125f, 3, 2);   // h0, layers, max level
    holder->mHostTiles.resize(2);
    for (int t = 0; t < 2; ++t) {
        Tile& tile = holder->mHostTiles[t];
        for (int c = 0; c < Tile::num_channels; ++c)
            for (int i = 0; i < int(Tile::SIZE); ++i) tile(c, i) = float(1000 * t + 10 * c + i % 7) + 0.25f;
        for (int i = 0; i < int(Tile::SIZE); ++i) tile.type(i) = uint8_t((i % 2 ? INTERIOR : NEUMANN) | ((i % 8) << 4));
    }
    holder->mHostLevels[1].push_back(HATileInfo<Tile>(LEAF, 1, &holder->mHostTiles[0], nanovdb::Coord(0, 0, 0)));
    holder->mHostLevels[2].push_back(HATileInfo<Tile>(LEAF, 2, &holder->mHostTiles[1], nanovdb::Coord(3, 1, 2)));
    holder->mHostLevels[0].push_back(HATileInfo<Tile>(NONLEAF, 0, nullptr, nanovdb::Coord(0, 0, 0)));   // not written
    return holder;
}

// the AIRDUMP1 bytes of the holder by the README's description: the magic, int32 dim 8, channels 5, cells 512, float32 h0, int32 max
// level, int64 tiles; per leaf tile, level by level, int32 x, y, z, level, uint8 types x512, float32 channels 6 to 10 x512
static std::vector<char> Airdump1Layout(const HAHostTileHolder<Tile>& holder) {
    std::vector<char> b(air::kDumpMagic, air::kDumpMagic + 8);
    int64_t n = 0;
    for (int level = 0; level <= holder.mMaxLevel; ++level)
        for (const auto& info : holder.mHostLevels[level]) n += info.isLeaf() ? 1 : 0;
    Put(b, int32_t(8)), Put(b, int32_t(5)), Put(b, int32_t(512)), Put(b, float(holder.mH0)), Put(b, int32_t(holder.mMaxLevel)), Put(b, n);
    for (int level = 0; level <= holder.mMaxLevel; ++level)
        for (const auto& info : holder.mHostLevels[level]) {
            if (!info.isLeaf()) continue;
            Put(b, int32_t(info.mTileCoord[0])), Put(b, int32_t(info.mTileCoord[1])), Put(b, int32_t(info.mTileCoord[2])), Put(b, int32_t(info.mLevel));
            const Tile& tile = info.tile();
            b.insert(b.end(), reinterpret_cast<const char*>(tile.mCellType), reinterpret_cast<const char*>(tile.mCellType) + 512);
            for (int c = 6; c <= 10; ++c)
                b.insert(b.end(), reinterpret_cast<const char*>(tile.mData[c]), reinterpret_cast<const char*>(tile.mData[c]) + 512 * sizeof(float));
        }
    return b;
}

static void TestSynthetic() {
    const auto holder = MakeHolder();
    const fs::path f1 = kOut / "synthetic1.airdump", f2 = kOut / "synthetic2.airdump", f2z = kOut / "synthetic2_no_xc.airdump";
    air::WriteDump(holder, f1);
    air::WriteDump2(holder, f2, true, true);
    air::WriteDump2(holder, f2z, false, false);
    assert(!fs::exists(kOut / "synthetic2.airdump.tmp"));
    assert(ReadBytes(f1) == Airdump1Layout(*holder));   // the AIRDUMP1 format, byte for byte
    assert(fs::file_size(f2) == air::kDump2HeaderBytes + 2 * air::kDump2RecordBytes && air::kDump2HeaderBytes == 92 &&
           air::kDump2RecordBytes == 14864);

    std::vector<air::DumpTileData> t1, t2, t2z;
    const air::DumpHeader h1 = air::ReadDumpFile(f1.string(), t1), h2 = air::ReadDumpFile(f2.string(), t2);
    const air::DumpHeader h2z = air::ReadDumpFile(f2z.string(), t2z);
    assert(h1.format == 1 && h2.format == 2 && h2z.format == 2);
    for (const air::DumpHeader* h : {&h1, &h2})
        assert(h->dim == 8 && h->cells == 512 && h->h0 == 0.125f && h->max_level == 2 && h->n_tiles == 2);
    assert((h1.channels == std::vector<std::string>{"u", "v", "w", "vor", "dye"}));
    assert((h2.channels == std::vector<std::string>{"u", "v", "w", "vor", "dye", "xc", "pc"}));
    assert(air::DumpChannel(h2, "xc") == 5 && air::DumpChannel(h2, "pc") == 6 && air::DumpChannel(h1, "xc") == -1 &&
           air::ReadDumpHeader(f2.string()).n_tiles == 2);
    assert(t1.size() == 2 && t2.size() == 2 && t2z.size() == 2);
    const air::Dump old = air::ReadDump(f1);   // the AIRDUMP1 reader of air_dump.h
    for (int t = 0; t < 2; ++t) {
        const Tile& tile = holder->mHostTiles[t];
        const int level = t == 0 ? 1 : 2, coord[3] = {t == 0 ? 0 : 3, t == 0 ? 0 : 1, t == 0 ? 0 : 2};
        for (const auto* tiles : {&t1, &t2, &t2z}) {
            const air::DumpTileData& d = (*tiles)[t];
            assert(d.level == level && d.coord[0] == coord[0] && d.coord[1] == coord[1] && d.coord[2] == coord[2]);
            assert(d.type.size() == 512 && std::memcmp(d.type.data(), tile.mCellType, 512) == 0);   // raw, wall bits included
        }
        assert(t1[t].type[3] == uint8_t(INTERIOR | 0x30));
        for (int c = 0; c < 5; ++c) {
            const float* a = &t1[t].data[size_t(air::DumpChannel(h1, kShared[c])) * 512];
            const float* b = &t2[t].data[size_t(air::DumpChannel(h2, kShared[c])) * 512];
            assert(SameFloats(a, b, 512) && SameFloats(a, tile.mData[6 + c], 512) && SameFloats(a, old.tiles[t].data[c], 512));
            assert(SameFloats(a, &t2z[t].data[size_t(c) * 512], 512));
        }
        assert(SameFloats(&t2[t].data[5 * 512], tile.mData[Tile::z_channel], 512));     // xc: channel 4
        assert(SameFloats(&t2[t].data[6 * 512], tile.mData[Tile::tmp_channel], 512));   // pc: channel 5
        for (int i = 0; i < 2 * 512; ++i) assert(t2z[t].data[5 * 512 + i] == 0.f);     // no committed x, no P: 0
    }
}

// ------------------------------------------------------------------------------------------------------------ (b)

// an AIRDUMP2 header: dim, cells, tile count and the tags (no records)
static std::vector<char> Airdump2Header(int32_t dim, int32_t cells, int64_t n_tiles, const std::vector<std::string>& tags) {
    std::vector<char> b(air::kDump2Magic, air::kDump2Magic + 8);
    Put(b, dim), Put(b, cells), Put(b, 0.125f), Put(b, int32_t(2)), Put(b, n_tiles), Put(b, int32_t(tags.size()));
    for (const std::string& t : tags) {
        char tag[8] = {};
        std::memcpy(tag, t.data(), std::min<size_t>(8, t.size()));
        b.insert(b.end(), tag, tag + 8);
    }
    return b;
}

static void TestRefusals() {
    const fs::path f2 = kOut / "synthetic2.airdump";
    const std::vector<char> good = ReadBytes(f2);
    const std::vector<std::string> six = {"u", "v", "w", "vor", "dye", "xc"};
    {   // a complete dump under a .tmp name (an interrupted write leaves that name), by the name alone
        WriteBytes(kOut / "g.airdump.tmp", good);
        assert(Refused(kOut / "g.airdump.tmp"));
    }
    {   // shorter than its header: the magic alone, and the header without its tags
        WriteBytes(kOut / "head1.airdump", std::vector<char>(good.begin(), good.begin() + 8));
        WriteBytes(kOut / "head2.airdump", std::vector<char>(good.begin(), good.begin() + 40));
        assert(Refused(kOut / "head1.airdump") && Refused(kOut / "head2.airdump"));
    }
    {   // a wrong magic
        std::vector<char> b = good;
        std::memcpy(b.data(), "AIRDUMP3", 8);
        WriteBytes(kOut / "magic.airdump", b);
        assert(Refused(kOut / "magic.airdump"));
    }
    {   // cut in the middle of the second tile record
        WriteBytes(kOut / "cut.airdump", std::vector<char>(good.begin(), good.begin() + air::kDump2HeaderBytes + air::kDump2RecordBytes + 5000));
        assert(Refused(kOut / "cut.airdump"));
    }
    {   // a tile count the file cannot hold (refused before anything is allocated, not std::bad_alloc), and a negative one
        WriteBytes(kOut / "count.airdump", Airdump2Header(8, 512, int64_t(1) << 40, six));
        WriteBytes(kOut / "negative.airdump", Airdump2Header(8, 512, -1, six));
        assert(Refused(kOut / "count.airdump") && Refused(kOut / "negative.airdump"));
    }
    {   // a layout or channel list the writer never writes: dim 8 with 500 cells, 0 and 65 channels, an empty and an unprintable tag
        WriteBytes(kOut / "cells.airdump", Airdump2Header(8, 500, 0, six));
        WriteBytes(kOut / "zero.airdump", Airdump2Header(8, 512, 0, {}));
        WriteBytes(kOut / "many.airdump", Airdump2Header(8, 512, 0, std::vector<std::string>(65, "c")));
        WriteBytes(kOut / "empty.airdump", Airdump2Header(8, 512, 0, {"u", ""}));
        WriteBytes(kOut / "binary.airdump", Airdump2Header(8, 512, 0, {"u", "a\tb"}));
        for (const char* name : {"cells.airdump", "zero.airdump", "many.airdump", "empty.airdump", "binary.airdump"}) assert(Refused(kOut / name));
        WriteBytes(kOut / "valid_empty.airdump", Airdump2Header(8, 512, 0, six));   // the same header with valid fields: read, no tile
        std::vector<air::DumpTileData> none;
        assert(air::ReadDumpFile((kOut / "valid_empty.airdump").string(), none).n_tiles == 0 && none.empty());
    }
    {   // an AIRDUMP1 with a wrong layout (dim 4), through the new reader
        std::vector<char> b = ReadBytes(kOut / "synthetic1.airdump");
        const int32_t dim = 4;
        std::memcpy(b.data() + 8, &dim, 4);
        WriteBytes(kOut / "layout1.airdump", b);
        assert(Refused(kOut / "layout1.airdump"));
    }
    {   // the AIRDUMP1 reader refuses an AIRDUMP2 file (its magic)
        bool refused = false;
        try {
            air::ReadDump(f2);
        } catch (const std::runtime_error&) {
            refused = true;
        }
        assert(refused);
    }
}

// ------------------------------------------------------------------------------------------------------------ (c), (d)

// a 1 m box with z+ open at fine_level 4 and the 10 cm plate (normal +z, at the box's centre) rising at 0.1 m/s
static json PlateScene() {
    const json sheet = {{"mesh", (fs::path(CS_TEST_ASSET_DIR) / "air" / "plate_10x10.obj").string()}, {"sigma_s", 0.08},
                        {"motion", {{"type", "impulsive"}, {"velocity", {0.0, 0.0, 0.1}}}}};
    const json sides = {{"x-", "neumann"}, {"x+", "neumann"}, {"y-", "neumann"}, {"y+", "neumann"}, {"z-", "neumann"}, {"z+", "open"}};
    const json box = {{"domain_tiles", {1, 1, 1}}, {"inflow_velocity", {0.0, 0.0, 0.0}}, {"boundary", sides}, {"sheets", json::array({sheet})}};
    const json scene = {{"test", "box"}, {"coarse_level", 1}, {"fine_level", 4}, {"flowmap_stride", 5}, {"refine_threshold", 0.1}, {"gravity", 0.0},
                        {"particle_life", 0.5}, {"sdf_isovalue", 0.025}, {"reserve_particles_m", 1}, {"dump_stride", 1}, {"box", box}};
    const json driver = {{"cfl", 0.5}, {"fps", 200}, {"first_frame", 0}, {"last_frame", 1}, {"min_step_frame_fraction", 0.0},
                         {"output_base_dir", (kOut / "scene").string()}, {"queue_size", 10}, {"snapshot_stride", 0}};
    return json{{"driver", driver}, {"scene", scene}, {"simulator", "euler"}};
}

// the leaf cells' channel per (level, tile coordinate), from the solver's newest grid (LeafCells' order: 512 per leaf tile)
static std::map<std::tuple<int, int, int, int>, std::vector<float>> LeafChannel(air::AirSolver& solver, int channel) {
    const std::vector<air::LeafCell> cells = air::LeafCells(solver);
    const std::vector<float> x = air::ReadLeafChannel(solver, channel);
    std::map<std::tuple<int, int, int, int>, std::vector<float>> out;
    for (size_t s = 0; s * 512 < cells.size(); ++s) {
        const air::LeafCell& c = cells[s * 512];   // offset 0: the tile's first cell
        out[std::make_tuple(c.level, c.ijk[0] >> 3, c.ijk[1] >> 3, c.ijk[2] >> 3)] = std::vector<float>(x.begin() + s * 512, x.begin() + (s + 1) * 512);
    }
    return out;
}

static void TestSolverAndTools() {
    const double h = 1.0 / 200;
    air::AirSolver solver(PlateScene());
    assert(solver.run_settings().dump_format == 2);   // a scene with a sheet: AIRDUMP2 by default
    for (int step = 0; step < 2; ++step) solver.step_prescribed(step * h, h);
    const fs::path d1 = kOut / "dir1", d2 = kOut / "dir2";
    fs::create_directories(d1), fs::create_directories(d2);
    const fs::path f1 = d1 / "fluid0000.airdump", f2 = d2 / "fluid0000.airdump", f0 = kOut / "scene_default.airdump";
    solver.dump(f1.string(), 1);
    solver.dump(f2.string(), 2);
    solver.dump(f0.string());   // the scene's format
    bool threw = false;
    try {
        solver.dump((kOut / "bad.airdump").string(), 3);
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    assert(threw);
    assert(ReadBytes(f0) == ReadBytes(f2));

    std::vector<air::DumpTileData> t1, t2;
    const air::DumpHeader h1 = air::ReadDumpFile(f1.string(), t1), h2 = air::ReadDumpFile(f2.string(), t2);
    assert(h1.format == 1 && h2.format == 2 && h1.n_tiles == h2.n_tiles && h1.n_tiles > 0 && h1.max_level == h2.max_level && h1.h0 == h2.h0);
    const auto channel4 = LeafChannel(solver, 4), channel5 = LeafChannel(solver, 5);
    assert(channel4.size() == t2.size() && channel5.size() == t2.size());
    int wall_bytes = 0;
    float max_xc = 0, max_pc = 0;
    for (size_t t = 0; t < t1.size(); ++t) {
        assert(t1[t].level == t2[t].level && std::memcmp(t1[t].coord, t2[t].coord, sizeof t1[t].coord) == 0 && t1[t].type == t2[t].type);
        for (int c = 0; c < 5; ++c)
            assert(SameFloats(&t1[t].data[size_t(air::DumpChannel(h1, kShared[c])) * 512], &t2[t].data[size_t(air::DumpChannel(h2, kShared[c])) * 512], 512));
        for (const uint8_t type : t2[t].type) wall_bytes += (type & 0x70) ? 1 : 0;
        const auto it = channel4.find(std::make_tuple(t2[t].level, t2[t].coord[0], t2[t].coord[1], t2[t].coord[2]));
        assert(it != channel4.end());
        const float* xc = &t2[t].data[size_t(air::DumpChannel(h2, "xc")) * 512];
        assert(SameFloats(xc, it->second.data(), 512));   // xc is the committed x, channel 4
        for (int i = 0; i < 512; ++i) max_xc = std::max(max_xc, std::abs(xc[i]));
        const auto it5 = channel5.find(std::make_tuple(t2[t].level, t2[t].coord[0], t2[t].coord[1], t2[t].coord[2]));
        assert(it5 != channel5.end());
        const float* pc = &t2[t].data[size_t(air::DumpChannel(h2, "pc")) * 512];
        assert(SameFloats(pc, it5->second.data(), 512));   // pc is the commit's pressure impulse P, channel 5
        for (int i = 0; i < 512; ++i) max_pc = std::max(max_pc, std::abs(pc[i]));
    }
    assert(wall_bytes > 0 && max_xc > 0 && max_pc > 0);

    // during a step the new grid holds no committed x and no P: xc and pc are 0
    solver.begin_prescribed(2 * h, h);
    const fs::path f_step = kOut / "during_step.airdump";
    solver.dump(f_step.string());
    std::vector<air::DumpTileData> ts;
    const air::DumpHeader hs = air::ReadDumpFile(f_step.string(), ts);
    for (const air::DumpTileData& t : ts)
        for (int i = 0; i < 512; ++i)
            assert(t.data[size_t(air::DumpChannel(hs, "xc")) * 512 + i] == 0.f && t.data[size_t(air::DumpChannel(hs, "pc")) * 512 + i] == 0.f);

    // (d) the Python tools
    const std::string py = "python \"" + (kRoot / "tool" / "air_dump.py").string() + "\" ";
    const fs::path log1 = kOut / "air_dump_1.txt", log2 = kOut / "air_dump_2.txt", log_cut = kOut / "air_dump_cut.txt";
    assert(Run(py + "\"" + f1.string() + "\"", log1) == 0 && Run(py + "\"" + f2.string() + "\"", log2) == 0);
    const std::string out1 = ReadText(log1), out2 = ReadText(log2);
    assert(out1.find("AIRDUMP1") != std::string::npos && out1.find("channels u v w vor dye ") != std::string::npos);
    assert(out2.find("AIRDUMP2") != std::string::npos && out2.find("channels u v w vor dye xc pc ") != std::string::npos);
    const std::vector<char> b2 = ReadBytes(f2);
    WriteBytes(kOut / "cut_real.airdump", std::vector<char>(b2.begin(), b2.end() - 100));
    assert(Run(py + "\"" + (kOut / "cut_real.airdump").string() + "\"", log_cut) != 0);
    assert(ReadText(log_cut).find("truncated or corrupted") != std::string::npos);

    const fs::path log_cmp = kOut / "air_compare.txt";
    const std::string cmp = "python \"" + (kRoot / "tool" / "air_compare.py").string() + "\" \"" + d1.string() + "\" \"" + d2.string() + "\" --frames 0";
    assert(Run(cmp, log_cmp) == 0);
    const std::string table = ReadText(log_cmp);
    // the table: a header naming the shared channels (AIRDUMP1's five), then frame 0 with no tile in one file only, no type differing,
    // and every channel at relL2 0 and max 0
    assert(table.find("dye(relL2,max)") != std::string::npos && table.find("xc(relL2,max)") == std::string::npos);
    const size_t row = table.find("\n    0 ");
    assert(row != std::string::npos);
    int frame = -1, common = -1, symdiff = -1;
    double type_pct = -1;
    char rest[512] = {};
    assert(std::sscanf(table.c_str() + row + 1, "%d %d %d %lf %511[^\n]", &frame, &common, &symdiff, &type_pct, rest) == 5);
    assert(frame == 0 && common == int(h1.n_tiles) && symdiff == 0 && type_pct == 0.0);
    int zeros = 0;
    for (const char* p = rest; (p = std::strstr(p, "0.00e+00/0.00e+00")) != nullptr; p += 17) ++zeros;
    assert(zeros == 5);
}

int main() {
    fs::remove_all(kOut);   // no file of an earlier run may stand in for this one
    fs::create_directories(kOut);
    TestSynthetic();
    TestRefusals();
    TestSolverAndTools();
    std::puts("test_air_dump_v2: OK (AIRDUMP1 and AIRDUMP2 of one grid agree on u, v, w, vor, dye bit for bit; 13 refusals by the reader; the Python tools)");
    return 0;
}
