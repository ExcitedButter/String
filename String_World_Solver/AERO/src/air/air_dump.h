// AIRDUMP1: the air solver's frame dump, our replacement for Cirrus's VTK output.
// Header-only so that the pristine oracle build (xmake, a separate clone of Cirrus) can include the
// same file and the two builds write byte-compatible dumps (doc/aero-s1-measurements.md, section 2).
// Reader: tool/air_dump.py.
// AIRDUMP2 (doc/aero-s2-spec.md section 4.10, P14), at the end of this file: the box scenes' dump with a header that lists its
// channels and the committed x_c; readers: src/air/air_dump_reader.h (standard library only, both formats), tool/air_dump.py.
#pragma once
#include "HAGrid.h"
#include "PoissonTile.h"
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <exception>
#include <filesystem>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace air {

constexpr int kDumpDim = 8;
constexpr int kDumpCells = 512;
constexpr int kDumpChannels = 5;
inline constexpr int kDumpSourceChannels[kDumpChannels] = {6, 7, 8, 9, 10};   // u v w vor dye
constexpr char kDumpMagic[8] = {'A', 'I', 'R', 'D', 'U', 'M', 'P', '1'};
// bytes on disk: the header (magic, dim, channels, cells, h0, max level, tile count) and one tile record
// (coordinates and level, cell types, channels)
constexpr uint64_t kDumpHeaderBytes = 8 + 3 * sizeof(int32_t) + sizeof(float) + sizeof(int32_t) + sizeof(int64_t);
constexpr uint64_t kDumpRecordBytes = 4 * sizeof(int32_t) + kDumpCells + uint64_t(kDumpChannels) * kDumpCells * sizeof(float);
static_assert(kDumpHeaderBytes == 36 && kDumpRecordBytes == 10768, "AIRDUMP1 layout (src/air/README.md)");

struct DumpTile {
    int32_t coord[3];
    int32_t level;
    uint8_t type[kDumpCells];
    float data[kDumpChannels][kDumpCells];
};

struct Dump {
    float h0 = 0;
    int32_t max_level = -1;
    std::vector<DumpTile> tiles;
};

template <class T>
inline void write_pod(std::ostream& out, const T& v) { out.write(reinterpret_cast<const char*>(&v), sizeof(T)); }
template <class T>
inline void read_pod(std::istream& in, T& v) {
    in.read(reinterpret_cast<char*>(&v), sizeof(T));
    if (!in) throw std::runtime_error("air::ReadDump: truncated file");
}

// Writes every LEAF tile of the holder. Writes to <path>.tmp and renames at the end, so a
// file that exists under its final name is complete.
inline void WriteDump(std::shared_ptr<HAHostTileHolder<PoissonTile<float>>> holder, const std::filesystem::path& path) {
    using Tile = PoissonTile<float>;
    static_assert(Tile::SIZE == kDumpCells && Tile::DIM == kDumpDim, "dump layout assumes 8^3 tiles");
    static_assert(Tile::u_channel == kDumpSourceChannels[0] && Tile::v_channel == kDumpSourceChannels[1] &&
                      Tile::w_channel == kDumpSourceChannels[2] && Tile::vor_channel == kDumpSourceChannels[3] &&
                      Tile::dye_channel == kDumpSourceChannels[4],
                  "the dump's channels are the tile's u, v, w, vorticity and dye");
    std::filesystem::path tmp = path;   // appended as a path, so a wide name is not narrowed
    tmp += ".tmp";
    std::ofstream out(tmp, std::ios::binary);
    if (!out) throw std::runtime_error("air::WriteDump: cannot open " + tmp.string());

    int64_t n_tiles = 0;
    for (int level = 0; level <= holder->mMaxLevel; ++level)
        for (const auto& info : holder->mHostLevels[level]) if (info.isLeaf()) ++n_tiles;

    out.write(kDumpMagic, 8);
    write_pod(out, int32_t(kDumpDim));
    write_pod(out, int32_t(kDumpChannels));
    write_pod(out, int32_t(kDumpCells));
    write_pod(out, float(holder->mH0));
    write_pod(out, int32_t(holder->mMaxLevel));
    write_pod(out, n_tiles);

    for (int level = 0; level <= holder->mMaxLevel; ++level) {
        for (const auto& info : holder->mHostLevels[level]) {
            if (!info.isLeaf()) continue;
            const Tile& tile = info.tile();
            const int32_t head[4] = {info.mTileCoord[0], info.mTileCoord[1], info.mTileCoord[2], info.mLevel};
            out.write(reinterpret_cast<const char*>(head), sizeof(head));
            out.write(reinterpret_cast<const char*>(tile.mCellType), kDumpCells);
            for (int c = 0; c < kDumpChannels; ++c)
                out.write(reinterpret_cast<const char*>(tile.mData[kDumpSourceChannels[c]]), kDumpCells * sizeof(float));
        }
    }
    out.close();
    if (!out) throw std::runtime_error("air::WriteDump: write failed " + tmp.string());
    std::filesystem::rename(tmp, path);
}

// WriteDump for the solver's output thread (FluidEuler::Output): a failed write is reported on stderr
// and the run goes on, where an exception leaving the thread would end the process (std::terminate).
inline void WriteDumpNoThrow(std::shared_ptr<HAHostTileHolder<PoissonTile<float>>> holder, const std::filesystem::path& path) {
    try {
        WriteDump(std::move(holder), path);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "air::WriteDump failed: %s\n", e.what());
    }
}

inline Dump ReadDump(const std::filesystem::path& path) {
    if (path.extension() == ".tmp") throw std::runtime_error("air::ReadDump: refusing an unfinished dump " + path.string());
    std::ifstream in(path, std::ios::binary);
    if (!in) throw std::runtime_error("air::ReadDump: cannot open " + path.string());
    char magic[8];
    in.read(magic, 8);
    if (!in || std::memcmp(magic, kDumpMagic, 8) != 0) throw std::runtime_error("air::ReadDump: bad magic in " + path.string());
    int32_t dim, channels, cells, max_level; float h0; int64_t n_tiles;
    read_pod(in, dim); read_pod(in, channels); read_pod(in, cells);
    if (dim != kDumpDim || channels != kDumpChannels || cells != kDumpCells)
        throw std::runtime_error("air::ReadDump: layout mismatch in " + path.string());
    read_pod(in, h0); read_pod(in, max_level); read_pod(in, n_tiles);
    if (n_tiles < 0) throw std::runtime_error("air::ReadDump: bad tile count in " + path.string());
    // the records must fill the rest of the file exactly; checked before the tiles are allocated, so a
    // corrupted count is refused here instead of failing in resize() with std::bad_alloc
    const uint64_t record_bytes = std::filesystem::file_size(path) - kDumpHeaderBytes;
    if (record_bytes % kDumpRecordBytes != 0 || uint64_t(n_tiles) != record_bytes / kDumpRecordBytes)
        throw std::runtime_error("air::ReadDump: " + std::to_string(n_tiles) + " tiles in the header but " +
                                 std::to_string(record_bytes) + " bytes of tile records in " + path.string() +
                                 " (truncated or corrupted)");
    Dump d; d.h0 = h0; d.max_level = max_level; d.tiles.resize(size_t(n_tiles));
    for (auto& t : d.tiles) {
        int32_t head[4];
        in.read(reinterpret_cast<char*>(head), sizeof(head));
        in.read(reinterpret_cast<char*>(t.type), kDumpCells);
        in.read(reinterpret_cast<char*>(t.data), sizeof(t.data));
        if (!in) throw std::runtime_error("air::ReadDump: truncated file " + path.string());
        t.coord[0] = head[0]; t.coord[1] = head[1]; t.coord[2] = head[2]; t.level = head[3];
    }
    return d;
}

// AIRDUMP2 (S2 section 4.10, P14): the frame dump of air::AirSolver's runs (the box scenes with sheets or solids, air_run's loop;
// dump_format 2), beside AIRDUMP1, which stays as it is for SMOKESPHERE and the oracle. Little-endian: the magic AIRDUMP2,
// int32 dim (8), int32 cells per tile (512), float32 h0, int32 max level, int64 tile count, int32 n_channels and n_channels
// channel tags of 8 bytes each (ASCII, zero-padded); then one record per leaf tile, level by level: int32 tile coordinates x3,
// int32 level, uint8 cell type x512 (the raw byte: bits 0-3 Cirrus's CellType, bits 4-6 the wall bits), float32 data
// n_channels x 512 (cell offset i*64 + j*8 + k). The channels: u, v, w (the velocity on each cell's lower faces), vor, dye, xc, the
// grid's committed x (channel 4 after a commit, S2 section 4.3: the flow map's gauge, CM section 7.7), and pc, the commit's pressure
// impulse per cell P (channel 5 after a commit with a sheet, S2 section 4.3 v0.4: the pressure is p = -rho pc / h); each 0 on a grid
// that holds none (before the first commit, during a step; pc also after a commit without a sheet). 92 header bytes and 14,864 bytes
// per tile. Readers: src/air/air_dump_reader.h (both formats, standard library only) and tool/air_dump.py
constexpr char kDump2Magic[8] = {'A', 'I', 'R', 'D', 'U', 'M', 'P', '2'};
constexpr int kDump2Channels = 7;
inline constexpr char kDump2Tags[kDump2Channels][8] = {{'u'}, {'v'}, {'w'}, {'v', 'o', 'r'}, {'d', 'y', 'e'}, {'x', 'c'}, {'p', 'c'}};
inline constexpr int kDump2SourceChannels[kDump2Channels] = {6, 7, 8, 9, 10, 4, 5};   // u v w vor dye xc pc
constexpr uint64_t kDump2HeaderBytes = 8 + 2 * sizeof(int32_t) + sizeof(float) + sizeof(int32_t) + sizeof(int64_t) + sizeof(int32_t) +
                                       uint64_t(kDump2Channels) * 8;
constexpr uint64_t kDump2RecordBytes = 4 * sizeof(int32_t) + kDumpCells + uint64_t(kDump2Channels) * kDumpCells * sizeof(float);
static_assert(kDump2HeaderBytes == 92 && kDump2RecordBytes == 14864, "AIRDUMP2 layout (src/air/README.md)");

// Writes every LEAF tile of the holder as AIRDUMP2; has_xc: the grid's channel 4 holds its committed x (else xc is written as 0);
// has_pc: its channel 5 holds its commit's pressure impulse P (else pc is written as 0). Writes to <path>.tmp and renames it at the
// end, as WriteDump
inline void WriteDump2(std::shared_ptr<HAHostTileHolder<PoissonTile<float>>> holder, const std::filesystem::path& path, bool has_xc, bool has_pc) {
    using Tile = PoissonTile<float>;
    static_assert(Tile::SIZE == kDumpCells && Tile::DIM == kDumpDim, "dump layout assumes 8^3 tiles");
    static_assert(Tile::u_channel == kDump2SourceChannels[0] && Tile::v_channel == kDump2SourceChannels[1] &&
                      Tile::w_channel == kDump2SourceChannels[2] && Tile::vor_channel == kDump2SourceChannels[3] &&
                      Tile::dye_channel == kDump2SourceChannels[4] && Tile::z_channel == kDump2SourceChannels[5] &&
                      Tile::tmp_channel == kDump2SourceChannels[6],
                  "the dump's channels are the tile's u, v, w, vorticity, dye, the committed x (channel 4) and P (channel 5)");
    std::filesystem::path tmp = path;
    tmp += ".tmp";
    std::ofstream out(tmp, std::ios::binary);
    if (!out) throw std::runtime_error("air::WriteDump2: cannot open " + tmp.string());

    int64_t n_tiles = 0;
    for (int level = 0; level <= holder->mMaxLevel; ++level)
        for (const auto& info : holder->mHostLevels[level]) if (info.isLeaf()) ++n_tiles;

    out.write(kDump2Magic, 8);
    write_pod(out, int32_t(kDumpDim));
    write_pod(out, int32_t(kDumpCells));
    write_pod(out, float(holder->mH0));
    write_pod(out, int32_t(holder->mMaxLevel));
    write_pod(out, n_tiles);
    write_pod(out, int32_t(kDump2Channels));
    for (int c = 0; c < kDump2Channels; ++c) out.write(kDump2Tags[c], 8);

    static const float zeros[kDumpCells] = {};
    for (int level = 0; level <= holder->mMaxLevel; ++level) {
        for (const auto& info : holder->mHostLevels[level]) {
            if (!info.isLeaf()) continue;
            const Tile& tile = info.tile();
            const int32_t head[4] = {info.mTileCoord[0], info.mTileCoord[1], info.mTileCoord[2], info.mLevel};
            out.write(reinterpret_cast<const char*>(head), sizeof(head));
            out.write(reinterpret_cast<const char*>(tile.mCellType), kDumpCells);
            for (int c = 0; c < kDump2Channels; ++c) {
                const bool zero = (kDump2SourceChannels[c] == Tile::z_channel && !has_xc) || (kDump2SourceChannels[c] == Tile::tmp_channel && !has_pc);
                out.write(reinterpret_cast<const char*>(zero ? zeros : tile.mData[kDump2SourceChannels[c]]), kDumpCells * sizeof(float));
            }
        }
    }
    out.close();
    if (!out) throw std::runtime_error("air::WriteDump2: write failed " + tmp.string());
    std::filesystem::rename(tmp, path);
}

}  // namespace air
