// The frame dumps read without Cirrus (doc/aero-s2-spec.md section 4.10, P14): AIRDUMP1 (src/air/air_dump.h's WriteDump, the
// channels u, v, w, vor, dye) and AIRDUMP2 (WriteDump2, whose header lists its channels: u, v, w, vor, dye, xc, pc) into plain
// structs. Header-only, standard library only, no Cirrus header, so that C++17 and C++20 code (S3's viewer, the tests, tools)
// may include it (test_air_dump_reader_cxx20 compiles it as C++20). The files are little-endian, as the writers write them.
// A file is refused, before any tile is read, as air::ReadDump refuses an AIRDUMP1 file: a name ending in .tmp (an unfinished
// write: the writers write <name>.tmp and rename it at the end), a file shorter than its header, a magic other than AIRDUMP1 and
// AIRDUMP2, a layout other than the writers' (AIRDUMP1: 8^3 cells and 5 channels; AIRDUMP2: dim^3 cells, 1 to 64 channels with
// non-empty printable tags), a negative tile count, and a tile count that does not match the file size (a truncated or
// corrupted file); each a std::runtime_error naming the file.
#pragma once
#include <cstdint>
#include <cstring>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace air {

// a dump's header: format 1 (AIRDUMP1) or 2 (AIRDUMP2); dim cells along a tile's edge (8) and cells per tile (512); h0, the
// level-0 cell size (m); the maximum level; the leaf tiles; the channels' tags in the order of the records (AIRDUMP1's are
// u, v, w, vor, dye)
struct DumpHeader {
    int format = 0;
    int dim = 0, cells = 0, max_level = -1;
    float h0 = 0;
    long long n_tiles = 0;
    std::vector<std::string> channels;
};

// one leaf tile: its coordinates at its level; the raw type byte of each cell (bits 0-3 Cirrus's CellType: 1 DIRICHLET,
// 2 INTERIOR, 4 NEUMANN; bits 4-6 the wall bits of the cell's lower x, y, z faces); the channels' values, channel c of cell i
// at data[c * cells + i], cell offset i = x * 64 + y * 8 + z for a tile of 8^3
struct DumpTileData {
    int coord[3] = {0, 0, 0}, level = 0;
    std::vector<uint8_t> type;
    std::vector<float> data;
};

namespace dump_reader_detail {

constexpr char kMagic1[8] = {'A', 'I', 'R', 'D', 'U', 'M', 'P', '1'};
constexpr char kMagic2[8] = {'A', 'I', 'R', 'D', 'U', 'M', 'P', '2'};
constexpr int kMaxChannels = 64;

[[noreturn]] inline void Refuse(const std::string& path, const std::string& why) {
    throw std::runtime_error("air dump reader: " + path + ": " + why);
}

template <class T>
inline void Read(std::ifstream& in, T& v, const std::string& path) {
    in.read(reinterpret_cast<char*>(&v), sizeof(T));
    if (!in) Refuse(path, "truncated file");
}

// the header and the byte count of one tile record, after the checks above; in is left at the first record
inline DumpHeader ReadHeader(std::ifstream& in, const std::string& path, uint64_t& record_bytes) {
    if (path.size() >= 4 && path.compare(path.size() - 4, 4, ".tmp") == 0) Refuse(path, "an unfinished dump (.tmp)");
    if (!in) Refuse(path, "cannot open");
    in.seekg(0, std::ios::end);
    const std::streamoff end = in.tellg();
    in.seekg(0, std::ios::beg);
    if (end < 0) Refuse(path, "cannot read its size");
    const uint64_t file_bytes = uint64_t(end);
    uint64_t header_bytes = 8 + 3 * sizeof(int32_t) + sizeof(float) + sizeof(int32_t) + sizeof(int64_t);   // AIRDUMP1's, 36
    if (file_bytes < header_bytes) Refuse(path, "shorter than a dump's header");
    char magic[8];
    in.read(magic, 8);
    DumpHeader h;
    int32_t dim = 0, cells = 0, max_level = 0, channels = 0;
    float h0 = 0;
    int64_t n_tiles = 0;
    if (std::memcmp(magic, kMagic1, 8) == 0) {
        h.format = 1;
        Read(in, dim, path), Read(in, channels, path), Read(in, cells, path);
        Read(in, h0, path), Read(in, max_level, path), Read(in, n_tiles, path);
        if (dim != 8 || channels != 5 || cells != 512) Refuse(path, "AIRDUMP1 layout mismatch (8^3 cells and 5 channels expected)");
        h.channels = {"u", "v", "w", "vor", "dye"};
    } else if (std::memcmp(magic, kMagic2, 8) == 0) {
        h.format = 2;
        header_bytes = 8 + 2 * sizeof(int32_t) + sizeof(float) + sizeof(int32_t) + sizeof(int64_t) + sizeof(int32_t);
        if (file_bytes < header_bytes) Refuse(path, "shorter than the AIRDUMP2 header");
        Read(in, dim, path), Read(in, cells, path), Read(in, h0, path), Read(in, max_level, path), Read(in, n_tiles, path);
        Read(in, channels, path);
        if (dim < 1 || dim > 64 || int64_t(cells) != int64_t(dim) * dim * dim) Refuse(path, "AIRDUMP2 layout mismatch (dim^3 cells per tile expected)");
        if (channels < 1 || channels > kMaxChannels) Refuse(path, "AIRDUMP2 channel count " + std::to_string(channels) + " outside 1 to 64");
        header_bytes += uint64_t(channels) * 8;
        if (file_bytes < header_bytes) Refuse(path, "shorter than the AIRDUMP2 header and its channel tags");
        for (int c = 0; c < channels; ++c) {
            char tag[8];
            in.read(tag, 8);
            if (!in) Refuse(path, "truncated file");
            std::string name;
            for (int k = 0; k < 8 && tag[k] != '\0'; ++k) {
                if (tag[k] < 0x21 || tag[k] > 0x7e) Refuse(path, "AIRDUMP2 channel tag " + std::to_string(c) + " is not printable ASCII");
                name += tag[k];
            }
            if (name.empty()) Refuse(path, "AIRDUMP2 channel tag " + std::to_string(c) + " is empty");
            h.channels.push_back(name);
        }
    } else {
        Refuse(path, "bad magic (neither AIRDUMP1 nor AIRDUMP2)");
    }
    if (n_tiles < 0) Refuse(path, "negative tile count " + std::to_string(n_tiles));
    record_bytes = 4 * sizeof(int32_t) + uint64_t(cells) + uint64_t(h.channels.size()) * uint64_t(cells) * sizeof(float);
    // the records must fill the rest of the file exactly; checked before anything is allocated, so a corrupted count is refused
    // here and not by std::bad_alloc
    const uint64_t rest = file_bytes - header_bytes;
    if (rest % record_bytes != 0 || uint64_t(n_tiles) != rest / record_bytes)
        Refuse(path, std::to_string(n_tiles) + " tiles in the header but " + std::to_string(rest) + " bytes of tile records (truncated or corrupted)");
    h.dim = dim, h.cells = cells, h.max_level = max_level, h.h0 = h0, h.n_tiles = n_tiles;
    return h;
}

}  // namespace dump_reader_detail

// the header of the dump at path, with the refusals above (the tiles are not read)
inline DumpHeader ReadDumpHeader(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    uint64_t record_bytes = 0;
    return dump_reader_detail::ReadHeader(in, path, record_bytes);
}

// the header and every tile of the dump at path (AIRDUMP1 or AIRDUMP2), in the file's order (level by level), with the refusals above
inline DumpHeader ReadDumpFile(const std::string& path, std::vector<DumpTileData>& tiles) {
    std::ifstream in(path, std::ios::binary);
    uint64_t record_bytes = 0;
    const DumpHeader h = dump_reader_detail::ReadHeader(in, path, record_bytes);
    const size_t n_channels = h.channels.size();
    tiles.assign(size_t(h.n_tiles), DumpTileData());
    for (DumpTileData& t : tiles) {
        int32_t head[4];
        in.read(reinterpret_cast<char*>(head), sizeof(head));
        t.coord[0] = head[0], t.coord[1] = head[1], t.coord[2] = head[2], t.level = head[3];
        t.type.resize(size_t(h.cells));
        t.data.resize(n_channels * size_t(h.cells));
        in.read(reinterpret_cast<char*>(t.type.data()), std::streamsize(t.type.size()));
        in.read(reinterpret_cast<char*>(t.data.data()), std::streamsize(t.data.size() * sizeof(float)));
        if (!in) dump_reader_detail::Refuse(path, "truncated file");
    }
    return h;
}

// the index of the channel tagged tag in the header's list, -1 when the dump has none
inline int DumpChannel(const DumpHeader& header, const std::string& tag) {
    for (size_t c = 0; c < header.channels.size(); ++c)
        if (header.channels[c] == tag) return int(c);
    return -1;
}

}  // namespace air
