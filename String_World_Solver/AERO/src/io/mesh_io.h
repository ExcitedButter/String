#pragma once
// Output writers (doc/al-ipc-implementation-spec.md §5.4 / §6.11): bgeo via HouGeoIO for
// Houdini, obj as a lowest-common-denominator surface format, CSV for per-step statistics.
#include <Eigen/Core>
#include <fstream>
#include <map>
#include <string>
#include <vector>

namespace cs {

// Tetrahedral mesh with optional per-point scalar/vector attributes.
void write_bgeo_tets(const std::string& path, const Eigen::Matrix3Xd& V, const Eigen::Matrix4Xi& T,
                     const std::map<std::string, Eigen::VectorXd>& point_scalars = {},
                     const std::map<std::string, Eigen::Matrix3Xd>& point_vectors = {});

// Triangle mesh (surface export) with optional attributes.
void write_bgeo_tris(const std::string& path, const Eigen::Matrix3Xd& V, const Eigen::Matrix3Xi& F,
                     const std::map<std::string, Eigen::VectorXd>& point_scalars = {},
                     const std::map<std::string, Eigen::Matrix3Xd>& point_vectors = {});

void write_obj_tris(const std::string& path, const Eigen::Matrix3Xd& V, const Eigen::Matrix3Xi& F);

// Append-only CSV with a fixed header. open() truncates the file and writes the header; row()
// appends one line to the writer's own buffer (values.size() must equal the column count);
// flush() hands the buffered rows to the stream in one write (the stream has no buffer of its own) and flushes it; the file is
// opened in text mode, so on MSVC the C runtime passes the bytes on in chunks of 5 KB (a flush of more than that is several OS
// writes, and a kill inside one can leave the last line cut: read_csv of tool/aero_s7.py drops it); the
// destructor (and a re-open) flushes. So the file holds whole rows only: a process killed
// between two flushes loses the rows since the last flush, never leaves half a row (S7 Task 17's
// fix round, its review's I-1). cs_run flushes every step, the coupled runner once a frame. A
// failed write is reported by the next row() (std::runtime_error); flush() does not throw (the
// runners' fatal handlers call it).
class CsvWriter {
public:
    CsvWriter() = default;
    ~CsvWriter();
    CsvWriter(const CsvWriter&) = delete;
    CsvWriter& operator=(const CsvWriter&) = delete;
    CsvWriter(CsvWriter&&) = default;
    CsvWriter& operator=(CsvWriter&& other);   // flushes this writer's pending rows first (a defaulted one dropped them)
    void open(const std::string& path, const std::vector<std::string>& columns);
    void row(const std::vector<double>& values);
    void flush();
    bool is_open() const { return out_.is_open(); }
    const std::string& path() const { return path_; }
private:
    std::string path_;
    std::vector<std::string> columns_;
    bool header_written_ = false;
    std::ofstream out_;
    std::string pending_;   // the rows since the last flush, whole lines
};

}  // namespace cs
