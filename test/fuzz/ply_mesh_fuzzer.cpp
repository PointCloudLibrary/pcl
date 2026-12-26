// Fuzz target for the PLY mesh-read direction and the PLY write direction.
//
// The two directions are fuzzed independently, each driven by the same input:
// - Read direction: arbitrary bytes are parsed as a PLY file into a
//   pcl::PolygonMesh. The existing ply_reader_fuzzer only exercises the
//   point-cloud read path (PCLPointCloud2); this harness targets the rest of
//   the PLY parser: PolygonMesh parsing (face elements, list properties such
//   as vertex_indices, cameras, range_grid).
// - Write direction: a small pcl::PCLPointCloud2 is synthesised from the
//   input bytes and handed to pcl::PLYWriter in one of its storage formats.
//   Building the cloud here, instead of reusing the parse result, means the
//   writer is exercised on every input (not only on the subset that parses)
//   and also reaches field layouts the parser can never produce, where
//   offset, count and size fields disagree with each other. Such clouds must
//   stay memory-safe: reads that pcl::PCLPointCloud2::at rejects surface as
//   expected std::out_of_range exceptions, while any raw out-of-bounds
//   access remains a crash that ASAN reports.
//
// Entry points: pcl::PLYReader::read(file, pcl::PolygonMesh&) and
// pcl::PLYWriter::write(...).
//
// Usage pattern note: one reader instance per read call, mirroring
// pcl::io::loadPLYFile (ply_io.h constructs a local PLYReader per call).
// PLYReader carries per-read state (range_grid_), and the canonical pattern
// is a fresh instance per file rather than reuse across reads.
//
// The write-to-temp-file pattern matches the existing ply_reader_fuzzer
// harness convention in this directory.

#include <cstdint>
#include <cstdio>
#include <exception>
#include <vector>

#include <unistd.h>

#include <Eigen/Geometry>
#include <pcl/PCLPointCloud2.h>
#include <pcl/PCLPointField.h>
#include <pcl/PolygonMesh.h>
#include <pcl/io/ply_io.h>

namespace {

// Deterministic byte consumer: every synthesis decision is derived from the
// fuzz input, so a crashing input reproduces from its file alone.
class ByteCursor {
public:
    ByteCursor(const uint8_t *data, std::size_t size) : data_(data), size_(size) {}

    uint8_t
    next()
    {
      if (size_ == 0)
        return 0;
      const uint8_t byte = data_[pos_ % size_];
      ++pos_;
      return byte;
    }

    std::size_t
    below(std::size_t bound)
    {
      return bound == 0 ? 0 : next() % bound;
    }

  private:
    const uint8_t *data_;
    std::size_t size_;
    std::size_t pos_ = 0;
};

std::size_t
datatypeSize(uint8_t datatype)
{
  switch (datatype) {
    case pcl::PCLPointField::INT16:
    case pcl::PCLPointField::UINT16:
      return 2;
    case pcl::PCLPointField::INT32:
    case pcl::PCLPointField::UINT32:
    case pcl::PCLPointField::FLOAT32:
      return 4;
    case pcl::PCLPointField::INT64:
    case pcl::PCLPointField::UINT64:
    case pcl::PCLPointField::FLOAT64:
      return 8;
    case pcl::PCLPointField::BOOL: // may share a code with INT8/UINT8
      return 1;
    default: // INT8, UINT8, and unknown codes
      return 1;
  }
}

} // namespace

extern "C" int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size) {
    ByteCursor rnd(data, size);

    char filename[256], out_file[256];
    sprintf(filename, "/tmp/libfuzzer-plymesh.%d", getpid());
    sprintf(out_file, "/tmp/libfuzzer-plymesh-write.%d", getpid());

    // Read direction: arbitrary bytes through the PolygonMesh parser.
    {
        FILE *fp = fopen(filename, "wb");
        if (fp) {
            if (size != 0)
                fwrite(data, size, 1, fp);
            fclose(fp);
            pcl::PolygonMesh mesh;
            {
                pcl::PLYReader reader;
                (void) reader.read(filename, mesh);
            }
            unlink(filename);
        }
    }

    // Write direction: synthesise a cloud from the same input bytes. Roughly
    // seven in eight inputs produce a well-formed cloud so the writer runs
    // through its header and data loops; the rest carry one anomaly
    // (disagreeing offsets/step/size, oversized counts, unknown datatypes)
    // that must stay memory-safe on the write path.
    pcl::PCLPointCloud2 cloud;
    {
        const bool plausible = rnd.next() % 8 != 0;
        static const char *const kNames[] = {"x", "y", "z", "intensity", "r", "g", "b", "a"};
        static const uint8_t kDatatypes[] = {
            pcl::PCLPointField::FLOAT32, pcl::PCLPointField::FLOAT32,
            pcl::PCLPointField::UINT8, pcl::PCLPointField::INT32,
            pcl::PCLPointField::FLOAT64,
            42, // unknown datatype: the writer must not index through it
        };

        const std::size_t nfields = 1 + rnd.below(plausible ? 4 : 6);
        std::size_t step = 0;
        cloud.fields.resize(nfields);
        for (std::size_t f = 0; f < nfields; ++f) {
            auto &field = cloud.fields[f];
            field.name = kNames[rnd.below(8)];
            field.datatype = kDatatypes[rnd.below(plausible ? 5 : 6)];
            const std::size_t fsize = datatypeSize(field.datatype);
            field.count = static_cast<std::uint32_t>(1 + rnd.below(plausible ? 2u : 64u));
            field.offset = plausible
                               ? static_cast<std::uint32_t>(step)
                               : static_cast<std::uint32_t>(rnd.below(256));
            if (plausible && step + fsize * field.count < (1u << 12))
                step += fsize * field.count;
        }
        cloud.point_step = plausible ? static_cast<std::uint32_t>(step)
                                     : static_cast<std::uint32_t>(rnd.below(1u << 8));
        cloud.height = static_cast<std::uint32_t>(plausible ? 1 + rnd.below(2u) : 1 + rnd.below(4u));
        const std::size_t span = static_cast<std::size_t>(cloud.point_step) * cloud.height;
        const std::size_t cap = 1u << 16;
        const std::size_t max_width = plausible ? (span == 0 ? cap : cap / span)
                                                : (1 + rnd.below(4096u));
        cloud.width = static_cast<std::uint32_t>(1 + rnd.below(max_width < 16 ? max_width : 16));
        const std::size_t needed = span * cloud.width;
        const std::size_t actual = plausible ? needed : rnd.below(needed + 1);
        cloud.data.resize(actual);
        for (std::size_t i = 0; i < actual; ++i)
            cloud.data[i] = rnd.next();
    }

    const Eigen::Vector4f origin = Eigen::Vector4f::Zero();
    const Eigen::Quaternionf orientation = Eigen::Quaternionf::Identity();
    const bool binary = rnd.next() % 2 != 0;
    pcl::PLYWriter writer;
    try {
        (void) writer.write(out_file, cloud, origin, orientation, binary, binary);
    } catch (const std::exception &) {
        // Expected control flow: pcl::PCLPointCloud2::at reports disagreeing
        // layouts as std::out_of_range; memory-unsafe accesses would still
        // crash through here and be reported by ASAN.
    }
    unlink(out_file);
    return 0;
}
