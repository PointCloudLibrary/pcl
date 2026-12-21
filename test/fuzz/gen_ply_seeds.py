#!/usr/bin/env python3
"""Generate the binary PLY seeds for ply_mesh_fuzzer.

Checked-in binary blobs are hard to review: this script states the content and
purpose of each seed as code and rebuilds them byte-for-byte at OSS-Fuzz build
time (test/fuzz/build.sh runs it before zipping the corpus). The ASCII seeds
stay checked in under ply_seed_corpus/ as plain text.

Usage: python3 gen_ply_seeds.py <output-directory>
"""

import os
import struct
import sys

# (0,0,0), (1,0,0), (0.5,1,0): a minimal triangle that parses as a PolygonMesh
# with a single face, covering the binary_little_endian and binary_big_endian
# reader layouts and the matching writer output formats.
VERTICES = [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.5, 1.0, 0.0)]
FACE_INDICES = (0, 1, 2)  # one triangle over all three vertices

HEADER_TEMPLATE = (
    "ply\n"
    "format {fmt} 1.0\n"
    "element vertex 3\n"
    "property float x\n"
    "property float y\n"
    "property float z\n"
    "element face 1\n"
    "property list uchar int vertex_indices\n"
    "end_header\n"
)


def build(fmt, endian):
    out = HEADER_TEMPLATE.format(fmt=fmt).encode("ascii")
    for x, y, z in VERTICES:
        out += struct.pack(endian + "fff", x, y, z)
    out += struct.pack(endian + "B", len(FACE_INDICES))
    for index in FACE_INDICES:
        out += struct.pack(endian + "i", index)
    return out


def main():
    if len(sys.argv) != 2:
        sys.exit("usage: gen_ply_seeds.py <output-directory>")
    out_dir = sys.argv[1]
    os.makedirs(out_dir, exist_ok=True)
    seeds = {
        "binary_little_endian_mesh.ply": build("binary_little_endian", "<"),
        "binary_big_endian_mesh.ply": build("binary_big_endian", ">"),
    }
    for name, blob in seeds.items():
        with open(os.path.join(out_dir, name), "wb") as f:
            f.write(blob)


if __name__ == "__main__":
    main()
