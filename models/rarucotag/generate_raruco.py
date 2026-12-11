#!/usr/bin/env python3
"""
Generate the texture of a Multi-ID Recursive ArUco (RArUco) landing pad.

Based on cv::aruco2::getRArucoMarkerImage() from https://github.com/rmsalinas/aruco2
(R. Munoz-Salinas et al., "Recursive ArUco Markers: A Scalable Fiducial Marker
Design for Unmanned Aerial Vehicle Landing Pads", 2026), extended for 6-DoF
UAV precision-landing pose estimation by assigning a UNIQUE marker ID to the
parent (outer) marker and to each of the M*M nested child (inner) markers:

  - Parent (outer) marker: default ID 0 (4x4 data bits in DICT_APRILTAG_16h5)
  - Nested child markers:  default IDs 1..16 (row-major, top-to-bottom,
                           left-to-right), one inside each parent data bit.
  - Dual colour mode preserved: child markers placed inside a BLACK (0) parent
    bit are colour-inverted (white border + inverted bits), while child markers
    placed inside a WHITE (1) parent bit keep normal polarity (black border).
  - Outer border-ring margin (innerBorders=2) preserved so border-ring bit
    sampling (detectRArucoMarkers) cleanly decodes the parent marker at medium
    and high altitude while simultaneously decoding every visible child marker.

Usage:
    ./generate_raruco.py [-o raruco_16h5_multi.png]
                         [--dict DICT_APRILTAG_16h5]
                         [--outer-id 0]
                         [--inner-ids 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16]
                         [--same-id]
                         [--bit-size 30] [--inner-borders 2]
                         [--no-external-border]
"""
import argparse
import struct
import zlib

# Rotation-0 byte lists copied from rmsalinas/aruco2
# (src/aruco2_predefined_dictionaries_apriltag.hpp and _raruco.hpp).
# Bits are read MSB first, row-major (Dictionary::getBitsFromByteList).
APRILTAG_16h5_ROT0 = [
    (35, 27), (46, 165), (52, 106), (69, 185), (121, 166), (127, 107),
    (179, 88), (231, 69), (254, 89), (21, 109), (56, 11), (240, 171),
    (13, 132), (71, 54), (140, 114), (175, 16), (9, 60), (147, 180),
    (165, 3), (70, 143), (225, 55), (87, 149), (223, 66), (28, 29),
    (233, 220), (115, 173), (173, 95), (213, 48), (7, 202), (175, 46),
]

DICTIONARIES = {
    "DICT_APRILTAG_16h5": (4, APRILTAG_16h5_ROT0),
    "DICT_RARUCO_16h4": (4, [(75, 73), (40, 90), (161, 73), (90, 66), (165, 183)]),
}

WHITE, BLACK = 255, 0


def marker_bits(dict_name, marker_id):
    size, table = DICTIONARIES[dict_name]
    if not 0 <= marker_id < len(table):
        raise ValueError(f"id {marker_id} out of range for {dict_name} (0..{len(table) - 1})")
    bits = []
    for byte in table[marker_id]:
        for k in range(7, -1, -1):
            bits.append((byte >> k) & 1)
    bits = bits[: size * size]
    return [bits[r * size:(r + 1) * size] for r in range(size)]


def fiducial_marker_image(dict_name, marker_id):
    """getFiducialMarkerImage(..., bitSize=1, externalBorder=true)"""
    bits = marker_bits(dict_name, marker_id)
    n = len(bits)
    img = [[WHITE] * (n + 4) for _ in range(n + 4)]
    for r in range(1, n + 3):
        for c in range(1, n + 3):
            img[r][c] = BLACK
    for r in range(n):
        for c in range(n):
            img[r + 2][c + 2] = WHITE if bits[r][c] else BLACK
    return img


def padded_canonical_tile(dict_name, marker_id, inner_borders):
    """Canonical marker padded with (inner_borders - 1) extra white cells."""
    base = fiducial_marker_image(dict_name, marker_id)
    pad = inner_borders - 1
    n0 = len(base) + 2 * pad
    tile = [[WHITE] * n0 for _ in range(n0)]
    for r, row in enumerate(base):
        for c, val in enumerate(row):
            tile[r + pad][c + pad] = val
    return tile


def resize_nearest(img, factor):
    out = []
    for row in img:
        new_row = [v for v in row for _ in range(factor)]
        out.extend([list(new_row) for _ in range(factor)])
    return out


def raruco_multi_id_image(dict_name, outer_id, inner_ids, bit_size, inner_borders, external_border):
    """Render a depth-2 RArUco marker with distinct parent and child IDs."""
    assert inner_borders >= 1
    m_size, _ = DICTIONARIES[dict_name]
    expected_children = m_size * m_size
    if len(inner_ids) != expected_children:
        raise ValueError(f"Expected {expected_children} inner IDs for {m_size}x{m_size} grid, got {len(inner_ids)}")

    c0 = padded_canonical_tile(dict_name, outer_id, inner_borders)
    n0 = len(c0)

    # Prebuild canonical padded tiles for all child IDs
    child_tiles = {
        cid: padded_canonical_tile(dict_name, cid, inner_borders)
        for cid in set(inner_ids)
    }
    sp = n0
    cur = resize_nearest(c0, sp)

    # Embed each child marker inside its corresponding parent data bit (r_bit, c_bit)
    for r_bit in range(m_size):
        r = 1 + inner_borders + r_bit
        for c_bit in range(m_size):
            c = 1 + inner_borders + c_bit
            cid = inner_ids[r_bit * m_size + c_bit]
            child = child_tiles[cid]
            invert = c0[r][c] == BLACK
            for yy in range(sp):
                dst = cur[r * sp + yy]
                src = child[yy]
                for xx in range(sp):
                    dst[c * sp + xx] = 255 - src[xx] if invert else src[xx]

    b = len(cur) // n0
    remove = (inner_borders - int(external_border)) * b
    final = [row[remove:len(row) - remove] for row in cur[remove:len(cur) - remove]]
    return resize_nearest(final, bit_size) if bit_size > 1 else final, len(final), b


def write_png(path, img):
    h, w = len(img), len(img[0])
    # RGB (colour type 2) for maximum compatibility with Gazebo/Ogre2 loaders
    raw = b"".join(b"\x00" + bytes(v for v in row for _ in range(3)) for row in img)

    def chunk(tag, data):
        c = struct.pack(">I", len(data)) + tag + data
        return c + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)

    with open(path, "wb") as f:
        f.write(b"\x89PNG\r\n\x1a\n")
        f.write(chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0)))
        f.write(chunk(b"IDAT", zlib.compress(raw, 9)))
        f.write(chunk(b"IEND", b""))


def default_inner_ids(dict_name, outer_id):
    m_size, table = DICTIONARIES[dict_name]
    needed = m_size * m_size
    candidates = [i for i in range(len(table)) if i != outer_id]
    if len(candidates) < needed:
        raise ValueError(
            f"Dictionary {dict_name} only has {len(table)} IDs, cannot assign "
            f"1 outer + {needed} unique inner IDs"
        )
    return candidates[:needed]


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--dict", default="DICT_APRILTAG_16h5", choices=sorted(DICTIONARIES))
    p.add_argument("--outer-id", "--id", dest="outer_id", type=int, default=0,
                   help="Marker ID of the outer (parent) marker (default: 0)")
    p.add_argument("--inner-ids", type=int, nargs="+", default=None,
                   help="16 distinct marker IDs for the 4x4 nested inner markers (row-major). "
                        "Defaults to 1..16 when --outer-id is 0.")
    p.add_argument("--same-id", action="store_true",
                   help="Embed --outer-id in all inner cells too (original single-ID RArUco).")
    p.add_argument("--bit-size", type=int, default=30)
    p.add_argument("--inner-borders", type=int, default=2)
    p.add_argument("--no-external-border", action="store_true")
    p.add_argument("-o", "--output", default="raruco_16h5_multi.png")
    a = p.parse_args()

    m_size, _ = DICTIONARIES[a.dict]
    if a.same_id:
        inner_ids = [a.outer_id] * (m_size * m_size)
    elif a.inner_ids is not None:
        inner_ids = list(a.inner_ids)
        all_ids = [a.outer_id] + inner_ids
        if len(set(all_ids)) != len(all_ids):
            raise ValueError(f"Parent and child IDs must all be distinct; got {all_ids}")
    else:
        inner_ids = default_inner_ids(a.dict, a.outer_id)

    img, cells, cells_per_big_cell = raruco_multi_id_image(
        a.dict, a.outer_id, inner_ids, a.bit_size, a.inner_borders, not a.no_external_border
    )
    write_png(a.output, img)
    print(
        f"{a.output}: {len(img)}x{len(img)} px, {cells}x{cells} cells "
        f"({cells // cells_per_big_cell} outer-level cells of {cells_per_big_cell} sub-cells), "
        f"outer_id={a.outer_id}, inner_ids={inner_ids}"
    )


if __name__ == "__main__":
    main()
