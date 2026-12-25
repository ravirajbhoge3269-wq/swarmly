#!/usr/bin/env python3
"""Generate printable AprilTags and Map layout for IDs 0 to 7.

Generates:
  1. apriltags_map.svg         - Network map showing physical layout & distances
  2. printable_tags_sheet.pdf   - Printable A4 PDF (2 pages, 4 tags each) at true size
  3. tag_0.svg .. tag_7.svg    - Individual tag SVG files at 60mm scale
"""
import argparse

import cv2

# 8 Nodes matching demo map layout (col, row)
MAP_NODES = {
    0: {'col': 0, 'row': 1, 'name': 'Top Left'},
    1: {'col': 0, 'row': 2, 'name': 'Mid Left (Junction)'},
    2: {'col': 0, 'row': 3, 'name': 'Bottom Left'},
    3: {'col': 1, 'row': 2, 'name': 'Center'},
    4: {'col': 2, 'row': 2, 'name': 'Mid Right (Junction)'},
    5: {'col': 2, 'row': 1, 'name': 'Upper Right'},
    6: {'col': 2, 'row': 0, 'name': 'Top Right (Junction)'},
    7: {'col': 3, 'row': 0, 'name': 'Far Top Right'},
}

MAP_EDGES = [
    (0, 1), (1, 2), (1, 3), (3, 4), (4, 5), (5, 6), (6, 7)
]

# Real tag36h11 patterns from OpenCV: 8x8 modules, 1 = black
_TAG_DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
TAG_PATTERNS = {
    i: (cv2.aruco.generateImageMarker(_TAG_DICT, i, 8) == 0).astype(int).tolist()
    for i in range(8)
}


def svg_tag(tag_id, tag_size_mm, unit="mm"):
    """SVG for one tag. tag_size_mm is the black square; a white border is added.

    Use unit="" when nesting inside another SVG, so its viewBox sets the scale.
    """
    module_size = tag_size_mm / 8.0
    full_size = tag_size_mm + 2 * module_size

    parts = [f'<rect x="0" y="0" width="{full_size}" height="{full_size}" fill="#FFFFFF" />']

    pattern = TAG_PATTERNS[tag_id]
    for y in range(8):
        for x in range(8):
            if pattern[y][x] == 1:
                mx, my = x * module_size + module_size, y * module_size + module_size
                parts.append(f'<rect x="{mx}" y="{my}" width="{module_size}" height="{module_size}" fill="#000000" />')

    return f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {full_size} {full_size}" width="{full_size}{unit}" height="{full_size}{unit}">\n' + '\n'.join(parts) + '\n</svg>'


def create_individual_tags(tag_size_mm):
    """Save individual SVG files tag_0.svg .. tag_7.svg"""
    for tag_id in range(8):
        code = svg_tag(tag_id, tag_size_mm)
        filename = f"tag_{tag_id}.svg"
        with open(filename, 'w') as f:
            f.write(code)
    print(f"Saved individual SVG files: tag_0.svg through tag_7.svg ({tag_size_mm}mm)")


def create_printable_sheet(tag_size_mm, output_path="printable_tags_sheet.pdf"):
    """Create a vector A4 PDF, 4 tags per page, at true physical size."""
    a4_w, a4_h = 210, 297
    module = tag_size_mm / 8.0
    outer = tag_size_mm + 2 * module      # cut size, including white border
    gap_x, gap_y, top = 10, 16, 35
    left = (a4_w - 2 * outer - gap_x) / 2
    if left < 5 or top + 2 * outer + gap_y > a4_h - 30:
        raise ValueError(f"{tag_size_mm}mm tags do not fit 4 per A4 page")

    pages = []
    for first in range(0, 8, 4):
        # Coordinates below are mm from the bottom left of the page
        ops = [f"{72 / 25.4:.8f} 0 0 {72 / 25.4:.8f} 0 0 cm"]

        def text(x, y, size, msg):
            ops.append(f"BT /F1 {size} Tf {x:.3f} {y:.3f} Td ({msg}) Tj ET")

        text(left, a4_h - 18, 5, f"AprilTag tag36h11 - IDs {first} to {first + 3}")
        text(left, a4_h - 25, 3.5, f"Print at 100% / Actual size. Black square = {tag_size_mm} mm. Cut on the grey line.")
        for i in range(4):
            tag_id = first + i
            x = left + (i % 2) * (outer + gap_x)
            y = a4_h - top - (i // 2) * (outer + gap_y) - outer
            ops.append(f"0.7 G 0.2 w {x:.3f} {y:.3f} {outer:.3f} {outer:.3f} re S")
            # Black square first, then white cells: no hairline gaps between modules
            ops.append(f"0 g {x + module:.3f} {y + module:.3f} {tag_size_mm} {tag_size_mm} re f 1 g")
            for r, row in enumerate(TAG_PATTERNS[tag_id]):
                for c, black in enumerate(row):
                    if not black:
                        ops.append(f"{x + (c + 1) * module:.3f} {y + (8 - r) * module:.3f} {module} {module} re")
            ops.append("f 0 g")
            text(x, y - 5, 4, f"ID {tag_id}")
        ops.append(f"0 G 0.3 w {left} 20 m {left + 100} 20 l S")
        for x in (left, left + 100):
            ops.append(f"{x} 18 m {x} 22 l S")
        text(left, 12, 3.5, "Check: this line must measure exactly 100 mm")
        pages.append("\n".join(ops).encode("ascii"))

    kids = " ".join(f"{4 + 2 * i} 0 R" for i in range(len(pages)))
    objs = [b"<< /Type /Catalog /Pages 2 0 R >>",
            f"<< /Type /Pages /Kids [{kids}] /Count {len(pages)} >>".encode(),
            b"<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica >>"]
    for i, content in enumerate(pages):
        objs.append(f"<< /Type /Page /Parent 2 0 R /MediaBox [0 0 {a4_w * 72 / 25.4:.4f} {a4_h * 72 / 25.4:.4f}] "
                    f"/Resources << /Font << /F1 3 0 R >> >> /Contents {5 + 2 * i} 0 R >>".encode())
        objs.append(f"<< /Length {len(content)} >>\nstream\n".encode() + content + b"\nendstream")
    pdf, offsets = b"%PDF-1.4\n", []
    for i, obj in enumerate(objs, 1):
        offsets.append(len(pdf))
        pdf += f"{i} 0 obj\n".encode() + obj + b"\nendobj\n"
    xref = len(pdf)
    pdf += f"xref\n0 {len(objs) + 1}\n0000000000 65535 f \n".encode()
    pdf += b"".join(f"{o:010d} 00000 n \n".encode() for o in offsets)
    pdf += f"trailer << /Size {len(objs) + 1} /Root 1 0 R >>\nstartxref\n{xref}\n%%EOF\n".encode()
    with open(output_path, "wb") as f:
        f.write(pdf)
    print(f"Saved A4 printable sheet to {output_path}")


def create_demo_map_svg(tag_size_mm=60, edge_dist_mm=150, output_path="apriltags_map.svg"):
    """Generate layout map for web/reference."""
    grid_dx = tag_size_mm + edge_dist_mm
    grid_dy = tag_size_mm + edge_dist_mm

    margin = 50
    width = margin * 2 + 3 * grid_dx + tag_size_mm
    height = margin * 2 + 3 * grid_dy + tag_size_mm + 40

    svg = []
    svg.append('<?xml version="1.0" encoding="UTF-8"?>')
    svg.append(f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">')
    svg.append('  <style>')
    svg.append('    .title { font-family: Arial; font-size: 18px; font-weight: bold; fill: #2c3e50; }')
    svg.append('    .subtitle { font-family: Arial; font-size: 12px; fill: #7f8c8d; }')
    svg.append('    .edge-line { stroke: #2c3e50; stroke-width: 3; }')
    svg.append('    .dist-label { font-family: Arial; font-size: 11px; fill: #e67e22; font-weight: bold; }')
    svg.append('    .tag-label { font-family: Arial; font-size: 12px; font-weight: bold; fill: #2c3e50; }')
    svg.append('  </style>')

    svg.append(f'  <text x="{width/2}" y="25" text-anchor="middle" class="title">AprilTag Navigation Map</text>')
    svg.append(f'  <text x="{width/2}" y="42" text-anchor="middle" class="subtitle">Tags: {tag_size_mm}mm | Spacing: {grid_dx}mm</text>')

    node_pos = {}
    for tag_id, info in MAP_NODES.items():
        x = margin + info['col'] * grid_dx
        y = margin + 40 + info['row'] * grid_dy
        node_pos[tag_id] = (x, y)

    for u, v in MAP_EDGES:
        x1, y1 = node_pos[u]
        x2, y2 = node_pos[v]
        cx1, cy1 = x1 + tag_size_mm / 2, y1 + tag_size_mm / 2
        cx2, cy2 = x2 + tag_size_mm / 2, y2 + tag_size_mm / 2

        svg.append(f'  <line x1="{cx1}" y1="{cy1}" x2="{cx2}" y2="{cy2}" class="edge-line" />')
        mid_x, mid_y = (cx1 + cx2) / 2, (cy1 + cy2) / 2
        offset_y = -8 if cx1 != cx2 else 0
        offset_x = 12 if cy1 != cy2 else 0
        svg.append(f'  <text x="{mid_x + offset_x}" y="{mid_y + offset_y}" text-anchor="middle" class="dist-label">{edge_dist_mm}mm</text>')

    for tag_id, (x, y) in node_pos.items():
        tag_svg_code = svg_tag(tag_id, tag_size_mm, unit="")
        border = tag_size_mm / 8.0
        svg.append(f'  <g transform="translate({x - border}, {y - border})">\n{tag_svg_code}\n</g>')
        svg.append(f'  <text x="{x + tag_size_mm/2}" y="{y + tag_size_mm + 16}" text-anchor="middle" class="tag-label">ID {tag_id}</text>')

    svg.append('</svg>')

    with open(output_path, 'w') as f:
        f.write('\n'.join(svg))
    print(f"Generated layout map: {output_path}")


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--size', type=int, default=60, help='Tag size in mm')
    parser.add_argument('--dist', type=int, default=150, help='Edge distance in mm')
    args = parser.parse_args()

    create_individual_tags(args.size)
    create_printable_sheet(args.size)
    create_demo_map_svg(args.size, args.dist)