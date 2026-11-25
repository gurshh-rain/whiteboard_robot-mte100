import math
import sys
from pathlib import Path

import cv2 as cv
import numpy as np

MIN_STROKE_PIXELS = 15   # drop specks and thinning spurs shorter than this
SIMPLIFY_PIXELS = 1.0    # max deviation when reducing points along a stroke
CORNER_ANGLE_DEG = 50    # turns sharper than this end the stroke (matches main.cpp)
MERGE_PIXELS = 5         # dilation that fuses Canny's two edges per drawn line
MAX_HOLE_AREA = 150      # fill gaps this small so corners don't thin into knots

NEIGHBOURS = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]


def thin(binary):
    """Zhang-Suen thinning: reduce white regions to 1-pixel centerlines."""
    img = (binary > 0).astype(np.uint8)
    img = np.pad(img, 1)
    changed = True
    while changed:
        changed = False
        for step in range(2):
            p2 = img[:-2, 1:-1]; p3 = img[:-2, 2:]; p4 = img[1:-1, 2:]
            p5 = img[2:, 2:]; p6 = img[2:, 1:-1]; p7 = img[2:, :-2]
            p8 = img[1:-1, :-2]; p9 = img[:-2, :-2]
            ring = [p2, p3, p4, p5, p6, p7, p8, p9, p2]
            count = sum(ring[:8])
            transitions = sum(((ring[i] == 0) & (ring[i + 1] == 1)) for i in range(8))
            if step == 0:
                side = (p2 * p4 * p6 == 0) & (p4 * p6 * p8 == 0)
            else:
                side = (p2 * p4 * p8 == 0) & (p2 * p6 * p8 == 0)
            remove = (img[1:-1, 1:-1] == 1) & (count >= 2) & (count <= 6) & (transitions == 1) & side
            if remove.any():
                img[1:-1, 1:-1][remove] = 0
                changed = True
    return img[1:-1, 1:-1]


def trace_strokes(skeleton):
    """Walk the skeleton into polylines of (x, y) pixels, each pixel used once."""
    height, width = skeleton.shape
    pixels = {(int(r), int(c)) for r, c in zip(*np.nonzero(skeleton))}

    def neighbours(p):
        return [(p[0] + dr, p[1] + dc) for dr, dc in NEIGHBOURS if (p[0] + dr, p[1] + dc) in pixels]

    visited = set()
    strokes = []
    # Start from line ends first so open lines are drawn end to end, then loops.
    ends = [p for p in pixels if len(neighbours(p)) == 1]
    starts = ends + sorted(pixels)
    for start in starts:
        if start in visited:
            continue
        stroke = [start]
        visited.add(start)
        current = start
        direction = None
        while True:
            options = [n for n in neighbours(current) if n not in visited]
            if not options:
                # Close the gap to an already-drawn junction or loop start.
                joins = [n for n in neighbours(current) if n != (stroke[-2] if len(stroke) > 1 else None)]
                if joins and len(stroke) > 2:
                    stroke.append(min(joins, key=lambda n: (n[0] - current[0]) ** 2 + (n[1] - current[1]) ** 2))
                break
            if direction is None:
                nxt = options[0]
            else:
                # Prefer going straight through junctions.
                nxt = max(options, key=lambda n: (n[0] - current[0]) * direction[0] + (n[1] - current[1]) * direction[1])
            direction = (nxt[0] - current[0], nxt[1] - current[1])
            visited.add(nxt)
            stroke.append(nxt)
            current = nxt
        if len(stroke) >= MIN_STROKE_PIXELS:
            strokes.append([(c, r) for r, c in stroke])
    return strokes


def simplify(stroke):
    closed = len(stroke) > 2 and math.dist(stroke[0], stroke[-1]) <= 1.5
    curve = np.array(stroke, dtype=np.int32).reshape(-1, 1, 2)
    reduced = cv.approxPolyDP(curve, SIMPLIFY_PIXELS, False)
    points = [(int(p[0][0]), int(p[0][1])) for p in reduced]
    if closed:
        points[-1] = points[0]
    return points


def turn_angle(a, b, c):
    heading_in = math.atan2(b[1] - a[1], b[0] - a[0])
    heading_out = math.atan2(c[1] - b[1], c[0] - b[0])
    turn = math.degrees(heading_out - heading_in)
    return abs((turn + 180) % 360 - 180)


def split_at_corners(stroke):
    """Break a stroke into separate strokes at every sharp corner; each piece starts at the corner."""
    closed = len(stroke) > 3 and stroke[0] == stroke[-1]
    if closed:
        # Rotate a closed loop to start on a corner so it isn't cut mid-edge.
        loop = stroke[:-1]
        for i in range(len(loop)):
            if turn_angle(loop[i - 1], loop[i], loop[(i + 1) % len(loop)]) > CORNER_ANGLE_DEG:
                stroke = loop[i:] + loop[:i] + [loop[i]]
                break

    pieces = []
    start = 0
    for i in range(1, len(stroke) - 1):
        if turn_angle(stroke[i - 1], stroke[i], stroke[i + 1]) > CORNER_ANGLE_DEG:
            pieces.append(stroke[start:i + 1])
            start = i
    pieces.append(stroke[start:])
    return pieces


def order_strokes(strokes):
    """Greedy nearest-start ordering (reversing strokes if closer) to cut pen-up travel."""
    remaining = list(strokes)
    ordered = []
    position = (0, 0)
    while remaining:
        best, best_reverse, best_dist = 0, False, float("inf")
        for i, stroke in enumerate(remaining):
            for reverse, end in ((False, stroke[0]), (True, stroke[-1])):
                d = math.dist(position, end)
                if d < best_dist:
                    best, best_reverse, best_dist = i, reverse, d
        stroke = remaining.pop(best)
        if best_reverse:
            stroke = stroke[::-1]
        ordered.append(stroke)
        position = stroke[-1]
    return ordered


project_folder = Path(__file__).resolve().parent
image = cv.imread(str(project_folder / "3D-Cad.jpg"), cv.IMREAD_GRAYSCALE)

blur = cv.GaussianBlur(image, (11, 11), 0)
output_img = cv.Canny(blur, threshold1=100, threshold2=200)

# Canny outlines both sides of every drawn line; fuse them, then thin to one centerline.
merged = cv.dilate(output_img, np.ones((MERGE_PIXELS, MERGE_PIXELS), np.uint8))
holes, _ = cv.findContours(255 - merged, cv.RETR_LIST, cv.CHAIN_APPROX_SIMPLE)
small = [h for h in holes if cv.contourArea(h) <= MAX_HOLE_AREA]
cv.drawContours(merged, small, -1, 255, cv.FILLED)
skeleton = thin(merged)
image_paths = order_strokes(
    [piece for s in trace_strokes(skeleton) for piece in split_at_corners(simplify(s))]
)
image_paths = [p for p in image_paths if len(p) > 1]

header_path = project_folder / "src" / "image_path_data.h"
with header_path.open("w", encoding="utf-8") as file:
    file.write("#ifndef IMAGE_PATH_DATA_H\n")
    file.write("#define IMAGE_PATH_DATA_H\n\n")
    file.write('#include "path_point.h"\n\n')
    file.write("inline PathView imagePathData() {\n")
    file.write("  static const PathPoint points[] = {\n")

    point_count = 0
    for stroke_number, path in enumerate(image_paths):
        for point_number, point in enumerate(path):
            file.write(
                f"    {{{stroke_number}, {point_number}, "
                f"{point[0]}, {point[1]}}},\n"
            )
            point_count += 1

    file.write("  };\n  return {points, sizeof(points) / sizeof(points[0])};\n}\n\n")
    file.write("#endif\n")

cv.imwrite(str(project_folder / "output_edges.png"), output_img)

# Preview of exactly what the robot will draw.
preview = np.zeros((*output_img.shape, 3), np.uint8)
for number, path in enumerate(image_paths):
    hue = int(number * 180 * 0.618) % 180  # distinct colour per stroke
    colour = cv.cvtColor(np.uint8([[[hue, 200, 255]]]), cv.COLOR_HSV2BGR)[0][0].tolist()
    cv.polylines(preview, [np.array(path, np.int32)], False, colour, 2)
cv.imwrite(str(project_folder / "output_path_preview.png"), preview)

print(f"Exported {len(image_paths)} strokes, {point_count} points to {header_path}")

if "--no-show" not in sys.argv:
    cv.imshow("edges", output_img)
    cv.imshow("robot path", preview)
    cv.waitKey(0)
    cv.destroyAllWindows()
