#!/usr/bin/env python3
"""
image_to_gcode.py  (runs on Windows)

Turns an image into pen-plotter G-code for a 380 x 330 mm machine.
Origin (0,0) is the BOTTOM-LEFT corner; X goes right, Y goes up.

Install:
    pip install numpy opencv-python scikit-image pillow

Examples:
    python image_to_gcode.py drawing.png
    python image_to_gcode.py logo.png --mode outline --width 150 --height 150
    python image_to_gcode.py photo.jpg --mode hatch --width 297 --height 210
    python image_to_gcode.py            (opens a file picker)

Modes:
    lines    single-stroke centre lines (line art, sketches, text)  [default]
    outline  outlines of dark shapes (logos, bold graphics)
    edges    Canny edge detection (photos, outline look)
    hatch    cross-hatch shading (photos, tonal look)
    portrait lighter shading plus detail lines (faces)
"""
import argparse
import sys
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageOps
from skimage.morphology import skeletonize

BED_W, BED_H = 380.0, 330.0


def load_gray(path):
    """Load with PIL (handles unicode paths, EXIF rotation, transparency)."""
    img = ImageOps.exif_transpose(Image.open(path)).convert("RGBA")
    white = Image.new("RGBA", img.size, (255, 255, 255, 255))
    return np.array(Image.alpha_composite(white, img).convert("L"))


def binarize(gray, threshold, invert):
    blur = cv2.GaussianBlur(gray, (3, 3), 0)
    if threshold is None:
        _, binary = cv2.threshold(blur, 0, 255,
                                  cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
    else:
        _, binary = cv2.threshold(blur, threshold, 255, cv2.THRESH_BINARY_INV)
    if invert:
        binary = 255 - binary
    return binary > 0


def trace_skeleton(mask):
    """Convert a 1-pixel-wide skeleton into polylines of (x, y) pixels."""
    pixels = set(zip(*[a.tolist() for a in np.nonzero(mask)]))  # (row, col)
    adj = {}
    for r, c in pixels:
        nb = [(r + dr, c + dc) for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1))
              if (r + dr, c + dc) in pixels]
        for dr, dc in ((-1, -1), (-1, 1), (1, -1), (1, 1)):
            # use a diagonal only if there is no right-angle route to it
            if ((r + dr, c + dc) in pixels and (r + dr, c) not in pixels
                    and (r, c + dc) not in pixels):
                nb.append((r + dr, c + dc))
        adj[(r, c)] = nb

    used = set()

    def walk(start, nxt):
        path = [start, nxt]
        used.add(frozenset((start, nxt)))
        while len(adj[path[-1]]) == 2:
            cur = path[-1]
            for n in adj[cur]:
                key = frozenset((cur, n))
                if key not in used:
                    used.add(key)
                    path.append(n)
                    break
            else:
                break
        return [(c, r) for r, c in path]

    paths = []
    # first from ends and junctions, then whatever is left (closed loops)
    for only_nodes in (True, False):
        for p in sorted(adj):
            if only_nodes and len(adj[p]) == 2:
                continue
            for n in adj[p]:
                if frozenset((p, n)) not in used:
                    paths.append(walk(p, n))
    return paths


def contours(mask):
    found, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_LIST,
                                cv2.CHAIN_APPROX_NONE)
    out = []
    for c in found:
        pts = [tuple(p) for p in c[:, 0, :].tolist()]
        if len(pts) > 1:
            out.append(pts + [pts[0]])
    return out


def hatch(gray, ppm, spacing_mm,
          layers=((200, 45), (150, 135), (100, 0), (55, 90))):
    """Darker areas get more layers of hatching at different angles."""
    h, w = gray.shape
    gray = cv2.GaussianBlur(gray, (5, 5), 0)
    diag = int(np.hypot(h, w)) + 1
    t = np.arange(-diag / 2, diag / 2)
    step = max(1.0, spacing_mm * ppm)
    paths = []
    for level, angle in layers:
        a = np.radians(angle)
        dx, dy = np.cos(a), np.sin(a)
        for off in np.arange(-diag / 2, diag / 2, step):
            x = np.rint(w / 2 - dy * off + dx * t).astype(int)
            y = np.rint(h / 2 + dx * off + dy * t).astype(int)
            inside = (x >= 0) & (x < w) & (y >= 0) & (y < h)
            on = np.zeros(t.size, bool)
            on[inside] = gray[y[inside], x[inside]] < level
            edge = np.diff(np.concatenate(([0], on.astype(np.int8), [0])))
            for s, e in zip(np.nonzero(edge == 1)[0], np.nonzero(edge == -1)[0]):
                if e - s > 1:
                    paths.append([(int(x[s]), int(y[s])),
                                  (int(x[e - 1]), int(y[e - 1]))])
    return paths


def portrait(gray, ppm, spacing_mm):
    """Light, high-contrast hatching plus crisp lines for features and hair."""
    # large dark areas touching the border (background) get one layer only.
    # Work without the 2 px white frame that build() added.
    photo = gray[2:-2, 2:-2]
    dark = (cv2.GaussianBlur(photo, (0, 0), ppm) < 35).astype(np.uint8)
    _, labels = cv2.connectedComponents(dark)
    border = np.unique(np.concatenate((labels[0], labels[-1],
                                       labels[:, 0], labels[:, -1])))
    background = np.pad(np.isin(labels, border[border > 0]), 2)

    boosted = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)).apply(gray)
    soft = cv2.GaussianBlur(boosted, (0, 0), 3)
    sharp = cv2.addWeighted(boosted, 1.8, soft, -0.8, 0)      # unsharp mask
    sharp[background] = 140
    paths = hatch(sharp, ppm, spacing_mm, ((165, 45), (105, 135), (55, 0)))

    edges = cv2.Canny(cv2.GaussianBlur(boosted, (0, 0), 0.25 * ppm), 40, 110)
    edges[background] = 0
    edges[:5], edges[-5:], edges[:, :5], edges[:, -5:] = 0, 0, 0, 0   # no frame
    lines = trace_skeleton(skeletonize(edges > 0))
    return paths + [p for p in lines if len(p) >= 3 * ppm]     # >= about 3 mm


def order_and_join(paths, join_tol):
    """Nearest-neighbour ordering (paths may be reversed), then join paths
    that touch, to cut pen lifts (the Z axis is the slowest part)."""
    if not paths:
        return []
    starts = np.array([p[0] for p in paths], float)
    ends = np.array([p[-1] for p in paths], float)
    free = np.ones(len(paths), bool)
    pos = np.array([0.0, 0.0])
    result = []
    for _ in range(len(paths)):
        ds = ((starts - pos) ** 2).sum(1)
        de = ((ends - pos) ** 2).sum(1)
        ds[~free] = np.inf
        de[~free] = np.inf
        i, j = int(ds.argmin()), int(de.argmin())
        if ds[i] <= de[j]:
            k, p = i, paths[i]
        else:
            k, p = j, paths[j][::-1]
        free[k] = False
        if result and np.hypot(*(np.array(p[0]) - pos)) <= join_tol:
            result[-1].extend(p)
        else:
            result.append(list(p))
        pos = np.array(p[-1], float)
    return result


def length(path):
    d = np.diff(np.array(path, float), axis=0)
    return float(np.hypot(d[:, 0], d[:, 1]).sum())


def build(args):
    gray = load_gray(args.input)
    avail_w = args.width - 2 * args.margin
    avail_h = args.height - 2 * args.margin
    if avail_w <= 0 or avail_h <= 0:
        sys.exit("Margin is too large for the chosen width/height.")

    src_h, src_w = gray.shape
    mm_per_src = min(avail_w / src_w, avail_h / src_h)
    out_w, out_h = src_w * mm_per_src, src_h * mm_per_src
    ppm = args.resolution
    size = (max(2, round(out_w * ppm)), max(2, round(out_h * ppm)))
    interp = cv2.INTER_AREA if size[0] < src_w else cv2.INTER_CUBIC
    gray = cv2.resize(gray, size, interpolation=interp)
    # white border so shapes touching the image edge are traced properly
    gray = cv2.copyMakeBorder(gray, 2, 2, 2, 2, cv2.BORDER_CONSTANT, value=255)

    if args.mode == "lines":
        paths = trace_skeleton(skeletonize(binarize(gray, args.threshold, args.invert)))
    elif args.mode == "outline":
        paths = contours(binarize(gray, args.threshold, args.invert))
    elif args.mode == "edges":
        edges = cv2.Canny(cv2.GaussianBlur(gray, (5, 5), 0),
                          args.canny_low, args.canny_high)
        paths = trace_skeleton(skeletonize(edges > 0))
    elif args.mode == "portrait":
        paths = portrait(gray, ppm, args.hatch_spacing)
    else:
        paths = hatch(255 - gray if args.invert else gray, ppm, args.hatch_spacing)

    # pixels -> machine millimetres (flip Y), centred in the chosen area
    off_x = args.offset_x + (args.width - out_w) / 2
    off_y = args.offset_y + (args.height - out_h) / 2
    px_h = size[1]
    mm_paths = []
    for p in paths:
        pts = np.array(p, np.float32)
        if args.mode != "hatch" and len(pts) > 2:
            closed = len(pts) > 3 and np.array_equal(pts[0], pts[-1])
            # simplify loops as loops, then repeat the first point to close them
            pts = cv2.approxPolyDP(pts[:-1] if closed else pts,
                                   args.simplify * ppm, closed)[:, 0, :]
            if closed:
                pts = np.vstack([pts, pts[:1]])
        xy = [(off_x + (float(x) - 2) / ppm, off_y + (px_h - (float(y) - 2)) / ppm)
              for x, y in pts]
        if len(xy) > 1:
            mm_paths.append(xy)

    mm_paths = order_and_join(mm_paths, args.join)
    return [p for p in mm_paths if length(p) >= args.min_length]


def write_gcode(paths, out, args):
    lines = ["; generated by image_to_gcode.py",
             f"; source: {Path(args.input).name}".encode("ascii", "replace").decode(),
             "G21 ; millimetres", "G90 ; absolute", "M5 ; pen up"]
    for p in paths:
        lines.append(f"G0 X{p[0][0]:.3f} Y{p[0][1]:.3f}")
        lines.append("M3 ; pen down")
        lines.append(f"G1 X{p[1][0]:.3f} Y{p[1][1]:.3f} F{args.feed * 60:.0f}")
        lines.extend(f"G1 X{x:.3f} Y{y:.3f}" for x, y in p[2:])
        lines.append("M5")
    lines += ["G0 X0 Y0", "M2"]
    out.write_text("\n".join(lines) + "\n", encoding="ascii")


def write_preview(paths, out):
    s = 3  # preview pixels per mm
    img = np.full((int(BED_H * s), int(BED_W * s), 3), 255, np.uint8)
    for p in paths:
        pts = np.array([(x * s, (BED_H - y) * s) for x, y in p], np.int32)
        cv2.polylines(img, [pts], False, (0, 0, 0), 1, cv2.LINE_AA)
    Image.fromarray(img).save(out)


def pick_file():
    import tkinter
    from tkinter import filedialog
    root = tkinter.Tk()
    root.withdraw()
    name = filedialog.askopenfilename(
        filetypes=[("Images", "*.png *.jpg *.jpeg *.bmp *.gif *.tif *.webp")])
    root.destroy()
    return name


def main():
    ap = argparse.ArgumentParser(description="Image to pen-plotter G-code")
    ap.add_argument("input", nargs="?")
    ap.add_argument("-o", "--output")
    ap.add_argument("--mode", choices=["lines", "outline", "edges", "hatch", "portrait"],
                    default="lines")
    ap.add_argument("--width", type=float, default=BED_W, help="drawing area mm")
    ap.add_argument("--height", type=float, default=BED_H, help="drawing area mm")
    ap.add_argument("--offset-x", type=float, default=0.0)
    ap.add_argument("--offset-y", type=float, default=0.0)
    ap.add_argument("--margin", type=float, default=10.0)
    ap.add_argument("--resolution", type=float, default=4.0, help="pixels per mm")
    ap.add_argument("--threshold", type=int, help="0-255 (default: automatic)")
    ap.add_argument("--invert", action="store_true")
    ap.add_argument("--canny-low", type=int, default=50)
    ap.add_argument("--canny-high", type=int, default=140)
    ap.add_argument("--hatch-spacing", type=float, default=1.5, help="mm")
    ap.add_argument("--simplify", type=float, default=0.2, help="tolerance mm")
    ap.add_argument("--join", type=float, default=0.5, help="join gaps up to mm")
    ap.add_argument("--min-length", type=float, default=1.0, help="mm")
    ap.add_argument("--feed", type=float, default=30.0, help="draw speed mm/s")
    args = ap.parse_args()

    args.input = args.input or pick_file()
    if not args.input:
        sys.exit("No image selected.")
    if (args.offset_x < 0 or args.offset_y < 0
            or args.offset_x + args.width > BED_W
            or args.offset_y + args.height > BED_H):
        sys.exit(f"Drawing area must fit inside {BED_W:g} x {BED_H:g} mm.")

    paths = build(args)
    if not paths:
        sys.exit("Nothing to draw. Try another --mode or --threshold.")

    out = Path(args.output) if args.output else Path(args.input).with_suffix(".gcode")
    preview = out.with_name(out.stem + "_preview.png")
    write_gcode(paths, out, args)
    write_preview(paths, preview)

    total = sum(length(p) for p in paths)
    minutes = (total / args.feed + len(paths) * 1.5) / 60
    print(f"G-code : {out}\nPreview: {preview}")
    print(f"{len(paths)} pen strokes, {total / 1000:.1f} m of line, "
          f"roughly {minutes:.0f} min or more")


if __name__ == "__main__":
    main()
