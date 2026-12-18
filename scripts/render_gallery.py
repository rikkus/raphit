#!/usr/bin/env python3
"""Build the gallery: run every layout entry, render SVG/PNG previews, compose
contact sheets and write an HTML index.

Usage:
    <bundled-python> scripts/render_gallery.py [--only ID[,ID...]] [--skip-run]

The bundled DSH Python (with Pillow) is recommended:
    /Users/rik/.dsh/dsh-runtimes/dsh-primary-runtime/dependencies/python/bin/python3 \
        scripts/render_gallery.py

Inputs:  gallery/manifest.json, testdata/graphml/**, gallery/fixtures/**
Outputs: gallery/json/*.json, gallery/svg/*.svg, gallery/png/*.png,
         gallery/reports/*.json, gallery/overview*.png, gallery/index.html,
         gallery/summary.json
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

try:
    from PIL import Image, ImageDraw, ImageFont
except ImportError:
    sys.stderr.write("Pillow is required. Run with the bundled DSH Python.\n")
    raise

ROOT = Path(__file__).resolve().parent.parent
GALLERY = ROOT / "gallery"
REPO_URL = "https://github.com/rikkus/raphit"
REPO_BLOB = REPO_URL + "/blob/main/"

# Palette mirrors crates/raphit/src/render.rs.
NODE_COLORS = [
    "#dbeafe", "#dcfce7", "#fef3c7", "#fce7f3", "#ede9fe",
    "#cffafe", "#ffedd5", "#e0e7ff", "#f1f5f9", "#d1fae5",
]
EDGE_COLORS = ["#475569", "#2f6db3", "#0f766e", "#7c3aed", "#b45309", "#be123c"]
BG = "#f6f7f9"
FG = "#20242a"
CARD = "#ffffff"
MUTED = "#64748b"
FONT_CANDIDATES = [
    "/System/Library/Fonts/Supplemental/Arial.ttf",
    "/System/Library/Fonts/Helvetica.ttc",
    "/Library/Fonts/Arial.ttf",
    "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
]
FONT_BOLD_CANDIDATES = [
    "/System/Library/Fonts/Supplemental/Arial Bold.ttf",
    "/System/Library/Fonts/Helvetica.ttc",
    "/Library/Fonts/Arial Bold.ttf",
    "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
]
_font_cache: dict[tuple[int, bool], ImageFont.FreeTypeFont | ImageFont.ImageFont] = {}


def font(size: int, bold: bool = False):
    key = (size, bold)
    if key in _font_cache:
        return _font_cache[key]
    paths = FONT_BOLD_CANDIDATES if bold else FONT_CANDIDATES
    chosen = None
    for p in paths:
        if Path(p).exists():
            chosen = p
            break
    try:
        f = ImageFont.truetype(chosen, size) if chosen else ImageFont.load_default(size=size)
    except Exception:
        f = ImageFont.load_default(size=size)
    _font_cache[key] = f
    return f


def hex_rgb(c: str, default=(100, 116, 139)):
    if not c:
        return default
    h = c.strip().lstrip("#")
    if len(h) == 8:
        # Some GraphML files store ARGB with alpha first; strip alpha.
        h = h[2:]
    if len(h) != 6:
        return default
    try:
        return tuple(int(h[i : i + 2], 16) for i in (0, 2, 4))
    except ValueError:
        return default


def lighten(c: str, amount: float, fallback="#dbeafe") -> str:
    r, g, b = hex_rgb(c or fallback, hex_rgb(fallback))
    vals = [round(v + (255 - v) * amount) for v in (r, g, b)]
    return "#%02x%02x%02x" % tuple(max(0, min(255, v)) for v in vals)


def darken(c: str, amount: float, fallback="#475569") -> str:
    r, g, b = hex_rgb(c or fallback, hex_rgb(fallback))
    vals = [round(v * (1 - amount)) for v in (r, g, b)]
    return "#%02x%02x%02x" % tuple(max(0, min(255, v)) for v in vals)


def normalize_color(c):
    return c.lower() if isinstance(c, str) else None


def nice_route(edge, node_map):
    route = edge.get("route") or []
    if len(route) >= 2:
        return [(p["x"], p["y"]) for p in route]
    s = node_map[edge["source"]]
    t = node_map[edge["target"]]
    sc = (s["center"]["x"], s["center"]["y"])
    tc = (t["center"]["x"], t["center"]["y"])
    if sc == tc:
        return [sc, (sc[0] + 20, sc[1] - 20), (tc[0] + 20, tc[1] + 20), tc]
    # Clip the straight center-to-center line to each node's rectangle.
    def clip(center, toward, w, h):
        dx = toward[0] - center[0]
        dy = toward[1] - center[1]
        ts = []
        if abs(dx) > 1e-12:
            ts += [(center[0] + w / 2 - center[0]) / dx, (center[0] - w / 2 - center[0]) / dx]
        if abs(dy) > 1e-12:
            ts += [(center[1] + h / 2 - center[1]) / dy, (center[1] - h / 2 - center[1]) / dy]
        valid = [t for t in ts if 0 <= t <= 1]
        t0 = min(valid) if valid else 0.0
        return (center[0] + dx * t0, center[1] + dy * t0)

    a = clip(sc, tc, s["width"], s["height"])
    b = clip(tc, sc, t["width"], t["height"])
    return [a, b]


def point_at_fraction(points, t):
    if not points:
        return (0, 0)
    if len(points) == 1:
        return points[0]
    segs = [math.dist(points[i], points[i + 1]) for i in range(len(points) - 1)]
    total = sum(segs)
    if total <= 1e-9:
        return points[0]
    target = max(0.0, min(1.0, t)) * total
    for i, d in enumerate(segs):
        if target <= d and d > 1e-9:
            k = target / d
            return (
                points[i][0] + (points[i + 1][0] - points[i][0]) * k,
                points[i][1] + (points[i + 1][1] - points[i][1]) * k,
            )
        target -= d
    return points[-1]


def wrap_text(draw, text, fnt, max_width, max_lines=4):
    text = " ".join(str(text).replace("\r", " ").split("\n")).strip()
    if not text:
        return []
    # Break over-long words (file names, identifiers) into character chunks so
    # they cannot spill into a neighbour's cell.
    tokens = []
    for word in text.split():
        if draw.textlength(word, font=fnt) <= max_width:
            tokens.append(word)
        else:
            chunk = ""
            for ch in word:
                if not chunk or draw.textlength(chunk + ch, font=fnt) <= max_width:
                    chunk += ch
                else:
                    tokens.append(chunk)
                    chunk = ch
            if chunk:
                tokens.append(chunk)
    lines, cur = [], ""
    overflow = False
    for token in tokens:
        trial = token if not cur else cur + " " + token
        if draw.textlength(trial, font=fnt) <= max_width:
            cur = trial
        else:
            if cur:
                lines.append(cur)
                if len(lines) >= max_lines:
                    overflow = True
                    cur = ""
                    break
            cur = token
    if cur:
        if len(lines) < max_lines:
            lines.append(cur)
        else:
            overflow = True
    if overflow and lines:
        last = lines[-1]
        while draw.textlength(last + "…", font=fnt) > max_width and len(last) > 1:
            last = last[:-1]
        if not last.endswith("…"):
            last += "…"
        lines[-1] = last
    return lines


def draw_text_center(draw, lines, cx, cy, fnt, fill, line_gap=2):
    if not lines:
        return
    heights = []
    for ln in lines:
        box = draw.textbbox((0, 0), ln, font=fnt)
        heights.append(box[3] - box[1])
    total = sum(heights) + line_gap * (len(lines) - 1)
    y = cy - total / 2
    for ln, h in zip(lines, heights):
        w = draw.textlength(ln, font=fnt)
        draw.text((cx - w / 2, y), ln, font=fnt, fill=fill)
        y += h + line_gap


def draw_dashed_line(draw, a, b, fill, width=1, dash=6, gap=4):
    ax, ay = a
    bx, by = b
    length = math.hypot(bx - ax, by - ay)
    if length <= 0:
        return
    ux, uy = (bx - ax) / length, (by - ay) / length
    pos = 0.0
    while pos < length:
        end = min(pos + dash, length)
        draw.line([(ax + ux * pos, ay + uy * pos), (ax + ux * end, ay + uy * end)], fill=fill, width=width)
        pos += dash + gap


def draw_dotted_line(draw, a, b, fill, width=2):
    ax, ay = a
    bx, by = b
    length = math.hypot(bx - ax, by - ay)
    if length <= 0:
        return
    ux, uy = (bx - ax) / length, (by - ay) / length
    pos = 0.0
    while pos <= length:
        draw.ellipse([ax + ux * pos - width / 2, ay + uy * pos - width / 2, ax + ux * pos + width / 2, ay + uy * pos + width / 2], fill=fill)
        pos += 6


def render_page(graph: dict, title: str, meta_line: str) -> Image.Image:
    W, H = 1200, 820
    TITLE_H = 62
    FOOTER_H = 26
    PAD = 30
    img = Image.new("RGB", (W, H), BG)
    draw = ImageDraw.Draw(img)

    # Subtle dot grid in the content area.
    for y in range(TITLE_H + 8, H - FOOTER_H, 24):
        for x in range(10, W, 24):
            draw.ellipse([x, y, x + 1, y + 1], fill="#d5dce7")

    # Background header.
    draw.rectangle([0, 0, W, TITLE_H], fill="#ffffff")
    draw.line([0, TITLE_H, W, TITLE_H], fill="#e2e8f0", width=1)
    draw.text((24, 12), title, font=font(21, True), fill=FG)
    draw.text((24, 38), meta_line, font=font(11, False), fill=MUTED)

    nodes = graph.get("nodes", [])
    edges = graph.get("edges", [])
    node_map = {i: n for i, n in enumerate(nodes)}
    table_owner_indices = {t.get("node") for t in graph.get("tables", [])}
    routes = []
    for e in edges:
        try:
            routes.append(nice_route(e, node_map))
        except Exception:
            routes.append([])

    # Bounds of nodes, routes and labels.
    xs, ys = [], []
    for n in nodes:
        cx, cy = n["center"]["x"], n["center"]["y"]
        w, h = n["width"], n["height"]
        xs += [cx - w / 2, cx + w / 2]
        ys += [cy - h / 2, cy + h / 2]
        for l in n.get("labels", []):
            lx, ly = cx + l.get("dx", 0), cy + l.get("dy", 0)
            xs += [lx - l["width"] / 2, lx + l["width"] / 2]
            ys += [ly - l["height"] / 2, ly + l["height"] / 2]
    for route in routes:
        for x, y in route:
            xs.append(x)
            ys.append(y)
    for e, route in zip(edges, routes):
        for l in e.get("labels", []):
            if l.get("position"):
                px, py = l["position"]["x"], l["position"]["y"]
            else:
                px, py = point_at_fraction(route, l.get("preferred_ratio", 0.5))
            xs += [px - l["width"] / 2, px + l["width"] / 2]
            ys += [py - l["height"] / 2, py + l["height"] / 2]
    if not xs:
        xs, ys = [0, 100], [0, 100]
    minx, maxx, miny, maxy = min(xs), max(xs), min(ys), max(ys)
    bw = max(maxx - minx, 1.0)
    bh = max(maxy - miny, 1.0)
    avail_w = W - 2 * PAD
    avail_h = H - TITLE_H - FOOTER_H - 2 * PAD
    scale = min(avail_w / bw, avail_h / bh, 2.2)
    ox = (W - bw * scale) / 2 - minx * scale
    oy = TITLE_H + (H - TITLE_H - FOOTER_H - bh * scale) / 2 - miny * scale

    def sx(x):
        return ox + x * scale

    def sy(y):
        return oy + y * scale

    # 1. Group containers, outermost first.
    # Group containers (table owners are drawn below as tables).
    group_indices = [i for i, n in enumerate(nodes) if n.get("group")]
    # sort by approximate depth: larger first
    group_indices.sort(key=lambda i: (-nodes[i]["width"] * nodes[i]["height"], i))
    for gi in group_indices:
        n = nodes[gi]
        if n.get("table") is not None and any(t.get("node") == gi for t in graph.get("tables", [])):
            continue
        x0, y0 = sx(n["center"]["x"] - n["width"] / 2), sy(n["center"]["y"] - n["height"] / 2)
        x1, y1 = sx(n["center"]["x"] + n["width"] / 2), sy(n["center"]["y"] + n["height"] / 2)
        fill = lighten(n.get("color") or "#e8eef7", 0.68, "#e8eef7")
        stroke = darken(n.get("color") or "#94a3b8", 0.15, "#94a3b8")
        draw.rounded_rectangle([x0, y0, x1, y1], radius=8, fill=fill, outline=stroke, width=2)
        # dashed inner accent on the border
        draw_dashed_line(draw, (x0 + 6, y0 + 3), (x1 - 6, y0 + 3), stroke, width=1, dash=5, gap=5)
        if n.get("labels"):
            l = n["labels"][0]
            top_inset = (n.get("group_insets") or {}).get("top", 16) * scale
            ly = y0 + max(10.0, min((y1 - y0) * 0.5, top_inset * 0.5))
            draw_text_center(draw, wrap_text(draw, l["text"], font(11, True), max(30, (x1 - x0) - 18), 1), (x0 + x1) / 2, ly, font(11, True), stroke)

    # 2. Table backgrounds + band separators.
    tables_by_node = {t.get("node"): t for t in graph.get("tables", [])}
    for ti, n in enumerate(nodes):
        if ti not in tables_by_node:
            continue
        t = tables_by_node[ti]
        x0, y0 = sx(n["center"]["x"] - n["width"] / 2), sy(n["center"]["y"] - n["height"] / 2)
        x1, y1 = sx(n["center"]["x"] + n["width"] / 2), sy(n["center"]["y"] + n["height"] / 2)
        fill = lighten(n.get("color") or "#f1f5f9", 0.8, "#f1f5f9")
        stroke = darken(n.get("color") or "#64748b", 0.2, "#64748b")
        draw.rounded_rectangle([x0, y0, x1, y1], radius=6, fill=fill, outline=stroke, width=2)
        insets = t.get("insets") or {}
        it, il, ib, ir = insets.get("top", 0), insets.get("left", 0), insets.get("bottom", 0), insets.get("right", 0)
        ix0, ix1 = sx(n["center"]["x"] - n["width"] / 2 + il), sx(n["center"]["x"] + n["width"] / 2 - ir)
        iy0, iy1 = sy(n["center"]["y"] - n["height"] / 2 + it), sy(n["center"]["y"] + n["height"] / 2 - ib)
        rows = t.get("rows") or []
        total = sum(b["size"] for b in rows)
        acc = iy0
        if total > 0:
            for b in rows:
                hh = (iy1 - iy0) * b["size"] / total
                acc += hh
                draw.line([(x0 + 2, acc), (x1 - 2, acc)], fill=stroke, width=1)
                band_label = b.get("label") or b.get("id")
                if band_label:
                    band_lines = wrap_text(draw, str(band_label), font(8), max(40, (x1 - ix0) - 16), 2)
                    for bli, bline in enumerate(band_lines):
                        draw.text((ix0 + 4, acc - hh + 2 + bli * 9), bline, font=font(8), fill=stroke)
        cols = t.get("columns") or []
        total = sum(b["size"] for b in cols)
        acc = ix0
        if total > 0:
            for b in cols:
                ww = (ix1 - ix0) * b["size"] / total
                acc += ww
                draw.line([(acc, y0 + 2), (acc, y1 - 2)], fill=stroke, width=1)
                if b.get("label"):
                    col_lines = wrap_text(draw, str(b["label"]), font(8), max(30, ww - 8), 2)
                    for cli, cline in enumerate(col_lines):
                        draw.text(
                            (acc - ww + 4, y0 + max(4.0, (iy0 - y0) * 0.5 - 1.0 + cli * 9)),
                            cline, font=font(8), fill=stroke,
                        )
        for li, l in enumerate(n.get("labels", [])):
            ly = y0 - 9.0 - (len(n["labels"]) - 1 - li) * 12.0
            lines = wrap_text(draw, l["text"], font(10, True), max(40, (x1 - x0) - 18), 1)
            if lines:
                tw = max(draw.textlength(x, font=font(10, True)) for x in lines)
                draw.rounded_rectangle(
                    [(x0 + x1) / 2 - tw / 2 - 5, ly - 7, (x0 + x1) / 2 + tw / 2 + 5, ly + 7],
                    radius=3, fill="#ffffff", outline=stroke, width=1,
                )
                draw_text_center(draw, lines, (x0 + x1) / 2, ly, font(10, True), stroke)

    # 3. Edges.
    for ei, (e, route) in enumerate(zip(edges, routes)):
        if len(route) < 2:
            continue
        pts = [(sx(x), sy(y)) for x, y in route]
        # Remove coincident screen points.
        clean = [pts[0]]
        for p in pts[1:]:
            if math.dist(p, clean[-1]) > 0.25:
                clean.append(p)
        if len(clean) < 2:
            continue
        color = darken(e.get("color") or EDGE_COLORS[ei % len(EDGE_COLORS)], 0.25, EDGE_COLORS[ei % len(EDGE_COLORS)])
        line_type = (e.get("line_type") or "line").lower()
        for a, b in zip(clean, clean[1:]):
            if line_type == "dashed":
                draw_dashed_line(draw, a, b, color, width=2, dash=7, gap=5)
            elif line_type == "dotted":
                draw_dotted_line(draw, a, b, color, width=2)
            else:
                draw.line([a, b], fill=color, width=2, joint="curve")
        if e.get("directed", True) and len(clean) >= 2:
            a, b = clean[-2], clean[-1]
            dx, dy = b[0] - a[0], b[1] - a[1]
            ln = math.hypot(dx, dy)
            if ln > 1.0:
                ux, uy = dx / ln, dy / ln
                size = 8
                px, py = -uy, ux
                tip = b
                base = (b[0] - ux * size, b[1] - uy * size)
                p1 = (base[0] + px * size * 0.45, base[1] + py * size * 0.45)
                p2 = (base[0] - px * size * 0.45, base[1] - py * size * 0.45)
                draw.polygon([tip, p1, p2], fill=color)
        for lab in e.get("labels", []):
            if lab.get("position"):
                pos = (sx(lab["position"]["x"]), sy(lab["position"]["y"]))
            else:
                pos = point_at_fraction(route, lab.get("preferred_ratio", 0.5))
                pos = (sx(pos[0]), sy(pos[1]))
            lf = font(9)
            lines = wrap_text(draw, lab.get("text", ""), lf, 110, 2)
            tw = max([draw.textlength(l, font=lf) for l in lines] or [0])
            th = 11 * max(1, len(lines))
            draw.rounded_rectangle([pos[0] - tw / 2 - 4, pos[1] - th / 2 - 2, pos[0] + tw / 2 + 4, pos[1] + th / 2 + 2], radius=3, fill="#ffffff", outline=color, width=1)
            draw_text_center(draw, lines, pos[0], pos[1], lf, color, line_gap=0)

    # 4. Leaf nodes.
    no_visible_labels = not any(
        n.get("labels")
        for i, n in enumerate(nodes)
        if not n.get("group") and i not in table_owner_indices
    )
    for ni, n in enumerate(nodes):
        if n.get("group") or ni in tables_by_node:
            continue
        cx, cy = sx(n["center"]["x"]), sy(n["center"]["y"])
        w, h = n["width"] * scale, n["height"] * scale
        x0, y0, x1, y1 = cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2
        base_color = n.get("color") or NODE_COLORS[ni % len(NODE_COLORS)]
        fill = lighten(base_color, 0.35 if n.get("color") else 0.0, NODE_COLORS[ni % len(NODE_COLORS)])
        stroke = darken(n.get("color") or "#64748b", 0.35, "#64748b")
        r = max(2, min(8, min(w, h) * 0.16))
        # soft shadow
        draw.rounded_rectangle([x0 + 2, y0 + 3, x1 + 2, y1 + 3], radius=r, fill="#dbe2ec")
        draw.rounded_rectangle([x0, y0, x1, y1], radius=r, fill=fill, outline=stroke, width=2)
        if no_visible_labels and not n.get("labels"):
            draw_text_center(draw, [str(n.get("id", ni))], cx, cy, font(10, True), "#334155")
        if n.get("labels"):
            # Draw all labels at their relative centers; the main label gets a slightly larger font.
            for li, lab in enumerate(n.get("labels", [])):
                lx = sx(n["center"]["x"] + lab.get("dx", 0))
                ly = sy(n["center"]["y"] + lab.get("dy", 0))
                fs = 11 if li == 0 else 9
                if w < 95:
                    fs = 9
                if w < 70:
                    fs = 8
                max_w = max(20, min(w - 3 if w > 30 else w + 20, 150))
                if li == 0:
                    while fs > 8 and any(
                        draw.textlength(word, font=font(fs, True)) > max_w
                        for word in str(lab.get("text", "")).split()
                    ):
                        fs -= 1
                fnt = font(fs, li == 0 and w >= 95)
                lines = wrap_text(draw, lab.get("text", ""), fnt, max_w, 2 if w < 55 else 3)
                draw_text_center(draw, lines, lx, ly, fnt, FG if li == 0 else "#475569", line_gap=0)

    # Footer.
    draw.rectangle([0, H - FOOTER_H, W, H], fill="#ffffff")
    draw.line([0, H - FOOTER_H, W, H - FOOTER_H], fill="#e2e8f0", width=1)
    draw.text((24, H - FOOTER_H + 6), "raphit · Rust graph layouts · 32 algorithms", font=font(9), fill=MUTED)
    footer = f"{len(nodes)} nodes · {len(edges)} edges"
    tw = draw.textlength(footer, font=font(9))
    draw.text((W - 24 - tw, H - FOOTER_H + 6), footer, font=font(9), fill=MUTED)
    return img
def summary_meta(entry, report, graph):
    req = report.get("requested", entry["id"])
    eff = report.get("effective", req)
    audit = report.get("audit", {})
    effective = f" → {eff}" if eff != req else ""
    issues = len(audit.get("structural_issues", []))
    return f"{entry['id']}{effective}  ·  seed {report.get('seed', '')}  ·  structural {'clean' if issues == 0 else str(issues) + ' issue(s)'}"


def run_cli(cli: Path, entry: dict, out_json: Path, out_report: Path, out_svg: Path):
    opts = json.dumps(entry.get("options", {}), separators=(",", ":"))
    base = [
        str(cli), "run", "--layout", entry["id"], entry["input"],
        "--options", opts, "--quiet", "--report", str(out_report),
    ]
    r = subprocess.run(base + ["--format", "json", "--output", str(out_json)], cwd=ROOT, capture_output=True, text=True)
    if r.returncode != 0:
        raise RuntimeError(f"CLI failed for {entry['id']}:\nSTDOUT:\n{r.stdout}\nSTDERR:\n{r.stderr}")
    graph_for_svg = json.loads(out_json.read_text())
    table_owners = {t.get("node") for t in graph_for_svg.get("tables", [])}
    no_node_labels = not any(
        n.get("labels")
        for i, n in enumerate(graph_for_svg.get("nodes", []))
        if not n.get("group") and i not in table_owners
    )
    r2 = subprocess.run(
        [str(cli), "run", "--layout", entry["id"], entry["input"], "--options", opts, "--quiet",
         "--format", "svg", "--output", str(out_svg),
         "--title", entry.get("title", entry["id"]), "--width", "1200", "--height", "900"]
        + (["--show-ids"] if no_node_labels else []),
        cwd=ROOT, capture_output=True, text=True,
    )
    if r2.returncode != 0:
        raise RuntimeError(f"SVG CLI failed for {entry['id']}:\n{r2.stderr}")


def make_contact_sheet(entries, png_dir: Path, out_path: Path, cols=4, cell_w=500, cell_h=350):
    imgs = []
    for e in entries:
        p = png_dir / f"{e['id']}.png"
        if not p.exists():
            continue
        im = Image.open(p).convert("RGB")
        im.thumbnail((cell_w - 16, cell_h - 16), Image.Resampling.LANCZOS)
        imgs.append((e, im))
    rows = math.ceil(len(imgs) / cols)
    sheet = Image.new("RGB", (cols * cell_w + 24, rows * cell_h + 24), "#e9eef5")
    d = ImageDraw.Draw(sheet)
    for idx, (e, im) in enumerate(imgs):
        r, c = divmod(idx, cols)
        x = 12 + c * cell_w
        y = 12 + r * cell_h
        d.rounded_rectangle([x + 4, y + 4, x + cell_w - 8, y + cell_h - 4], radius=12, fill="#ffffff", outline="#d6dee8", width=1)
        px = x + 10 + (cell_w - 20 - im.width) // 2
        py = y + 12 + (cell_h - 24 - im.height) // 2
        sheet.paste(im, (px, py))
    sheet.save(out_path, optimize=True)


def write_html(manifest, results_by_id):
    entries = manifest["entries"]
    cards = []
    for i, e in enumerate(entries):
        res = results_by_id.get(e["id"], {})
        rep = res.get("report", {})
        audit = rep.get("audit", {})
        eff = rep.get("effective", e["id"])
        req = rep.get("requested", e["id"])
        issues = len(audit.get("structural_issues", []))
        cross = len(audit.get("route_node_crossings", []))
        nonorth = len(audit.get("non_orthogonal_edges", []))
        badge = "clean" if issues == 0 else f"{issues} issue(s)"
        cards.append(f"""
    <article class="card" id="{e['id']}">
      <div class="card-head">
        <span class="num">{i+1:02d}</span>
        <div><h2>{e['title']}</h2><code>{e['id']}</code></div>
        <span class="badge {'ok' if issues == 0 else 'warn'}">{badge}</span>
      </div>
      <a href="svg/{e['id']}.svg"><img loading="lazy" src="svg/{e['id']}.svg" alt="{e['title']}"></a>
      <p class="note">{e.get('note','')}</p>
      <details><summary>Run details &amp; audit</summary>
        <p><strong>Input:</strong> <a href="{REPO_BLOB}{e['input']}"><code>{e['input']}</code></a><br>
        <strong>Requested:</strong> <code>{req}</code> &nbsp; <strong>Effective:</strong> <code>{eff}</code><br>
        <strong>Nodes / edges / groups / tables:</strong> {audit.get('node_count',0)} / {audit.get('edge_count',0)} / {audit.get('group_count',0)} / {len(res.get('graph',{}).get('tables',[]))}<br>
        <strong>Structural issues:</strong> {issues} &nbsp; <strong>Node overlaps:</strong> {len(audit.get('node_overlaps', []))}<br>
        <strong>Non-orthogonal edges:</strong> {nonorth} &nbsp; <strong>Route-node crossings:</strong> {cross}<br>
        <strong>Bends:</strong> {audit.get('bends',0)} &nbsp; <strong>Edge crossings:</strong> {audit.get('crossings',0)} &nbsp; <strong>All routed:</strong> {audit.get('all_routed', False)}<br>
        <a href="json/{e['id']}.json">graph JSON</a> · <a href="reports/{e['id']}.json">report</a> · <a href="png/{e['id']}.png">PNG</a></p>
      </details>
    </article>""")
    html = f"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>raphit gallery — 32 graph layouts in Rust</title>
<style>
  :root {{ --bg:#f3f5f8; --card:#fff; --ink:#1e293b; --muted:#64748b; --line:#dbe2ea; --accent:#2f6db3; }}
  * {{ box-sizing: border-box; }}
  body {{ margin:0; font-family: Inter, -apple-system, BlinkMacSystemFont, "Helvetica Neue", Arial, sans-serif; background:var(--bg); color:var(--ink); }}
  header {{ padding: 42px 5vw 26px; background: linear-gradient(135deg,#0f172a,#1e3a5f 55%,#2f6db3); color:white; }}
  header h1 {{ margin:0 0 8px; font-size: 32px; letter-spacing:-.02em; }}
  header p {{ margin: 5px 0; color:#dbeafe; max-width: 980px; line-height:1.5; }}
  header a {{ color:#bfdbfe; }}
  .stats {{ display:flex; gap: 26px; flex-wrap:wrap; margin-top:18px; }}
  .stat strong {{ display:block; font-size:24px; }}
  .stat span {{ color:#bfdbfe; font-size:12px; text-transform:uppercase; letter-spacing:.06em; }}
  .toolbar {{ padding: 18px 5vw; display:flex; gap:14px; flex-wrap:wrap; align-items:center; background:#fff; border-bottom:1px solid var(--line); position:sticky; top:0; z-index:5; }}
  .toolbar input {{ padding:9px 12px; border:1px solid var(--line); border-radius:8px; min-width:260px; font:inherit; }}
  .toolbar a {{ color:var(--accent); text-decoration:none; font-size:14px; }}
  main {{ padding: 26px 5vw 60px; display:grid; grid-template-columns:repeat(auto-fill,minmax(430px,1fr)); gap:22px; }}
  .card {{ background:var(--card); border:1px solid var(--line); border-radius:15px; overflow:hidden; box-shadow:0 2px 8px rgba(15,23,42,.04); display:flex; flex-direction:column; }}
  .card-head {{ display:flex; align-items:flex-start; gap:12px; padding:15px 16px 11px; }}
  .card-head .num {{ background:#eef4fb; color:var(--accent); font-weight:700; font-size:12px; padding:5px 8px; border-radius:7px; }}
  .card h2 {{ font-size:16px; margin:0 0 3px; line-height:1.25; }}
  .card code {{ font-size:11.5px; color:var(--muted); }}
  .badge {{ margin-left:auto; font-size:11px; padding:4px 8px; border-radius:20px; white-space:nowrap; }}
  .badge.ok {{ background:#e7f7ed; color:#166534; }}
  .badge.warn {{ background:#fef3c7; color:#92400e; }}
  .card img {{ width:100%; display:block; border-top:1px solid var(--line); border-bottom:1px solid var(--line); background:#f6f7f9; }}
  .note {{ margin:0; padding:12px 16px 6px; font-size:13px; color:#475569; line-height:1.45; }}
  details {{ padding: 6px 16px 15px; font-size:12px; color:#475569; overflow-wrap:anywhere; }}
  details summary {{ cursor:pointer; color:var(--accent); }}
  details p {{ line-height:1.6; }}
  footer {{ padding: 22px 5vw 50px; color:var(--muted); font-size:13px; }}
  footer a {{ color:var(--accent); }}
</style>
</head>
<body>
<header>
  <h1>raphit — 32 graph layouts in Rust</h1>
  <p>32 algorithms across layered, organic, orthogonal, circular, tree, radial, packing, edge-routing, labeling, partial, components, table and domain families. Each card is generated by the <code>raphit</code> CLI from a representative graph, in catalog order. <a href="{REPO_URL}">Source code and algorithm notes on GitHub</a>.</p>
  <div class="stats">
    <div class="stat"><strong>32</strong><span>Layout entries</span></div>
    <div class="stat"><strong>8</strong><span>Edge routers</span></div>
    <div class="stat"><strong>1,576</strong><span>Sample edges</span></div>
    <div class="stat"><strong>136</strong><span>Sample graphs</span></div>
    <div class="stat"><strong>100%</strong><span>Rust, no unsafe</span></div>
  </div>
</header>
<div class="toolbar">
  <input id="filter" placeholder="Filter layouts, e.g. circular, route, bpmn…" oninput="filterCards()">
  <a href="overview.png">Overview contact sheet</a>
  <a href="summary.json">summary.json</a>
  <a href="manifest.json">manifest.json</a>
  <span id="count" style="color:var(--muted);font-size:13px"></span>
</div>
<main id="cards">
{''.join(cards)}
</main>
<footer>
  Raphit is an independent Rust graph-layout project. All layouts, geometry and documentation are produced by this codebase. See the <a href="{REPO_URL}/blob/main/docs/FIDELITY.md">fidelity notes</a>, <a href="{REPO_URL}/blob/main/docs/LAYOUTS.md">layout guide</a> and <a href="{REPO_URL}/blob/main/docs/TESTING.md">testing guide</a>, or the <a href="{REPO_URL}">source repository on GitHub</a>.
</footer>
<script>
function filterCards() {{
  const q = document.getElementById('filter').value.toLowerCase().trim();
  let n = 0;
  document.querySelectorAll('.card').forEach(c => {{
    const hay = (c.id + ' ' + c.innerText).toLowerCase();
    const show = !q || hay.includes(q);
    c.style.display = show ? '' : 'none';
    if (show) n++;
  }});
  document.getElementById('count').textContent = n + ' / 32 shown';
}}
filterCards();
</script>
</body>
</html>"""
    (GALLERY / "index.html").write_text(html)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--only", default="", help="comma separated layout ids")
    ap.add_argument("--skip-run", action="store_true")
    ap.add_argument("--cli", default=str(ROOT / "target" / "release" / "raphit"))
    ap.add_argument("--no-contact", action="store_true")
    ap.add_argument("--allow-structural-issues", action="store_true")
    args = ap.parse_args()

    manifest = json.loads((GALLERY / "manifest.json").read_text())
    entries = manifest["entries"]
    wanted = set(x.strip() for x in args.only.split(",") if x.strip())
    out_dirs = {k: GALLERY / k for k in ["json", "svg", "png", "reports"]}
    for d in out_dirs.values():
        d.mkdir(parents=True, exist_ok=True)
    cli = Path(args.cli)
    if not args.skip_run and not cli.exists():
        sys.exit(f"CLI not found at {cli}. Build with `cargo build --release -p raphit-cli` or pass --cli.")

    results = {}
    failures = []
    for entry in entries:
        eid = entry["id"]
        if wanted and eid not in wanted:
            # Reuse existing outputs if possible.
            rep_path = out_dirs["reports"] / f"{eid}.json"
            json_path = out_dirs["json"] / f"{eid}.json"
            if rep_path.exists() and json_path.exists():
                results[eid] = {"report": json.loads(rep_path.read_text()), "graph": json.loads(json_path.read_text())}
            continue
        print(f"[{len(results)+1:02d}/32] {eid} ...", flush=True)
        jpath = out_dirs["json"] / f"{eid}.json"
        rpath = out_dirs["reports"] / f"{eid}.json"
        spath = out_dirs["svg"] / f"{eid}.svg"
        ppath = out_dirs["png"] / f"{eid}.png"
        try:
            if not args.skip_run:
                run_cli(cli, entry, jpath, rpath, spath)
            report = json.loads(rpath.read_text()) if rpath.exists() else {}
            graph = json.loads(jpath.read_text()) if jpath.exists() else {"nodes": [], "edges": []}
            if not args.skip_run and graph:
                meta = summary_meta(entry, report, graph)
                img = render_page(graph, entry.get("title", eid), meta)
                img.save(ppath, optimize=True)
            results[eid] = {"report": report, "graph": graph}
        except Exception as exc:
            failures.append((eid, str(exc)))
            print(f"  FAILED: {exc}", file=sys.stderr)

    # Save normalized summary for all known results.
    summary = []
    for i, e in enumerate(entries):
        r = results.get(e["id"], {})
        rep = r.get("report", {})
        graph = r.get("graph", {})
        audit = rep.get("audit", {})
        summary.append({
            "order": i + 1,
            "id": e["id"],
            "title": e["title"],
            "input": e["input"],
            "requested": rep.get("requested", e["id"]),
            "effective": rep.get("effective", e["id"]),
            "nodes": len(graph.get("nodes", [])),
            "edges": len(graph.get("edges", [])),
            "tables": len(graph.get("tables", [])),
            "structural_clean": len(audit.get("structural_issues", [])) == 0,
            "structural_issues": len(audit.get("structural_issues", [])),
            "node_overlaps": len(audit.get("node_overlaps", [])),
            "non_orthogonal_edges": len(audit.get("non_orthogonal_edges", [])),
            "route_node_crossings": len(audit.get("route_node_crossings", [])),
            "route_endpoint_issues": len(audit.get("route_endpoint_issues", [])),
            "bends": audit.get("bends", 0),
            "crossings": audit.get("crossings", 0),
        })
    (GALLERY / "summary.json").write_text(json.dumps({"schema": "raphit-gallery-summary/1", "entries": summary}, indent=2))

    if not wanted and not args.no_contact:
        available = [e for e in entries if (out_dirs["png"] / f"{e['id']}.png").exists()]
        if available:
            make_contact_sheet(available[:16], out_dirs["png"], GALLERY / "overview-1.png", cols=4, cell_w=500, cell_h=350)
            make_contact_sheet(available[16:], out_dirs["png"], GALLERY / "overview-2.png", cols=4, cell_w=500, cell_h=350)
            make_contact_sheet(available, out_dirs["png"], GALLERY / "overview.png", cols=4, cell_w=400, cell_h=285)
        write_html(manifest, results)

    if failures:
        print("\nFAILURES:", file=sys.stderr)
        for eid, err in failures:
            print(f" - {eid}: {err}", file=sys.stderr)
        sys.exit(1)
    bad = [e for e in summary if e["id"] in results and not e["structural_clean"]]
    if bad and not args.allow_structural_issues:
        print("\nSTRUCTURAL AUDIT FAILURES:", file=sys.stderr)
        for e in bad:
            print(f" - {e['id']}: issues={e['structural_issues']} overlaps={e['node_overlaps']}", file=sys.stderr)
        sys.exit(1)
    print(f"Structural audit: {len(summary) - len([e for e in summary if e['id'] not in results]) - len(bad)}/{len([e for e in summary if e['id'] in results])} clean")
    print(f"Done: {len(results)} entries with outputs, summary at gallery/summary.json")


if __name__ == "__main__":
    main()
