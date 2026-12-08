"""Render a nesting layout as SVG (or a self-contained HTML page) for review and the demo.

Usage:
    python tools/viz.py <input.json> <output.json> -o layout.svg [--scale 0.2] [--labels] [--html]

The sheet is drawn with the y axis flipped (problem y points up). Pieces are filled with a
colour per set_id (qualitative palette, cycling; light fill, darker 0.5 px stroke), circles
as <circle>. The title line shows n, utilization, WA and validity from tools/checker.check.
Invalid layouts still render; pieces named by a checker error ("placement #i") are outlined
in red. Drawing coordinates are in mm, rounded to 0.01 mm; --scale is pixels per mm.
--html writes an HTML page with the SVG and a small stats table instead of a bare SVG.
"""
from __future__ import annotations

import argparse
import html
import json
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))
from checker import check  # noqa: E402
from bench import bounds  # noqa: E402

# Tableau 10 (qualitative); cycles when there are more sets.
PALETTE = ["#4e79a7", "#f28e2b", "#e15759", "#76b7b2", "#59a14f",
           "#edc948", "#b07aa1", "#ff9da7", "#9c755f", "#bab0ac"]
BAD = "#d00000"
_PLACEMENT = re.compile(r"placement #(\d+)")


def _mix(hex_color: str, other: tuple[int, int, int], t: float) -> str:
    r, g, b = (int(hex_color[i:i + 2], 16) for i in (1, 3, 5))
    m = [round(c + (o - c) * t) for c, o in zip((r, g, b), other)]
    return "#%02x%02x%02x" % tuple(m)


def set_colors(sid, order: dict) -> tuple[str, str]:
    """(fill, stroke) for a set: light tint and darker shade of the palette colour."""
    if sid not in order:
        order[sid] = len(order)
    base = PALETTE[order[sid] % len(PALETTE)]
    return _mix(base, (255, 255, 255), 0.55), _mix(base, (0, 0, 0), 0.35)


def _f(v: float) -> str:
    s = f"{round(float(v), 2):.2f}".rstrip("0").rstrip(".")
    return "0" if s in ("-0", "") else s


def bad_placements(errors: list[str]) -> set[int]:
    return {int(m) for e in errors for m in _PLACEMENT.findall(e)}


def render_svg(inp: dict, out: dict, scale: float = 0.2, labels: bool = False,
               res: dict | None = None) -> str:
    if res is None:
        res = check(inp, out, max_errors=None)
    L, W = float(inp["L"]), float(inp["W"])
    specs = {p["id"]: p for p in inp["pieces"]}
    bad = bad_placements(res["errors"])
    placements = out.get("placements", []) if isinstance(out, dict) else []

    title_h = 16.0 / scale      # title band height in mm (16 px on screen)
    margin = 4.0 / scale
    font = 11.0 / scale
    vb = (-margin, -title_h, L + 2 * margin, W + title_h + margin)
    wa = res["WA"]
    title = (f"n={res['n']}  utilization={res['utilization']:.4f}  "
             f"WA={wa:.6g}  valid={res['valid']}" if wa is not None else
             f"n={res['n']}  valid={res['valid']}")
    if not res["valid"]:
        title += f"  ({len(res['errors'])} errors, violating pieces in red)"

    parts = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{_f(vb[2] * scale)}" '
             f'height="{_f(vb[3] * scale)}" viewBox="{" ".join(_f(v) for v in vb)}">',
             f'<text x="0" y="{_f(-title_h * 0.3)}" font-family="sans-serif" '
             f'font-size="{_f(font)}" fill="#222">{html.escape(title)}</text>',
             # flip y: problem y up -> SVG y down
             f'<g transform="matrix(1 0 0 -1 0 {_f(W)})" stroke-width="0.5" '
             f'vector-effect="non-scaling-stroke">',
             f'<rect class="sheet" x="0" y="0" width="{_f(L)}" height="{_f(W)}" fill="#fafafa" '
             f'stroke="#333" stroke-width="1" vector-effect="non-scaling-stroke"/>']
    texts = []
    order: dict = {}
    bad_elems = []
    for i, pl in enumerate(placements):
        if not isinstance(pl, dict):
            continue
        spec = specs.get(pl.get("piece_id"))
        fill, stroke = set_colors(pl.get("set_id"), order)
        is_bad = i in bad
        attrs = (f'class="piece{" bad" if is_bad else ""}" data-i="{i}" fill="{fill}" '
                 f'stroke="{BAD if is_bad else stroke}" stroke-width="{1.5 if is_bad else 0.5}" '
                 f'vector-effect="non-scaling-stroke"')
        try:
            if spec is not None and "radius" in spec and "center" in pl:
                cx, cy = float(pl["center"][0]), float(pl["center"][1])
                el = f'<circle {attrs} cx="{_f(cx)}" cy="{_f(cy)}" r="{_f(spec["radius"])}"/>'
                lx, ly = cx, cy
            elif "vertices" in pl:
                pts = [(float(p[0]), float(p[1])) for p in pl["vertices"]]
                if len(pts) < 3:
                    continue
                el = f'<polygon {attrs} points="{" ".join(_f(x) + "," + _f(y) for x, y in pts)}"/>'
                lx = sum(p[0] for p in pts) / len(pts)
                ly = sum(p[1] for p in pts) / len(pts)
            else:
                continue
        except (TypeError, ValueError, IndexError):
            continue
        (bad_elems if is_bad else parts).append(el)  # red outlines drawn on top
        if labels:
            texts.append(f'<text x="{_f(lx)}" y="{_f(W - ly)}" font-family="sans-serif" '
                         f'font-size="{_f(9.0 / scale)}" text-anchor="middle" '
                         f'dominant-baseline="middle" fill="#222">{html.escape(str(pl.get("set_id")))}</text>')
    parts += bad_elems
    parts.append("</g>")
    parts += texts
    parts.append("</svg>")
    return "\n".join(parts)


def render_html(inp: dict, out: dict, scale: float = 0.2, labels: bool = False,
                names: tuple[str, str] = ("", "")) -> str:
    res = check(inp, out, max_errors=None)
    svg = render_svg(inp, out, scale, labels, res)
    b = bounds(inp)
    n_pl = len(out.get("placements", [])) if isinstance(out, dict) else 0
    rows = [("input", names[0]), ("output", names[1]), ("valid", res["valid"]), ("n (sets)", res["n"]),
            ("ub = floor(LW / A_set)", b["ub"]), ("ub_gap", b["ub_gap"]),
            ("n / ub_gap", f"{res['n'] / b['ub_gap']:.3f}" if b["ub_gap"] else "-"),
            ("utilization", f"{res['utilization']:.4f}"),
            ("WA (mm²)", f"{res['WA']:.6g}" if res["WA"] is not None else "-"),
            ("placements", n_pl), ("errors", len(res["errors"]))]
    table = "\n".join(f"<tr><th>{html.escape(str(k))}</th><td>{html.escape(str(v))}</td></tr>"
                      for k, v in rows)
    errs = ""
    if res["errors"]:
        items = "\n".join(f"<li>{html.escape(e)}</li>" for e in res["errors"][:50])
        more = f"<p>... {len(res['errors']) - 50} more</p>" if len(res["errors"]) > 50 else ""
        errs = f"<h2>Errors</h2><ul>{items}</ul>{more}"
    return f"""<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><title>Layout {html.escape(names[0])}</title>
<style>
body {{ font-family: sans-serif; margin: 16px; color: #222; }}
table {{ border-collapse: collapse; margin-bottom: 12px; }}
th, td {{ border: 1px solid #ccc; padding: 3px 8px; text-align: left; font-size: 14px; }}
th {{ background: #f3f3f3; font-weight: normal; }}
.layout {{ overflow-x: auto; }}
</style></head><body>
<table>
{table}
</table>
<div class="layout">
{svg}
</div>
{errs}
</body></html>
"""


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Render a nesting layout to SVG / HTML.")
    ap.add_argument("input")
    ap.add_argument("output")
    ap.add_argument("-o", "--out", required=True, help="destination .svg (or .html with --html)")
    ap.add_argument("--scale", type=float, default=0.2, help="pixels per mm (default 0.2)")
    ap.add_argument("--labels", action="store_true", help="write set_id on each piece")
    ap.add_argument("--html", action="store_true", help="self-contained HTML page with stats table")
    a = ap.parse_args(argv)
    with open(a.input, "r", encoding="utf-8") as f:
        inp = json.load(f)
    with open(a.output, "r", encoding="utf-8") as f:
        out = json.load(f)
    if a.html:
        doc = render_html(inp, out, a.scale, a.labels,
                          (os.path.basename(a.input), os.path.basename(a.output)))
    else:
        doc = render_svg(inp, out, a.scale, a.labels)
    with open(a.out, "w", encoding="utf-8") as f:
        f.write(doc)
    print(f"wrote {a.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
