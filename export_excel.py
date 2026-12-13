"""Export benchmark CSV to a clean formatted Excel workbook (.xlsx) with all 1,000 train sets.

Usage:
    python export_excel.py --csv benchmark_results_20/train_1000_benchmark.csv --out benchmark_dpvinh_1000.xlsx
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
import statistics

import openpyxl
from openpyxl.styles import Alignment, Border, Font, PatternFill, Side
from shapely.geometry import Polygon

ROOT = Path(__file__).resolve().parent
TRAIN_DIR = ROOT / "train"


def compute_u(inp_path: Path) -> int:
    data = json.loads(inp_path.read_text(encoding="utf-8-sig"))
    a_set = 0.0
    for p in data["pieces"]:
        if "radius" in p:
            area = math.pi * float(p["radius"]) ** 2
        else:
            area = Polygon(p["vertices"]).area
        a_set += int(p["quantity"]) * area
    return int((float(data["L"]) * float(data["W"])) // a_set) if a_set > 0 else 0


def build_excel(csv_path: Path, out_xlsx: Path) -> None:
    results: dict[str, dict] = {}
    if csv_path.is_file():
        with csv_path.open("r", encoding="utf-8") as f:
            for row in csv.DictReader(f):
                results[row["test"]] = row

    all_tests = sorted(TRAIN_DIR.glob("set_*.json"))
    if not all_tests:
        raise FileNotFoundError(f"No train/set_*.json found in {TRAIN_DIR}")

    wb = openpyxl.Workbook()
    ws = wb.active
    ws.title = "Benchmark_1000"

    headers = [
        "#",
        "Test",
        "n / U",
        "% che phủ",
        "Diện tích thừa WA (mm²)",
        "Thời gian (s)",
        "Hợp lệ",
        "<= 120s",
    ]
    ws.append(headers)

    header_fill = PatternFill("solid", fgColor="1E293B")
    header_font = Font(name="Segoe UI", size=11, bold=True, color="FFFFFF")
    body_font = Font(name="Segoe UI", size=10, color="111827")
    muted_font = Font(name="Segoe UI", size=10, italic=True, color="9CA3AF")
    ok_font = Font(name="Segoe UI", size=10, bold=True, color="15803D")
    bad_font = Font(name="Segoe UI", size=10, bold=True, color="B91C1C")
    zebra_fill = PatternFill("solid", fgColor="F8FAFC")
    pending_fill = PatternFill("solid", fgColor="FEFCE8")
    thin = Side(style="thin", color="CBD5E1")
    border = Border(left=thin, right=thin, top=thin, bottom=thin)

    for col_idx in range(1, len(headers) + 1):
        c = ws.cell(row=1, column=col_idx)
        c.fill = header_fill
        c.font = header_font
        c.alignment = Alignment(horizontal="center", vertical="center", wrap_text=True)
        c.border = border
    ws.row_dimensions[1].height = 28

    completed_rows: list[dict] = []
    for idx, inp_path in enumerate(all_tests, 1):
        name = inp_path.name
        row_num = idx + 1
        r = results.get(name)
        if r is not None:
            completed_rows.append(r)
            n_val = int(r["n"])
            u_val = int(r["U"])
            util_frac = float(r["util_pct"]) / 100.0
            wa_val = float(r["WA"])
            el_val = float(r["elapsed"])
            valid_str = "True" if r["valid"] == "True" else "False"
            ok120_str = "True" if r["within_120s"] == "True" else "False"

            vals = [idx, name, f"{n_val} / {u_val}", util_frac, wa_val, el_val, valid_str, ok120_str]
            ws.append(vals)
            for col_idx in range(1, len(headers) + 1):
                c = ws.cell(row=row_num, column=col_idx)
                c.font = body_font
                c.border = border
                if idx % 2 == 0:
                    c.fill = zebra_fill
                if col_idx in (1, 3, 7, 8):
                    c.alignment = Alignment(horizontal="center", vertical="center")
                elif col_idx == 2:
                    c.alignment = Alignment(horizontal="left", vertical="center")
                else:
                    c.alignment = Alignment(horizontal="right", vertical="center")
            ws.cell(row=row_num, column=4).number_format = "0.000%"
            ws.cell(row=row_num, column=5).number_format = "#,##0.00"
            ws.cell(row=row_num, column=6).number_format = "0.00"
            ws.cell(row=row_num, column=7).font = ok_font if valid_str == "True" else bad_font
            ws.cell(row=row_num, column=8).font = ok_font if ok120_str == "True" else bad_font
        else:
            u_val = compute_u(inp_path)
            vals = [idx, name, f"— / {u_val}", None, None, None, "Chưa chạy", "Chưa chạy"]
            ws.append(vals)
            for col_idx in range(1, len(headers) + 1):
                c = ws.cell(row=row_num, column=col_idx)
                c.font = muted_font
                c.border = border
                c.fill = pending_fill
                if col_idx in (1, 3, 7, 8):
                    c.alignment = Alignment(horizontal="center", vertical="center")
                elif col_idx == 2:
                    c.alignment = Alignment(horizontal="left", vertical="center")
                else:
                    c.alignment = Alignment(horizontal="right", vertical="center")

    ws.freeze_panes = "A2"
    ws.auto_filter.ref = f"A1:H{len(all_tests) + 1}"

    widths = [8, 20, 14, 14, 24, 16, 13, 13]
    for col_idx, w in enumerate(widths, 1):
        ws.column_dimensions[openpyxl.utils.get_column_letter(col_idx)].width = w

    # Sheet 2: Summary
    ws2 = wb.create_sheet("Tong_hop")
    ws2.append(["Chỉ số", "Giá trị đo thực tế (GitHub Actions)", "Ghi chú"])
    for col_idx in range(1, 4):
        c = ws2.cell(row=1, column=col_idx)
        c.fill = header_fill
        c.font = header_font
        c.alignment = Alignment(horizontal="center", vertical="center")
        c.border = border
    ws2.row_dimensions[1].height = 26

    cnt = len(completed_rows)
    if cnt > 0:
        ns = [int(r["n"]) for r in completed_rows]
        us = [int(r["U"]) for r in completed_rows]
        utils = [float(r["util_pct"]) for r in completed_rows]
        was = [float(r["WA"]) for r in completed_rows]
        els = [float(r["elapsed"]) for r in completed_rows]
        valid_c = sum(1 for r in completed_rows if r["valid"] == "True")
        ok120_c = sum(1 for r in completed_rows if r["within_120s"] == "True")
        summary_rows = [
            ("Tổng số test trong tập train", len(all_tests), "train/set_000000.json .. set_000999.json"),
            ("Số test đã chạy có kết quả thực tế", cnt, f"Còn lại {len(all_tests) - cnt} test chưa chạy (để trống, không bịa số liệu)"),
            ("Hợp lệ (tools/checker.py)", f"{valid_c} / {cnt}", f"{valid_c / cnt * 100:.2f}%"),
            ("Đúng hạn (<= 120s)", f"{ok120_c} / {cnt}", f"{ok120_c / cnt * 100:.2f}%"),
            ("Trung bình số bộ (avg_n)", round(statistics.mean(ns), 3), f"Tổng {sum(ns)} / {sum(us)} ({sum(ns) / sum(us) * 100:.2f}% cận trên U)"),
            ("Trung bình % che phủ (avg_util_pct)", f"{statistics.mean(utils):.3f}%", f"Min {min(utils):.3f}% · Max {max(utils):.3f}%"),
            ("Trung bình thời gian chạy (avg_elapsed_s)", f"{statistics.mean(els):.2f}s", f"Min {min(els):.2f}s · Max {max(els):.2f}s"),
            ("Trung bình diện tích thừa WA (mm²)", round(statistics.mean(was), 2), f"Min {min(was):,.2f} · Max {max(was):,.2f}"),
        ]
    else:
        summary_rows = [("Số test đã chạy", 0, "Chưa có dữ liệu CSV")]

    for r_idx, row_vals in enumerate(summary_rows, 2):
        ws2.append(list(row_vals))
        for col_idx in range(1, 4):
            c = ws2.cell(row=r_idx, column=col_idx)
            c.font = body_font
            c.border = border
            if r_idx % 2 == 0:
                c.fill = zebra_fill
    ws2.column_dimensions["A"].width = 40
    ws2.column_dimensions["B"].width = 28
    ws2.column_dimensions["C"].width = 56

    out_xlsx.parent.mkdir(parents=True, exist_ok=True)
    wb.save(out_xlsx)
    print(f"[Excel] Saved {out_xlsx} ({cnt}/{len(all_tests)} completed rows populated).", flush=True)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", type=Path, default=ROOT / "benchmark_results_20" / "train_1000_benchmark.csv")
    ap.add_argument("--out", type=Path, default=ROOT / "benchmark_dpvinh_1000.xlsx")
    args = ap.parse_args()
    build_excel(args.csv, args.out)


if __name__ == "__main__":
    main()
