"""Sharded benchmark runner (<= 120s) + merger for xep-hinh-hoc (build/nest + tools/checker.py).

Supports:
  - Running on train/set_*.json with --shard-index & --num-shards (e.g. 20 parallel GitHub Actions VMs)
  - Merging shard CSVs into a single CSV + JSON summary + Markdown summary table
"""
from __future__ import annotations

import argparse
import csv
import glob
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

from shapely.geometry import Polygon

ROOT = Path(__file__).resolve().parent
TOOLS_DIR = ROOT / "tools"
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import checker  # noqa: E402

NEST_BIN = ROOT / "build" / ("nest.exe" if os.name == "nt" else "nest")
TRAIN_DIR = ROOT / "train"

FIELDNAMES = [
    "suite",
    "test",
    "U",
    "n",
    "valid",
    "within_120s",
    "util_pct",
    "WA",
    "elapsed",
    "error",
]


def compute_upper_bound(data: dict) -> int:
    a_set = 0.0
    for p in data["pieces"]:
        if "radius" in p:
            area = math.pi * float(p["radius"]) ** 2
        else:
            area = Polygon(p["vertices"]).area
        a_set += int(p["quantity"]) * area
    return int((float(data["L"]) * float(data["W"])) // a_set) if a_set > 0 else 0


def run_single_test(
    inp_path: Path,
    seconds: int = 110,
    seed: int = 1,
    threads: int = 4,
    suite: str = "train",
) -> dict:
    data = json.loads(inp_path.read_text(encoding="utf-8-sig"))
    u_bound = compute_upper_bound(data)
    with tempfile.TemporaryDirectory(prefix="xhh-bench-") as tmp:
        out_json = Path(tmp) / "out.json"
        t0 = time.monotonic()
        try:
            subprocess.run(
                [
                    str(NEST_BIN),
                    str(inp_path),
                    str(out_json),
                    "--time",
                    str(seconds),
                    "--seed",
                    str(seed),
                    "--threads",
                    str(threads),
                ],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                timeout=max(125, seconds + 25),
                check=False,
            )
            elapsed = round(time.monotonic() - t0, 2)
            out_data = json.loads(out_json.read_text(encoding="utf-8")) if out_json.is_file() else {"placements": []}
            chk = checker.check(data, out_data)
        except Exception as exc:  # noqa: BLE001
            elapsed = round(time.monotonic() - t0, 2)
            chk = {
                "valid": False,
                "n": 0,
                "WA": float(data["L"]) * float(data["W"]),
                "utilization": 0.0,
                "errors": [str(exc)],
            }

    util_pct = round(float(chk.get("utilization", 0.0)) * 100.0, 3)
    return {
        "suite": suite,
        "test": inp_path.name,
        "U": u_bound,
        "n": int(chk.get("n", 0)),
        "valid": bool(chk.get("valid", False)),
        "within_120s": elapsed <= 120.0,
        "util_pct": util_pct,
        "WA": round(float(chk.get("WA", float(data["L"]) * float(data["W"]))), 2),
        "elapsed": elapsed,
        "error": "; ".join(str(e) for e in chk.get("errors", [])[:2]),
    }


def summarize_csv(csv_path: Path) -> dict:
    rows = list(csv.DictReader(csv_path.open("r", encoding="utf-8")))
    if not rows:
        return {}
    cnt = len(rows)
    sum_n = sum(int(r["n"]) for r in rows)
    avg_n = sum_n / cnt
    avg_util = sum(float(r["util_pct"]) for r in rows) / cnt
    avg_elapsed = sum(float(r["elapsed"]) for r in rows) / cnt
    avg_wa = sum(float(r["WA"]) for r in rows) / cnt
    valid_cnt = sum(1 for r in rows if r["valid"] == "True")
    ok_time = sum(1 for r in rows if r["within_120s"] == "True")
    contest_sum_n = sum(int(r["n"]) for r in rows if r["valid"] == "True" and r["within_120s"] == "True")
    contest_avg_n = contest_sum_n / cnt
    max_t = max(float(r["elapsed"]) for r in rows)
    overall = dict(
        tests=cnt,
        sum_n=sum_n,
        avg_n=round(avg_n, 3),
        contest_sum_n=contest_sum_n,
        contest_avg_n=round(contest_avg_n, 3),
        avg_util_pct=round(avg_util, 3),
        avg_elapsed_s=round(avg_elapsed, 3),
        max_elapsed_s=round(max_t, 2),
        avg_wa=round(avg_wa, 2),
        valid=valid_cnt,
        within_120s=ok_time,
    )
    print(
        f"[Summary] tests={cnt} | avg_n={avg_n:.3f} (sum={sum_n}, BTC={contest_avg_n:.3f}) | "
        f"avg_util={avg_util:.3f}% | avg_time={avg_elapsed:.2f}s (max={max_t:.2f}s) | "
        f"valid={valid_cnt}/{cnt} | <=120s={ok_time}/{cnt}",
        flush=True,
    )
    csv_path.with_suffix(".summary.json").write_text(
        json.dumps({"overall": overall}, indent=2, ensure_ascii=False), encoding="utf-8"
    )
    return overall


def merge_shards(pattern: str, out_csv: Path, markdown_out: Path | None = None) -> dict:
    paths = sorted(glob.glob(pattern, recursive=True))
    if not paths:
        raise FileNotFoundError(f"No shard CSV files matched: {pattern}")
    merged: dict[tuple[str, str], dict] = {}
    for p in paths:
        with open(p, "r", encoding="utf-8") as f:
            for row in csv.DictReader(f):
                merged[(row["suite"], row["test"])] = row
    ordered = [merged[k] for k in sorted(merged.keys())]
    out_csv.parent.mkdir(parents=True, exist_ok=True)
    with out_csv.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=FIELDNAMES)
        writer.writeheader()
        writer.writerows(ordered)
    print(f"[Merge] Merged {len(paths)} shards -> {len(ordered)} tests into {out_csv}", flush=True)
    overall = summarize_csv(out_csv)
    if markdown_out is not None and overall:
        failed = [r for r in ordered if r["within_120s"] != "True" or r["valid"] != "True"]
        lines = [
            "## Kết quả Benchmark 1.000 Test (`xep-hinh-hoc` · <= 120s/set)",
            "",
            "| Chỉ số | Giá trị |",
            "|---|---|",
            f"| Tổng số test hoàn thành | **{overall['tests']}** |",
            f"| Hợp lệ (`tools/checker.py`) | **{overall['valid']} / {overall['tests']}** |",
            f"| Đúng hạn (`<= 120s`) | **{overall['within_120s']} / {overall['tests']}** |",
            f"| Trung bình số bộ (`avg_n`) | **{overall['avg_n']:.3f}** (tổng `{overall['sum_n']}`) |",
            f"| Trung bình số bộ theo luật BTC (`valid & <=120s`) | **{overall['contest_avg_n']:.3f}** (tổng `{overall['contest_sum_n']}`) |",
            f"| Trung bình % che phủ (`avg_util_pct`) | **{overall['avg_util_pct']:.3f}%** |",
            f"| Trung bình thời gian chạy (`avg_elapsed_s`) | **{overall['avg_elapsed_s']:.2f}s** (max `{overall['max_elapsed_s']:.2f}s`) |",
            f"| Trung bình diện tích dư (`avg_wa`) | **{overall['avg_wa']:,.2f}** |",
            "",
        ]
        if failed:
            lines.append(f"### Danh sách test lỗi / quá 120s ({len(failed)} test)")
            lines.append("| Test | n/U | valid | elapsed(s) | error |")
            lines.append("|---|---|---|---|---|")
            for r in failed[:30]:
                lines.append(f"| {r['test']} | {r['n']}/{r['U']} | {r['valid']} | {r['elapsed']} | {r['error']} |")
        markdown_out.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return overall


def main() -> None:
    ap = argparse.ArgumentParser(description="Sharded benchmark runner for xep-hinh-hoc (train 1000 sets)")
    ap.add_argument("--seconds", type=int, default=110)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--threads", type=int, default=4)
    ap.add_argument("--limit", type=int, default=None)
    ap.add_argument("--shard-index", type=int, default=0)
    ap.add_argument("--num-shards", type=int, default=1)
    ap.add_argument("--input-dir", type=Path, default=TRAIN_DIR)
    ap.add_argument("--pattern", type=str, default="set_*.json")
    ap.add_argument("--suite", type=str, default="train")
    ap.add_argument("--out", type=Path, default=ROOT / "results" / "benchmark.csv")
    ap.add_argument("--merge-glob", type=str, default=None)
    ap.add_argument("--markdown-out", type=Path, default=None)
    args = ap.parse_args()

    if args.merge_glob:
        merge_shards(args.merge_glob, args.out, args.markdown_out)
        return

    if not NEST_BIN.is_file():
        raise FileNotFoundError(f"Binary not found: {NEST_BIN}. Build with CMake first.")

    files = sorted(args.input_dir.glob(args.pattern))
    if args.limit is not None:
        files = files[: args.limit]
    if args.num_shards > 1:
        files = [p for idx, p in enumerate(files) if idx % args.num_shards == args.shard_index]
    if not files:
        raise FileNotFoundError(f"No {args.input_dir}/{args.pattern} files for shard {args.shard_index}/{args.num_shards}")

    args.out.parent.mkdir(parents=True, exist_ok=True)
    print(
        f"[Bench] shard={args.shard_index}/{args.num_shards} | tests={len(files)} | "
        f"seconds={args.seconds}s | threads={args.threads} | out={args.out}",
        flush=True,
    )
    t_all = time.monotonic()
    with args.out.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=FIELDNAMES)
        writer.writeheader()
        f.flush()
        for idx, p in enumerate(files, 1):
            res = run_single_test(p, seconds=args.seconds, seed=args.seed, threads=args.threads, suite=args.suite)
            writer.writerow(res)
            f.flush()
            print(
                f"[{idx}/{len(files)}] {res['test']}: n={res['n']}/{res['U']} | "
                f"util={res['util_pct']}% | time={res['elapsed']}s | valid={res['valid']} | <=120s={res['within_120s']}",
                flush=True,
            )
    print(f"[Bench] Finished {len(files)} tests in {time.monotonic() - t_all:.1f}s.", flush=True)
    summarize_csv(args.out)


if __name__ == "__main__":
    main()
