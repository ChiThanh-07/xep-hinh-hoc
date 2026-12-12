"""Benchmark the nesting solver on dataset files (docs/SPEC.md section 7).

Usage:
    python tools/bench.py (--files a.json b.json | --sample K [--sample-seed S] | --all | --range A B)
                          [--jobs J] [--timeout SEC] [--label NAME] [--solver PATH]
                          [--compare runs/<A>/results.csv] [-- <extra solver args>]

Example:
    python tools/bench.py --sample 50 --jobs 4 --label greedy -- --time 10 --threads 4

Each file is solved by `<solver> <input> <run_dir>/out/<stem>.json <extra args>`; wall time is
measured per run. A run that exceeds --timeout (default 130 s) is killed and scored invalid
(n = 0, WA = L*W), as the contest does. Every output is validated with tools/checker.check, the
source of truth for n and validity.

Concurrency: --jobs runs J solver processes at once (default 1, since the solver is itself
multi-threaded). Keep jobs x solver threads <= the number of CPU cores, otherwise runs compete
for cores and wall times (and time-limited results) get worse than in the contest.

Results go to runs/<timestamp>_<label>/: results.csv, out/*.json (layouts), out/*.log (solver
stderr) and meta.json (command line). Per file the CSV holds n, valid, WA, utilization, wall
time, ub = floor(L*W / A_set), ub_gap = floor((L+1)(W+1) / sum q*(A + 0.5*perimeter + pi/4)),
n / ub_gap, A_set (set area, circles pi*r^2), sheet_area = L*W, plus every `key=value` token
of the solver's last stderr line as a `solver_<key>` column. Exit code 1 if any output is invalid.

Scoring: the contest ranks on total waste area, sum over files of WA = L*W - n*A_set (an invalid
or timed-out file counts WA = L*W). The summary leads with total WA and WA / total sheet area;
--compare reports the WA delta per file (tie tolerance 0.01 mm^2) as well as the n changes.
"""
from __future__ import annotations

import argparse
import csv
import datetime as _dt
import json
import math
import os
import random
import re
import subprocess
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))
from checker import check  # noqa: E402

DEFAULT_DATA = os.path.join(ROOT, "data", "raw", "train")
DEFAULT_SOLVER = os.path.join(ROOT, "build", "nest.exe")
DEFAULT_RUNS = os.path.join(ROOT, "runs")

BASE_COLUMNS = ["file", "n", "valid", "WA", "utilization", "time_s", "timeout", "returncode",
                "ub", "ub_gap", "n_over_ub_gap", "A_set", "n_errors", "first_error", "sheet_area"]
WA_TIE = 0.01  # mm^2: contest tie tolerance on WA per file
_KV = re.compile(r"([A-Za-z_][A-Za-z0-9_.\-]*)=(\S+)")


# ---------------------------------------------------------------------------- bounds
def _poly_area_perimeter(verts) -> tuple[float, float]:
    n = len(verts)
    a = p = 0.0
    for k in range(n):
        x0, y0 = float(verts[k][0]), float(verts[k][1])
        x1, y1 = float(verts[(k + 1) % n][0]), float(verts[(k + 1) % n][1])
        a += x0 * y1 - x1 * y0
        p += math.hypot(x1 - x0, y1 - y0)
    return abs(a) / 2.0, p


def piece_area_perimeter(piece: dict) -> tuple[float, float]:
    if "radius" in piece:
        r = float(piece["radius"])
        return math.pi * r * r, 2.0 * math.pi * r
    return _poly_area_perimeter(piece["vertices"])


def bounds(inp: dict) -> dict:
    """Area bounds for one input: A_set, ub = floor(L*W/A_set) and the gap-aware ub_gap.

    ub_gap: each piece, inflated by 0.5 mm (the half gap), has area A + 0.5*perimeter + pi*0.25
    (exact for convex pieces, Steiner formula) and must fit in the sheet inflated by 0.5 mm,
    whose area is (L+1)(W+1).
    """
    L, W = float(inp["L"]), float(inp["W"])
    a_set = 0.0
    a_gap = 0.0
    for pc in inp["pieces"]:
        q = int(pc["quantity"])
        a, per = piece_area_perimeter(pc)
        a_set += q * a
        a_gap += q * (a + 0.5 * per + math.pi * 0.25)
    return {"A_set": a_set,
            "ub": math.floor(L * W / a_set) if a_set > 0 else 0,
            "ub_gap": math.floor((L + 1.0) * (W + 1.0) / a_gap) if a_gap > 0 else 0}


def parse_kv(line: str) -> dict:
    """All key=value tokens of a stderr line, as strings."""
    return {k: v for k, v in _KV.findall(line or "")}


# ---------------------------------------------------------------------------- file selection
def _dataset(data_dir: str) -> list[str]:
    return sorted(os.path.join(data_dir, f) for f in os.listdir(data_dir)
                  if f.startswith("set_") and f.endswith(".json"))


def select_files(a) -> list[str]:
    if a.files:
        return [os.path.abspath(f) for f in a.files]
    allf = _dataset(a.data)
    if a.all:
        return allf
    if a.range is not None:
        lo, hi = a.range
        out = []
        for f in allf:
            m = re.match(r"set_(\d+)\.json$", os.path.basename(f))
            if m and lo <= int(m.group(1)) <= hi:
                out.append(f)
        return out
    k = min(a.sample, len(allf))
    return sorted(random.Random(a.sample_seed).sample(allf, k))


# ---------------------------------------------------------------------------- running
def _solver_cmd(solver: str) -> list[str]:
    if solver.lower().endswith(".py"):
        return [sys.executable, solver]
    return [solver]


def run_one(path: str, out_dir: str, solver: str, extra: list[str], timeout: float) -> dict:
    stem = os.path.splitext(os.path.basename(path))[0]
    out_path = os.path.join(out_dir, stem + ".json")
    log_path = os.path.join(out_dir, stem + ".log")
    if os.path.exists(out_path):
        os.remove(out_path)
    with open(path, "r", encoding="utf-8") as f:
        inp = json.load(f)
    b = bounds(inp)
    sheet = float(inp["L"]) * float(inp["W"])

    cmd = _solver_cmd(solver) + [path, out_path] + list(extra)
    t0 = time.perf_counter()
    timed_out = False
    rc = None
    try:
        proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        try:
            _so, se = proc.communicate(timeout=timeout)
        except subprocess.TimeoutExpired:
            timed_out = True
            proc.kill()
            _so, se = proc.communicate()
        rc = proc.returncode
        stderr = se.decode("utf-8", "replace")
    except OSError as e:
        stderr = f"cannot start solver: {e}"
    elapsed = time.perf_counter() - t0
    with open(log_path, "w", encoding="utf-8") as f:
        f.write(stderr)
    lines = [ln for ln in stderr.splitlines() if ln.strip()]
    kv = parse_kv(lines[-1]) if lines else {}

    if timed_out:
        res = {"valid": False, "n": 0, "WA": sheet, "utilization": 0.0,
               "errors": [f"timeout after {timeout:g} s (killed)"]}
        if os.path.exists(out_path):  # a killed run's partial output does not count
            os.replace(out_path, out_path + ".timeout")
    else:
        try:
            with open(out_path, "r", encoding="utf-8") as f:
                out = json.load(f)
            res = check(inp, out, max_errors=5)
        except (OSError, ValueError) as e:
            res = {"valid": False, "n": 0, "WA": sheet, "utilization": 0.0,
                   "errors": [f"no readable output (rc={rc}): {e}"]}

    n = int(res["n"])
    row = {"file": os.path.basename(path), "n": n, "valid": bool(res["valid"]),
           "WA": res["WA"] if res["WA"] is not None else sheet,
           "utilization": round(float(res["utilization"]), 6), "time_s": round(elapsed, 3),
           "timeout": timed_out, "returncode": rc, "ub": b["ub"], "ub_gap": b["ub_gap"],
           "n_over_ub_gap": round(n / b["ub_gap"], 6) if b["ub_gap"] else 0.0,
           "A_set": round(b["A_set"], 6), "n_errors": len(res["errors"]),
           "first_error": res["errors"][0] if res["errors"] else "", "sheet_area": sheet}
    for k, v in kv.items():
        row["solver_" + k] = v
    return row


def make_run_dir(runs_root: str, label: str) -> str:
    stamp = _dt.datetime.now().strftime("%Y%m%d-%H%M%S")
    safe = re.sub(r"[^A-Za-z0-9_.\-]+", "-", label).strip("-") or "run"
    base = os.path.join(runs_root, f"{stamp}_{safe}")
    d, k = base, 1
    while os.path.exists(d):
        k += 1
        d = f"{base}-{k}"
    os.makedirs(os.path.join(d, "out"))
    return d


def write_csv(path: str, rows: list[dict]) -> None:
    extra = sorted({k for r in rows for k in r} - set(BASE_COLUMNS))
    cols = BASE_COLUMNS + extra
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        for r in rows:
            w.writerow({c: r.get(c, "") for c in cols})


# ---------------------------------------------------------------------------- reporting
def summarize(rows: list[dict]) -> dict:
    m = len(rows)
    if m == 0:
        return {"files": 0}
    times = [r["time_s"] for r in rows]
    total_wa = sum(float(r["WA"]) for r in rows)
    sheets = [float(r["sheet_area"]) for r in rows if r.get("sheet_area") not in (None, "")]
    total_sheet = sum(sheets) if len(sheets) == m else None
    return {"files": m,
            "valid_pct": 100.0 * sum(r["valid"] for r in rows) / m,
            "mean_n": sum(r["n"] for r in rows) / m,
            "mean_n_over_ub_gap": sum(r["n_over_ub_gap"] for r in rows) / m,
            "mean_utilization": sum(r["utilization"] for r in rows) / m,
            "total_WA": total_wa, "total_sheet": total_sheet,
            "WA_pct": 100.0 * total_wa / total_sheet if total_sheet else None,
            "mean_time_s": sum(times) / m, "max_time_s": max(times),
            "timeouts": sum(bool(r["timeout"]) for r in rows)}


def format_summary(s: dict) -> str:
    if not s.get("files"):
        return "no files"
    wa_pct = f"{s['WA_pct']:.3f}%" if s.get("WA_pct") is not None else "-"
    items = [("total WA", f"{s['total_WA']:.1f}"), ("WA/sheet", wa_pct),
             ("files", f"{s['files']}"), ("valid", f"{s['valid_pct']:.1f}%"),
             ("mean n", f"{s['mean_n']:.3f}"), ("mean n/ub_gap", f"{s['mean_n_over_ub_gap']:.4f}"),
             ("mean util", f"{s['mean_utilization']:.4f}"),
             ("mean time", f"{s['mean_time_s']:.2f}s"), ("max time", f"{s['max_time_s']:.2f}s"),
             ("timeouts", f"{s['timeouts']}")]
    w = [max(len(k), len(v)) for k, v in items]
    head = " | ".join(k.rjust(x) for (k, _), x in zip(items, w))
    val = " | ".join(v.rjust(x) for (_, v), x in zip(items, w))
    return head + "\n" + "-+-".join("-" * x for x in w) + "\n" + val


def _num(v, default=None):
    try:
        return float(v)
    except (TypeError, ValueError):
        return default


def _row_wa(r: dict, ref: dict | None = None) -> float | None:
    """WA of a CSV/result row; if the column is missing or empty, L*W - n*A_set, taking
    sheet_area / A_set from `ref` (the same input in the other run) when the row lacks them."""
    wa = _num(r.get("WA"))
    if wa is not None:
        return wa
    src = [r] + ([ref] if ref else [])
    sheet = next((_num(x.get("sheet_area")) for x in src if _num(x.get("sheet_area")) is not None), None)
    a_set = next((_num(x.get("A_set")) for x in src if _num(x.get("A_set")) is not None), None)
    n = _num(r.get("n"), 0.0)
    valid = str(r.get("valid", "True")) not in ("False", "false", "0")
    if sheet is None:
        return None
    if not valid or a_set is None:
        return sheet if not valid or n == 0 else None
    return sheet - n * a_set


def compare(rows: list[dict], prev_csv: str) -> dict:
    """Compare this run with an earlier results.csv over the files present in both.

    WA (contest metric, lower is better): totals before/after, delta (negative = better),
    files better/worse/same with tie tolerance WA_TIE, top 5 improvements, every file that got
    worse. n: gained/lost/same lists (file, n_prev, n_now) and total delta. Old CSVs without a
    WA column get WA = L*W - n*A_set recomputed from this run's row of the same file.
    """
    prev = {}
    with open(prev_csv, "r", encoding="utf-8", newline="") as f:
        for r in csv.DictReader(f):
            prev[r["file"]] = r
    gained, lost, same, new = [], [], [], []
    wa_better, wa_worse, wa_same = [], [], []
    wa_before = wa_after = 0.0
    wa_missing = []
    for r in rows:
        p = prev.get(r["file"])
        if p is None:
            new.append(r["file"])
            continue
        n_now, n_prev = int(float(r["n"])), int(float(p["n"]))
        d = n_now - n_prev
        (gained if d > 0 else lost if d < 0 else same).append((r["file"], n_prev, n_now))
        wa_now, wa_prev = _row_wa(r), _row_wa(p, ref=r)
        if wa_now is None or wa_prev is None:
            wa_missing.append(r["file"])
            continue
        wa_before += wa_prev
        wa_after += wa_now
        dwa = wa_now - wa_prev
        item = (r["file"], n_prev, n_now, dwa)
        (wa_better if dwa < -WA_TIE else wa_worse if dwa > WA_TIE else wa_same).append(item)
    wa_better.sort(key=lambda x: x[3])
    wa_worse.sort(key=lambda x: -x[3])
    return {"gained": gained, "lost": lost, "same": same, "not_in_previous": new,
            "delta_total": sum(g[2] - g[1] for g in gained + lost),
            "WA_before": wa_before, "WA_after": wa_after, "WA_delta": wa_after - wa_before,
            "WA_better": wa_better, "WA_worse": wa_worse, "WA_same": wa_same,
            "WA_top_improved": wa_better[:5], "WA_missing": wa_missing}


def format_compare(c: dict, prev_csv: str) -> str:
    out = [f"compare vs {prev_csv}",
           f"  total WA {c['WA_before']:.1f} -> {c['WA_after']:.1f}, delta {c['WA_delta']:+.1f} "
           f"(negative = better)",
           f"  WA per file: better {len(c['WA_better'])}, worse {len(c['WA_worse'])}, "
           f"same {len(c['WA_same'])} (tie tol {WA_TIE:g} mm^2)",
           f"  n: gained {len(c['gained'])}, lost {len(c['lost'])}, same {len(c['same'])}, "
           f"total n delta {c['delta_total']:+d}"]
    if c["not_in_previous"]:
        out.append(f"  not in previous run: {len(c['not_in_previous'])} files")
    if c["WA_missing"]:
        out.append(f"  WA unknown (skipped from totals): {' '.join(c['WA_missing'])}")
    for fname, a, b, d in c["WA_top_improved"]:
        out.append(f"  BEST  {fname}: n {a} -> {b}, dWA {d:+.1f}")
    for fname, a, b, d in c["WA_worse"]:
        out.append(f"  WORSE {fname}: n {a} -> {b}, dWA {d:+.1f}")
    return "\n".join(out)


# ---------------------------------------------------------------------------- main
def main(argv=None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    orig_argv = list(argv)
    extra: list[str] = []
    if "--" in argv:
        i = argv.index("--")
        argv, extra = argv[:i], argv[i + 1:]
    ap = argparse.ArgumentParser(description="Benchmark the solver; args after -- go to the solver.")
    sel = ap.add_mutually_exclusive_group(required=True)
    sel.add_argument("--files", nargs="+", help="explicit input files")
    sel.add_argument("--sample", type=int, help="deterministic random sample of K dataset files")
    sel.add_argument("--all", action="store_true", help="every dataset file")
    sel.add_argument("--range", type=int, nargs=2, metavar=("A", "B"),
                     help="dataset files set_A .. set_B (inclusive)")
    ap.add_argument("--sample-seed", type=int, default=0)
    ap.add_argument("--data", default=DEFAULT_DATA, help="dataset dir (default data/raw/train)")
    ap.add_argument("--solver", default=DEFAULT_SOLVER, help="solver executable (.py runs with python)")
    ap.add_argument("--jobs", type=int, default=1,
                    help="concurrent solver processes (default 1); keep jobs x solver threads <= cores")
    ap.add_argument("--timeout", type=float, default=130.0, help="hard per-run limit in s (default 130)")
    ap.add_argument("--label", default="run")
    ap.add_argument("--runs-dir", default=DEFAULT_RUNS, help="parent of run dirs (default runs/)")
    ap.add_argument("--compare", metavar="CSV", help="results.csv of an earlier run")
    a = ap.parse_args(argv)

    files = select_files(a)
    if not files:
        print("no input files selected", file=sys.stderr)
        return 2
    run_dir = make_run_dir(a.runs_dir, a.label)
    out_dir = os.path.join(run_dir, "out")
    with open(os.path.join(run_dir, "meta.json"), "w", encoding="utf-8") as f:
        json.dump({"argv": orig_argv, "solver": a.solver,
                   "solver_args": extra, "jobs": a.jobs, "timeout": a.timeout,
                   "files": [os.path.basename(p) for p in files],
                   "started": _dt.datetime.now().isoformat(timespec="seconds")}, f, indent=1)

    cores = os.cpu_count() or 1
    if a.jobs > cores:
        print(f"warning: --jobs {a.jobs} > {cores} cores", file=sys.stderr)
    print(f"bench: {len(files)} files, jobs={a.jobs}, timeout={a.timeout:g}s, "
          f"solver args={extra} -> {run_dir}", file=sys.stderr)

    lock = threading.Lock()
    done = [0]

    def task(p):
        r = run_one(p, out_dir, a.solver, extra, a.timeout)
        with lock:
            done[0] += 1
            flag = "ok" if r["valid"] else ("TIMEOUT" if r["timeout"] else "INVALID")
            print(f"[{done[0]}/{len(files)}] {r['file']}: n={r['n']} ub_gap={r['ub_gap']} "
                  f"{r['time_s']:.2f}s {flag}", file=sys.stderr, flush=True)
        return r

    with ThreadPoolExecutor(max_workers=max(1, a.jobs)) as ex:
        rows = list(ex.map(task, files))
    rows.sort(key=lambda r: r["file"])

    csv_path = os.path.join(run_dir, "results.csv")
    write_csv(csv_path, rows)
    print(format_summary(summarize(rows)))
    print(f"run dir: {run_dir}")
    if a.compare:
        print(format_compare(compare(rows, a.compare), a.compare))
    bad = [r["file"] for r in rows if not r["valid"]]
    if bad:
        print(f"INVALID ({len(bad)}): {' '.join(bad)}")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
