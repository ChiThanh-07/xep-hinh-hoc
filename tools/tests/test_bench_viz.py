"""Tests for tools/bench.py and tools/viz.py."""
from __future__ import annotations

import csv
import json
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
import bench  # noqa: E402
import viz  # noqa: E402

FIX = Path(__file__).resolve().parent / "fixtures"
EXAMPLE = {"L": 6000, "W": 1500, "pieces": [
    {"id": "R1", "quantity": 2, "vertices": [[0, 0], [60, 0], [60, 80], [0, 80]]},
    {"id": "C1", "quantity": 1, "radius": 50}]}

# Fake solver: copies a known-valid output (example_output_n2.json) for inputs whose name
# contains "good", writes garbage for "bad", sleeps for "slow"; prints a key=value stderr line.
FAKE = r'''
import shutil, sys, time
inp, out = sys.argv[1], sys.argv[2]
src = sys.argv[sys.argv.index("--src") + 1]
if "slow" in inp:
    time.sleep(30)
if "bad" in inp:
    open(out, "w").write('{"placements": [{"set_id": 1, "piece_id": "R1", "center": [0, 0]}]}')
else:
    shutil.copyfile(src, out)
print("starting", file=sys.stderr)
print("nest: n=2 ub=515 util=0.0039 time=0.01", file=sys.stderr)
'''


def test_bounds_statement_example():
    b = bench.bounds(EXAMPLE)
    a_set = 2 * 4800 + math.pi * 2500
    assert b["A_set"] == pytest.approx(a_set)
    assert b["ub"] == math.floor(6000 * 1500 / a_set) == 515
    denom = 2 * (4800 + 0.5 * 280 + math.pi * 0.25) + (math.pi * 2500 + 0.5 * 2 * math.pi * 50
                                                        + math.pi * 0.25)
    assert b["ub_gap"] == math.floor(6001 * 1501 / denom) == 503


def test_parse_kv():
    assert bench.parse_kv("nest: n=12 ub=21 ub_gap=20 util=0.78 time=58.2") == {
        "n": "12", "ub": "21", "ub_gap": "20", "util": "0.78", "time": "58.2"}
    assert bench.parse_kv("") == {}


def _example():
    inp = json.loads((FIX / "example_input.json").read_text())
    out = json.loads((FIX / "example_output_n2.json").read_text())
    return inp, out


def test_viz_svg_example(tmp_path):
    dst = tmp_path / "layout.svg"
    assert viz.main([str(FIX / "example_input.json"), str(FIX / "example_output_n2.json"),
                     "-o", str(dst), "--labels"]) == 0
    root = ET.fromstring(dst.read_text(encoding="utf-8"))
    ns = "{http://www.w3.org/2000/svg}"
    pieces = [e for e in root.iter() if "piece" in (e.get("class") or "").split()]
    assert len(pieces) == 6
    assert sum(e.tag == ns + "circle" for e in pieces) == 2
    assert sum(e.tag == ns + "polygon" for e in pieces) == 4
    assert not any("bad" in (e.get("class") or "") for e in pieces)
    text = dst.read_text(encoding="utf-8")
    assert "n=2" in text and "valid=True" in text


def test_viz_invalid_marks_red(tmp_path):
    inp, out = _example()
    out["placements"][3]["vertices"] = [[x - 300, y] for x, y in out["placements"][3]["vertices"]]
    svg = viz.render_svg(inp, out)
    root = ET.fromstring(svg)
    bad = [e for e in root.iter() if "bad" in (e.get("class") or "").split()]
    assert bad and all(e.get("stroke") == viz.BAD for e in bad)
    assert "valid=False" in svg


def test_viz_html(tmp_path):
    dst = tmp_path / "layout.html"
    viz.main([str(FIX / "example_input.json"), str(FIX / "example_output_n2.json"),
              "-o", str(dst), "--html"])
    text = dst.read_text(encoding="utf-8")
    assert text.startswith("<!DOCTYPE html>") and "<svg" in text and "ub_gap" in text


@pytest.fixture
def fake_setup(tmp_path):
    fake = tmp_path / "fake_solver.py"
    fake.write_text(FAKE)
    data = tmp_path / "data"
    data.mkdir()
    inp = (FIX / "example_input.json").read_text()
    for name in ("a_good", "b_good", "c_bad"):
        (data / f"{name}.json").write_text(inp)
    return tmp_path, fake, data


def _read_csv(run_dir: Path):
    with open(run_dir / "results.csv", newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def _run_dirs(runs: Path):
    return sorted(p for p in runs.iterdir() if p.is_dir())


def test_bench_fake_solver(fake_setup, capsys):
    tmp, fake, data = fake_setup
    runs = tmp / "runs"
    files = [str(data / f) for f in ("a_good.json", "b_good.json", "c_bad.json")]
    rc = bench.main(["--files", *files, "--solver", str(fake), "--runs-dir", str(runs),
                     "--label", "t1", "--jobs", "2", "--", "--src", str(FIX / "example_output_n2.json")])
    assert rc == 1  # c_bad is invalid
    (run,) = _run_dirs(runs)
    assert run.name.endswith("_t1")
    rows = {r["file"]: r for r in _read_csv(run)}
    cols = set(next(iter(rows.values())))
    assert set(bench.BASE_COLUMNS) <= cols
    assert {"solver_n", "solver_ub", "solver_util", "solver_time"} <= cols
    g = rows["a_good.json"]
    assert g["n"] == "2" and g["valid"] == "True" and g["timeout"] == "False"
    assert g["ub"] == "515" and g["ub_gap"] == "503"
    assert float(g["n_over_ub_gap"]) == pytest.approx(2 / 503, abs=1e-6)
    assert float(g["WA"]) == pytest.approx(9e6 - 2 * (9600 + math.pi * 2500))
    b = rows["c_bad.json"]
    assert b["valid"] == "False" and b["n"] == "0" and float(b["WA"]) == 9e6
    assert (run / "out" / "a_good.json").exists()
    out = capsys.readouterr().out
    assert "66.7%" in out and "timeouts" in out


def test_bench_timeout(fake_setup):
    tmp, fake, data = fake_setup
    (data / "d_slow.json").write_text((FIX / "example_input.json").read_text())
    runs = tmp / "runs"
    rc = bench.main(["--files", str(data / "d_slow.json"), "--solver", str(fake),
                     "--runs-dir", str(runs), "--timeout", "1.5",
                     "--", "--src", str(FIX / "example_output_n2.json")])
    assert rc == 1
    (row,) = _read_csv(_run_dirs(runs)[0])
    assert row["timeout"] == "True" and row["valid"] == "False" and row["n"] == "0"
    assert float(row["WA"]) == 9e6
    assert float(row["time_s"]) < 10


def test_bench_compare(fake_setup, capsys):
    tmp, fake, data = fake_setup
    runs = tmp / "runs"
    prev = tmp / "prev.csv"
    # earlier run: a_good had 1 set (gain now), b_good 2 (same), c_bad 1 (lost now)
    prev.write_text("file,n\na_good.json,1\nb_good.json,2\nc_bad.json,1\n")
    files = [str(data / f) for f in ("a_good.json", "b_good.json", "c_bad.json")]
    bench.main(["--files", *files, "--solver", str(fake), "--runs-dir", str(runs),
                "--compare", str(prev), "--", "--src", str(FIX / "example_output_n2.json")])
    out = capsys.readouterr().out
    assert "gained 1, lost 1, same 1" in out
    # old CSV without WA / A_set: WA recomputed as L*W - n*A_set from this run's rows
    a_set = 9600 + math.pi * 2500
    assert "better 1, worse 1, same 1" in out
    assert f"WORSE c_bad.json: n 1 -> 0, dWA {a_set:+.1f}" in out
    assert f"BEST  a_good.json: n 1 -> 2, dWA {-a_set:+.1f}" in out
    rows = [dict(r, n=int(r["n"])) for r in _read_csv(_run_dirs(runs)[0])]
    c = bench.compare(rows, str(prev))
    assert [g[0] for g in c["gained"]] == ["a_good.json"]
    assert [x[0] for x in c["lost"]] == ["c_bad.json"]
    assert c["WA_delta"] == pytest.approx(0.0, abs=1e-6)  # +1 set and -1 set of the same size
    assert c["WA_before"] == pytest.approx(3 * 9e6 - 4 * a_set)
    assert not c["WA_missing"]


def test_bench_compare_wa_column(fake_setup):
    """A previous CSV with a WA column: per-file WA deltas, tie tolerance, ranking."""
    tmp, fake, data = fake_setup
    runs = tmp / "runs"
    files = [str(data / f) for f in ("a_good.json", "b_good.json", "c_bad.json")]
    bench.main(["--files", *files, "--solver", str(fake), "--runs-dir", str(runs),
                "--", "--src", str(FIX / "example_output_n2.json")])
    rows = _read_csv(_run_dirs(runs)[0])
    wa = {r["file"]: float(r["WA"]) for r in rows}
    assert rows[0]["sheet_area"] and float(rows[0]["sheet_area"]) == 9e6
    prev = tmp / "prev.csv"
    # a_good: was 500 worse (now better); b_good: within 0.005 (tie); c_bad: was 100 better (now worse)
    prev.write_text("file,n,valid,WA\n"
                    f"a_good.json,2,True,{wa['a_good.json'] + 500}\n"
                    f"b_good.json,2,True,{wa['b_good.json'] - 0.005}\n"
                    f"c_bad.json,0,True,{wa['c_bad.json'] - 100}\n")
    c = bench.compare(rows, str(prev))
    assert [x[0] for x in c["WA_better"]] == ["a_good.json"]
    assert [x[0] for x in c["WA_same"]] == ["b_good.json"]
    assert [(x[0], x[3]) for x in c["WA_worse"]] == [("c_bad.json", pytest.approx(100))]
    assert c["WA_delta"] == pytest.approx(-500 + 0.005 + 100)
    assert len(c["same"]) == 3 and c["delta_total"] == 0
    text = bench.format_compare(c, str(prev))
    assert "better 1, worse 1, same 1" in text and "WORSE c_bad.json: n 0 -> 0, dWA +100.0" in text


def test_row_wa_recompute():
    """Invalid row -> WA = L*W; valid old row without WA -> L*W - n*A_set."""
    ref = {"sheet_area": "9000000.0", "A_set": "1000"}
    assert bench._row_wa({"n": "3", "valid": "False"}, ref) == 9e6
    assert bench._row_wa({"n": "3"}, ref) == 9e6 - 3000
    assert bench._row_wa({"n": "3", "WA": "123.5"}) == 123.5
    assert bench._row_wa({"n": "3"}) is None


def test_summary_wa_headline():
    rows = [{"file": "x", "n": 1, "valid": True, "WA": 4e6, "utilization": 0.5, "time_s": 1.0,
             "timeout": False, "n_over_ub_gap": 0.5, "sheet_area": 9e6},
            {"file": "y", "n": 0, "valid": False, "WA": 9e6, "utilization": 0.0, "time_s": 2.0,
             "timeout": True, "n_over_ub_gap": 0.0, "sheet_area": 9e6}]
    s = bench.summarize(rows)
    assert s["total_WA"] == 13e6 and s["WA_pct"] == pytest.approx(100 * 13 / 18)
    head = bench.format_summary(s).splitlines()[0]
    assert head.lstrip().startswith("total WA") and "WA/sheet" in head


def test_select_sample_deterministic(tmp_path):
    for k in range(10):
        (tmp_path / f"set_{k:06d}.json").write_text("{}")

    class A:
        files = None
        all = False
        range = None
        sample = 4
        sample_seed = 0
        data = str(tmp_path)
    s1 = bench.select_files(A)
    assert s1 == bench.select_files(A) and len(s1) == 4
    A.sample, A.range = None, (2, 4)
    assert [Path(p).name for p in bench.select_files(A)] == [
        "set_000002.json", "set_000003.json", "set_000004.json"]
