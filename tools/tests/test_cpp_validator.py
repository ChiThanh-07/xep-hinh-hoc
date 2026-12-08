"""The C++ validator (`nest --validate`, docs/ALGO.md §6/§9 task 4) against tools/checker.py.

DoD: on >= 200 generated layouts both agree on validity (and on n when valid), except that
layouts whose smallest gap lies in [1 - 1e-6, 1.0001) must be rejected by ours and accepted by
the checker. Layouts placed outside the sheet by less than the checker's 1e-6 tolerance are the
analogous bounds case (ours allows 1e-9).
"""
from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))
import layout_gen  # noqa: E402

NEST = ROOT / "build" / ("nest.exe" if sys.platform == "win32" else "nest")
FIX = HERE / "fixtures"

pytestmark = pytest.mark.skipif(not NEST.exists(), reason="build/nest not built (run scripts/build.ps1)")


def run_validate(inp: Path, out: Path):
    r = subprocess.run([str(NEST), "--validate", str(inp), str(out)], capture_output=True, text=True)
    return r.returncode, (json.loads(r.stdout) if r.stdout.strip() else None), r.stderr


def test_fixtures():
    code, rep, _ = run_validate(FIX / "example_input.json", FIX / "example_output_n1.json")
    assert code == 0 and rep["valid"] and rep["n"] == 1
    code, rep, _ = run_validate(FIX / "example_input.json", FIX / "example_output_n2.json")
    assert code == 0 and rep["valid"] and rep["n"] == 2


def test_unreadable_input_exits_2(tmp_path):
    code, _, err = run_validate(tmp_path / "missing.json", FIX / "example_output_n1.json")
    assert code == 2 and "error" in err


def test_agreement_with_checker(tmp_path):
    cases = layout_gen.generate_cases(seed=0)
    assert len(cases) >= 200
    counts, details = layout_gen.compare(NEST, cases, tmp_path)
    print("\nC++ validator vs checker.py:", json.dumps({"cases": len(cases), **counts}))
    bad = [d for d in details if d["class"] == "disagree"]
    assert not bad, json.dumps(bad[:5], default=str, indent=1)
    assert counts["ours_stricter_gap"] > 0          # the [1 - 1e-6, 1.0001) band is exercised
    # every layout whose gap is in the band is rejected by ours
    for d in details:
        if layout_gen.CHECK_GAP - layout_gen.EPS <= d["min_dist"] < layout_gen.OURS_GAP:
            assert not d["ours"], d["name"]
