# CLAUDE.md

Stack: C++17 core solver (CMake, MinGW g++ from CLion) + Python 3.11 tooling (shapely, numpy).

## Commands
- Build: `powershell -File scripts/build.ps1` → `build/nest.exe`
- Solve: `build/nest.exe <input.json> <output.json> [--time S] [--seed K] [--threads T]`
- Check: `python tools/checker.py <input.json> <output.json>`
- Tests: `python -m pytest tools/tests` and `build/nest_tests.exe`
- Bench: `python tools/bench.py --sample 50`

## Rules
- Every output must pass `tools/checker.py`; an invalid layout scores n = 0, so prefer fewer sets over any risk.
- Gap is enforced by inflating shapes by 0.5 mm + safety margin; the inflated shape must contain the true offset (circumscribed arcs, never inscribed).
- Output vertices are computed as T + Rot(θ)·P from the original input vertices, printed with ≥ 12 decimals.
- No network access and no per-file tuning at solve time (contest rule).
- Third-party code goes in `solver/third_party/` and is listed in `THIRD_PARTY.md`.
- Log AI-tool usage in `docs/AI_USAGE.md` (contest requires declaring it).
- When adding or moving files, update `filemap.md`.

## Docs
- `docs/SPEC.md` problem and architecture · `docs/PLAN.md` tasks and status · `docs/ALGO.md` chosen algorithm · `filemap.md` file index
