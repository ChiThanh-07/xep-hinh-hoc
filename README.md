# Fabric nesting solver — IT Hackathon 2026 (qualifier)

Places as many complete sets of polygon/circle pieces as possible on a 6000 × 1500 mm sheet,
with free rotation, no flipping and a 1 mm gap between every pair of pieces.
C++17 core solver plus Python tooling (checker, benchmark, visualisation).

Results on the 1000 training files: 100 % valid, mean n = 18.37 sets, mean n/ub_gap = 0.826,
≤ 58 s per file — see [docs/results.md](docs/results.md).

## Build

Requirements: CMake ≥ 3.16, a C++17 compiler (tested with MinGW g++ 15.2 + Ninja on Windows 11).

```powershell
powershell -File scripts/build.ps1          # uses the MinGW/CMake/Ninja bundled with CLion (path set in the script)
```

Any other toolchain:

```sh
cmake -S . -B build/cmake -DCMAKE_BUILD_TYPE=Release
cmake --build build/cmake
```

Output: `build/nest.exe`, `build/nest_tests.exe`. With MinGW, keep `libwinpthread-1.dll` next to `nest.exe` (the build copies it).

## Run

```sh
build/nest.exe <input.json> <output.json> [--time S] [--seed K] [--threads T]
```

- `--time` (default 100 s): wall-clock budget; the output file always holds the last validated layout.
- `--threads` (default: hardware threads, max 16); `--threads 1 --iters N --seed K` gives byte-identical output.
- `--phase1-only`: constructive placement only (a few seconds).
- `build/nest.exe --validate <input.json> <layout.json>`: run the internal validator.

## Check, test, benchmark (Python 3.11)

```sh
pip install -r tools/requirements.txt
python tools/checker.py <input.json> <output.json>        # contest rules: valid?, n, WA
python -m pytest tools/tests                               # Python tests
build/nest_tests.exe                                       # C++ tests
python tools/bench.py --sample 50                          # many files in parallel, CSV in runs/
python tools/viz.py <input.json> <output.json> -o out.svg  # draw a layout
```

The training data goes in `data/raw/train/` (not in the repo).

## Test bench UI

```sh
python tools/ui/server.py --open      # http://127.0.0.1:8765
```

Each team member runs it on their own machine (the solver uses most CPU cores, so runs on one
shared machine slow each other down and distort the timings):

1. Clone the repo and put the training files in `data/raw/train/`.
2. Build the solver (see Build above) and `pip install -r tools/requirements.txt`.
3. `python tools/ui/server.py --open`.

The server listens on 127.0.0.1 only. `--host 0.0.0.0` also lets other machines on the same network
in (it prints their URLs); it has no login, so anyone who reaches it can upload files and run the
solver on your machine. Use it on a trusted home or team network only, never on public Wi-Fi.

Drop input files (or a whole folder), pick the time per file and how many run in parallel, then
watch the pipeline, each solver process (Phase 1 / Phase 2, n0 → n) and the event log live. Every
output is checked with `tools/checker.py`; open a row to see the layout next to its input and output
JSON. Runs are stored in `runs/ui/`. Spec: `docs/UI.md`; design tokens: `design/DESIGN.md`.

## Documentation

- [docs/SPEC.md](docs/SPEC.md) — problem and architecture (Vietnamese)
- [docs/ALGO.md](docs/ALGO.md) — algorithm: safe offset for the gap, NFP bottom-left-fill portfolio, strip-shrink + guided local search
- [docs/results.md](docs/results.md) — benchmark on 1000 files
- [docs/REFERENCES.md](docs/REFERENCES.md) — papers and software the solver builds on, with DOI links
- [docs/UI.md](docs/UI.md) — test bench UI: runner, API, page design
- [filemap.md](filemap.md) — file index

## Third-party code and AI use

- Clipper2 (Boost Software License) and nlohmann/json (MIT), vendored in `solver/third_party/` — see [THIRD_PARTY.md](THIRD_PARTY.md). The placement algorithm is our own; no nesting engine is used.
- AI coding assistants were used and are declared in [docs/AI_USAGE.md](docs/AI_USAGE.md).
