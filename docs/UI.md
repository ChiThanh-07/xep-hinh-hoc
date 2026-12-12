# Test bench UI (local web app)

Run the solver over many uploaded input files, watch the whole pipeline live, inspect every
layout. Local only, Python stdlib server + static HTML/CSS/JS, no build step, no new deps.

```
python tools/ui/server.py [--port 8765] [--host 127.0.0.1] [--solver build/nest.exe] [--runs-dir runs/ui] [--open]
```

## 1. Files

- `tools/ui/server.py` — HTTP server, job store, runner (stdlib only + `tools/checker.py`, `tools/bench.py:bounds`)
- `tools/ui/static/index.html`, `app.css`, `app.js` — the page (vanilla, no framework, no CDN)
- `tools/ui/static/fonts/` — optional local Geist woff2 files (`Geist-Variable.woff2`, `GeistMono-Variable.woff2`); the CSS must work without them
- `tools/tests/test_ui_server.py` — pytest with a fake solver

## 2. Runner

- One job = one upload batch. Job dir `runs/ui/<YYYYmmdd-HHMMSS>-<label>/` with `in/`, `out/`, `logs/`, `job.json`, `results.csv`.
- Params: `time` (s per file, 1–120, solver `--time`), `jobs` (files in parallel, 1–cpu), `threads` (solver `--threads`, 1–cpu). Defaults: time 15, threads 4, jobs max(1, cpu // 4).
- Files run in name order. Each runs `nest.exe <in> <out> --time T --threads K` with a hard kill at `T + 15 s`; stderr is read **line by line while it runs** (not `communicate`), written to `logs/<stem>.log` and parsed live (below).
- After exit, the output is checked with `checker.check(inp, out, max_errors=50)`; bounds from `bench.bounds`. Missing/unreadable output, nonzero exit with no output, or timeout → status `error` with a short reason; checker-invalid → status `invalid`.
- Cancel: no new files start; running solver processes are killed; their files become `cancelled`.
- `job.json` is rewritten (atomically: tmp + replace) after every finished file and on state changes, so a restarted server lists old jobs. Jobs found `running` at startup become `interrupted`.
- Bind to 127.0.0.1 by default. Sanitize upload names to `[A-Za-z0-9._-]`, `.json` only, de-duplicate (`name-2.json`). Reject a request body > 64 MB with 413.

### Live parse of solver stderr (best effort; unknown lines are ignored)

| Line | Meaning → worker fields |
|---|---|
| `nest: types=9 pieces_per_set=22 set_area=… ub=23 ub_gap=23 threads=4 seed=1` | `phase="setup"`, `ub_gap` |
| `nest: phase1 0.934 s, variants ran=16 …, n per variant: 18 18 17 …; …` | `phase="phase1-done"`, `n0 = n = max(list)` |
| `nest: phase2 N=20 len=6302.5 (worker 2) t=1.811` | `phase="phase2"`, `trying = 20`, `strip_len = 6302.5` (target L) |
| `nest: phase2 N=19 by worker 0 (policy 0, strip) at t=1.275 s` | `n = 19`, event `gain` |
| `n=19 ub=23 ub_gap=23 util=0.8017 n0=18 … time=6.803 …` (last line) | final summary; keep the `key=value` dict as `solver` |
| `nest: watchdog: …` / `nest: error: …` / `nest: … failed …` | event `warn` with the text |

Before the first line arrives, `phase="phase1"`.

## 3. API (JSON unless noted)

- `GET /` and `GET /static/<path>` — the page.
- `GET /api/config` → `{"cpu": 16, "solver": "build/nest.exe", "solver_found": true, "defaults": {"time": 15, "jobs": 4, "threads": 4}, "limits": {"time": [1, 120]}}`
- `POST /api/jobs` body `{"time": 15, "jobs": 4, "threads": 4, "label": "train"}` → `{"id": "20261212-104201-train"}` (state `uploading`).
- `POST /api/jobs/<id>/files` body `{"files": [{"name": "set_000000.json", "content": "<file text>"}]}` → `{"accepted": ["set_000000.json"], "rejected": [{"name": "x.json", "reason": "missing \"pieces\""}]}`. Accepts only while `uploading`. Validation: parses as JSON, has numeric `L`, `W` and a non-empty `pieces` list. The page sends batches of 50 files.
- `POST /api/jobs/<id>/start` → `{"ok": true}` (needs ≥ 1 file; `uploading` → `running`).
- `POST /api/jobs/<id>/cancel` → `{"ok": true}`.
- `GET /api/jobs` → `[{"id", "label", "state", "created", "total", "done", "valid", "n_total"}]`, newest first.
- `GET /api/jobs/<id>` → the job snapshot (polled every 1 s):

```json
{"id": "...", "label": "train", "state": "uploading|running|cancelling|done|cancelled|interrupted",
 "params": {"time": 15, "jobs": 4, "threads": 4},
 "created": 1765530121.2, "started": 1765530125.0, "finished": null, "now": 1765530200.0,
 "pipeline": {"uploaded": 1000, "rejected": 2, "queued": 684, "solving": 4, "checking": 1,
              "valid": 310, "invalid": 1, "error": 0, "cancelled": 0},
 "summary": {"files_done": 311, "valid": 310, "n_total": 5731, "n_mean": 18.37,
             "util_mean": 0.792, "n_over_ub_gap_mean": 0.826, "time_mean": 15.1, "eta_s": 2580},
 "workers": [{"slot": 1, "file": "set_000312.json", "pid": 8812, "phase": "phase2",
              "n0": 17, "n": 18, "trying": 19, "strip_len": 6102.4, "elapsed": 9.1, "limit": 15}],
 "rows": [{"file": "set_000000.json", "status": "queued|solving|checking|valid|invalid|error|cancelled",
           "n": 21, "n0": 20, "ub_gap": 25, "n_over_ub_gap": 0.84, "utilization": 0.801,
           "WA": 1789000.5, "time_s": 15.0, "first_error": ""}],
 "events": [{"t": 1765530138.2, "level": "info|gain|warn|error", "file": "set_000311.json",
             "text": "done · n=19 · valid · 15.0 s"}],
 "rejected": [{"name": "x.json", "reason": "missing \"pieces\""}]}
```

  `workers` has one entry per slot (`file: null` when idle). `events` holds the last 200, newest first.
  `summary` averages are over valid files; `eta_s` from the mean wall time per finished file and the slot count.
- `GET /api/jobs/<id>/files/<name>` → `{"input": {...}, "output": {...}|null, "check": {"valid", "n", "WA", "utilization", "errors"}, "bad": [placement indices named in errors], "used_length": max x over all output vertices (and circle centre+r)}`. Check runs here with `max_errors=None`.
- `GET /api/jobs/<id>/files/<name>/log` → `text/plain` solver stderr.
- `GET /api/jobs/<id>/download` → `application/zip` of `out/*.json` + `results.csv`.
- Errors: `{"error": "<what happened>. <what to do>."}` with 400/404/409/413.

## 4. Page design (Geist, `design/DESIGN.md`)

Copy is **English**, following Geist voice: Title Case for labels, buttons, titles, tabs; sentence case for helper text; verb + noun buttons; in-progress with `…`. Solver stages are named `Phase 1` / `Phase 2`.

Tokens: all colours, radii, shadows, spacing and type from `design/DESIGN.md`, declared once as CSS custom properties in `app.css` (`--gray-1000`, `--blue-700`, …); no other hex in CSS/JS except the set palette array, which must reference those same values. Fonts: `"Geist", "Segoe UI", system-ui, sans-serif` and `"Geist Mono", "Cascadia Mono", Consolas, ui-monospace, monospace`, with `@font-face` pointing at `static/fonts/` (`font-display: swap`). All numbers in Geist Mono with `font-variant-numeric: tabular-nums`. Two weights only (400, 500). Radius 6 px for controls/cards, 12 px for the dialog. Focus ring `0 0 0 2px #fff, 0 0 0 4px var(--blue-700)` on every interactive element at `:focus-visible`. Page `--background-100`; cards 1 px `--gray-alpha-400` border, 24 px padding; 8/16/32 px rhythm; container max 1400 px, works down to 400 px wide. Motion: none except 150 ms on progress width; honour `prefers-reduced-motion`.

**High contrast (user request).** Stay inside the Geist tokens but pick the strongest steps:
- **Text:** primary `--gray-1000`. Secondary `--gray-900` at minimum; `--gray-700` only for disabled states and line numbers. Never put text on a tint lighter than its own scale's `900` step.
- **Borders:** solid `--gray-500` (cards, inputs, table rows, pipeline boxes); `--gray-1000` for the sheet outline and the selected tab underline (2 px). No hairline `gray-alpha-400` borders.
- **Surfaces:** page `--background-100`. Stat tiles and worker cards use `--gray-100` plus a `--gray-500` border.
- **Table:** header row `--gray-100` with `--gray-1000` 500-weight text, a `--gray-500` line under every row, hover `--gray-200`, selected row `--blue-100` with a 2 px `--blue-700` left bar.
- **Layout sheet:**
  - Set fills use the `500` and `600` steps (not 400).
  - Piece outline is `--gray-1000` at 0.75 px, non-scaling.
  - Faded pieces drop to 20 % on hover.
  - Ticks and labels are `--gray-1000`.
- **Status text:** `green-900`, `red-900`, `blue-900`, `amber-900` (all ≥ 4.5:1 on white). Icons in the matching `700` step.
- **Focus ring:** as specified, never removed.

Top to bottom:

1. **Header** (64 px, bottom border): "Fabric Nesting" + secondary text "Test Bench"; right: solver status (`✓ Solver Ready` in green-900 text, or `✕ Solver Missing` in red-900 with helper "Build it with scripts/build.ps1, then reload."), and a `Previous Runs` select listing `GET /api/jobs` (choosing one loads that job).
2. **Upload card** (shown when no job is loaded, or after `New Run`): drop zone (dashed `--gray-alpha-500` border, 160 px, icon + "Drop .json files or a folder here"), buttons `Choose Files` and `Choose Folder` (`webkitdirectory`), summary "1,000 files · 12.4 MB" + `Clear Files` tertiary. Drag-over state: `--blue-100` fill, `--blue-700` border. Settings row: segmented control `Time per File` 5 s / 15 s / 30 s / 58 s (default 15 s); number inputs `Parallel Files` and `Threads per File` (defaults from config); helper "About 63 min for 1,000 files" = ceil(N / jobs) × (time + 1 s). Primary button `Run Solver` (only primary button on the page). Upload shows "Uploading… 350 / 1,000" and lists rejected files with reasons (red-900 text + ✕).
3. **Progress**: label "Solving… 312 / 1,000 files · about 43 min left" (or "Done · 1,000 files in 23 min" / "Cancelled" / "Interrupted"), 8 px bar (`--gray-1000` on `--gray-100`, pill radius), secondary `Stop Run` while running, secondary `New Run` otherwise.
4. **Stat tiles** (grid, 6 columns → 2 on mobile): Valid ("310 / 311", red-900 text + "1 invalid" when any), Total Sets, Mean Sets, Mean Fabric Use (%), Sets / Upper Bound, Mean Time. Label `label-12` gray-900, value `heading-24`-size mono.
5. **System panel** (title "System"):
   - Pipeline strip: Uploaded → Queue → Solver → Checker → Done, each a bordered box with count; Done shows `✓ valid` (green-900) and `✕ invalid+error` (red-900); the Solver box uses `--blue-700` border while anything runs. Arrows between boxes; wraps on mobile.
   - Worker grid (one card per slot, `--background-200` is not allowed as fill → use `--gray-100`): "Worker 1", pid (mono, gray-900), file name (mono), stage text "Phase 1 · trying 16 variants…" / "Phase 2 · n0 17 → n 18 · trying 19 (strip 6,102 mm)", a 4 px time bar elapsed/limit, "9.1 / 15 s". Idle card: "Idle". Click a busy card → opens the layout dialog for that file only after it finishes; while running, opens the log dialog.
   - Event log: last 200 events, mono 12 px, time `HH:MM:SS` in gray-900, `error`/`invalid` in red-900 with ✕, `gain` with ↑, `warn` amber-900 with !; max-height 240 px with its own scroll. Click a row with a file → that file's log dialog.
6. **Results**: tabs `All (1,000)`, `Invalid (1)`, `Running (4)`; search input (placeholder `set_0002`); secondary `Download Results` (zip). Table, sticky header, own scroll (max-height 70vh): File · Sets (n) · Phase 1 (n0) · Upper Bound · n / Bound · Fabric Use · WA (m²) · Time · Status. Click a header to sort (asc/desc, indicator ▲▼). Numbers right-aligned, mono. Status = icon + text: `Queued` gray-900, `Solving…` blue-900, `Checking…` blue-900, `✓ Valid` green-900, `✕ Invalid` red-900, `✕ Error` red-900, `Cancelled` gray-900. Row hover `--gray-alpha-100`; Enter/click opens the layout dialog. Update rows in place on each poll (keep scroll and sort; do not rebuild 1,000 rows every second).
7. **Layout dialog — three panes.** On ≥ 1200 px wide the body is three columns: **Input** JSON (left, 320 px), **Layout** sheet SVG (centre, flex), **Output** JSON (right, 380 px); below 1200 px the sheet sits on top and Input / Output become two tabs under it. Each JSON pane: title (`Input` / `Output`, with "9 piece types · 22 pieces per set" / "418 placements · 19 sets" in gray-900), buttons `Copy JSON` and `Download JSON`, own scroll, pretty-printed in Geist Mono 12 px with line numbers in gray-700 and token colours from the Geist scale (keys gray-1000, strings green-900, numbers blue-900, punctuation gray-900). Layout to keep it readable: one object per piece / placement; `vertices` arrays stay on one wrapped line (`[[0, 0], [60, 0], …]`), numbers printed as given. Output pretty-printing for 1,000+ placements must not freeze the page: render placement blocks in chunks (e.g. 200 at a time on scroll / idle callback). Linking: hovering a piece on the sheet highlights (gray-alpha-200 fill + left 2 px blue-700 bar) its placement block in Output and its piece type in Input, scrolling them into view only when the hover lasts > 300 ms; hovering or clicking a placement block in Output highlights that piece (and its set) on the sheet; clicking a piece type in Input highlights all its copies. Bad placements' blocks get a red-700 bar and "✕" marker.
   Shared dialog shell (modal, 12 px radius, modal shadow, 96 vw × 92 vh, Esc closes, focus trapped and restored): title = file name; meta line mono "n 19 · Phase 1 18 · Fabric Use 80.2% · Used Length 5,812 mm · ✓ Valid"; buttons `Previous File` / `Next File` (also ← →, in current table order), `Fit to View`, `View Log`, close (×, aria-label "Close Dialog"). Body: SVG of the sheet, y up (flip), sheet stroke `--gray-1000` with `vector-effect: non-scaling-stroke`, sheet fill `--gray-100`; pieces filled by set from 12 colours = the 400 and 600 steps of blue, amber, green, teal, purple, pink (no red), outline `--gray-alpha-700` 0.5 px non-scaling; circles as `<circle>`. Dashed vertical line at used length with mono label. Ticks every 1,000 mm along x and 500 mm along y, mono 11 px. Wheel = zoom about the cursor, drag = pan, double-click = fit. Hover a piece → its set stays, others fade to 35 % opacity; tooltip "Set 7 · piece3". Pieces listed in `bad` get `--red-700` 2 px stroke; below the SVG, if invalid: red-900 "✕ Invalid layout — N errors" and the error list (mono). Render 1,000+ polygons without jank (one `<path>` per piece, built once per file).
8. **Log dialog**: same shell, `<pre>` mono 12 px with the log text, `Copy Log` button; refreshes every 1 s while the file is still solving.
9. **Empty / error states**: no job → upload card only; server unreachable → banner (red-100 fill, red-900 text) "Lost connection to the server. Check that tools/ui/server.py is running, then reload."

Untrusted text (file names, logs, errors) is always set with `textContent`, never `innerHTML`.
