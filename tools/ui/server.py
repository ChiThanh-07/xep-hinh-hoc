"""Local test bench: upload input files, run the solver on them, watch it live (docs/UI.md).

Usage:
    python tools/ui/server.py [--port 8765] [--host 127.0.0.1] [--solver build/nest.exe]
                              [--runs-dir runs/ui] [--open] [--grace 15]

Python stdlib only (plus tools/checker.py and tools/bench.py). Serves tools/ui/static/ and a JSON
API under /api/. One job = one upload batch, kept in runs/ui/<YYYYmmdd-HHMMSS>-<label>/ with
in/, out/, logs/, job.json and results.csv. Each file runs
`<solver> in/<f> out/<f> --time T --threads K` with a hard kill at T + grace (default 15 s);
the solver's stderr is read line by line while it runs, written to logs/<stem>.log and parsed
into the live worker view. Finished outputs are validated with tools/checker.check.

All job state sits behind one lock (App.lock). job.json is rewritten atomically after every
finished file and on state changes; jobs found `running` at startup become `interrupted`.
Ctrl+C (or any shutdown) kills every running solver process.
"""
from __future__ import annotations

import argparse
import atexit
import bisect
import collections
import csv
import datetime as _dt
import io
import json
import math
import os
import re
import socket
import subprocess
import sys
import threading
import time
import zipfile
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import unquote

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(ROOT, "tools"))
from checker import check  # noqa: E402
from bench import bounds, parse_kv  # noqa: E402

STATIC_DIR = os.path.join(HERE, "static")
DEFAULT_SOLVER = os.path.join(ROOT, "build", "nest.exe")
DEFAULT_RUNS = os.path.join(ROOT, "runs", "ui")

KILL_GRACE_S = 15.0             # hard kill at time + this
MAX_BODY = 64 * 1024 * 1024     # larger request bodies get 413
TIME_LIMITS = (1, 120)          # seconds per file
EVENTS_MAX = 200
CHECK_MAX_ERRORS = 50
CSV_COLUMNS = ["file", "status", "n", "n0", "ub_gap", "n_over_ub_gap", "utilization", "WA",
               "time_s", "first_error"]
STATUSES = ("queued", "solving", "checking", "valid", "invalid", "error", "cancelled")
FINISHED = ("valid", "invalid", "error")
RUNNING_STATES = ("running", "cancelling")

_NAME_BAD = re.compile(r"[^A-Za-z0-9._-]")
_WIN_RESERVED = {"CON", "PRN", "AUX", "NUL"} | {f"COM{i}" for i in range(1, 10)} | \
    {f"LPT{i}" for i in range(1, 10)}
_PLACEMENT = re.compile(r"placement #(\d+)")
_P1_COUNTS = re.compile(r"n per variant:\s*([-\d\s]+)")
_P2_TRY = re.compile(r"^nest: phase2 N=(\d+) len=([-+0-9.eE]+) \(worker")
_P2_GAIN = re.compile(r"^nest: phase2 N=(\d+) by worker")
_MIME = {".html": "text/html; charset=utf-8", ".css": "text/css; charset=utf-8",
         ".js": "text/javascript; charset=utf-8", ".json": "application/json",
         ".svg": "image/svg+xml", ".png": "image/png", ".ico": "image/x-icon",
         ".woff2": "font/woff2", ".woff": "font/woff", ".txt": "text/plain; charset=utf-8"}


# ---------------------------------------------------------------------------- pure helpers
def _is_num(v) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(float(v))


def _is_int(v) -> bool:
    return isinstance(v, int) and not isinstance(v, bool)


def sanitize_name(raw) -> tuple[str | None, str]:
    """(safe file name, "") or (None, reason). Keeps the last path component, maps every char
    outside [A-Za-z0-9._-] to '_', requires a .json extension."""
    if not isinstance(raw, str) or not raw:
        return None, "missing file name"
    base = re.split(r"[\\/]", raw)[-1]
    s = _NAME_BAD.sub("_", base).lstrip(".")
    if not s.lower().endswith(".json"):
        return None, "not a .json file"
    stem = s[:-5]
    if not stem:
        return None, "empty file name"
    if stem.split(".")[0].upper() in _WIN_RESERVED:
        stem = "_" + stem
    return stem[:115] + ".json", ""


def dedup_name(name: str, taken: set) -> str:
    """name, or name-2.json, name-3.json, ... (case-insensitive, as on Windows)."""
    if name.lower() not in taken:
        return name
    stem, k = name[:-5], 2
    while f"{stem}-{k}.json".lower() in taken:
        k += 1
    return f"{stem}-{k}.json"


def validate_input(text) -> tuple[dict | None, str]:
    if not isinstance(text, str):
        return None, "missing file content"
    try:
        inp = json.loads(text)
    except ValueError as e:
        return None, f"not valid JSON: {e}"
    if not isinstance(inp, dict):
        return None, "not a JSON object"
    for k in ("L", "W"):
        if k not in inp:
            return None, f'missing "{k}"'
        if not _is_num(inp[k]):
            return None, f'"{k}" is not a number'
    if "pieces" not in inp:
        return None, 'missing "pieces"'
    if not isinstance(inp["pieces"], list) or not inp["pieces"]:
        return None, '"pieces" must be a non-empty list'
    return inp, ""


def parse_line(line: str) -> dict | None:
    """Live meaning of one solver stderr line (docs/UI.md 2), or None for unknown lines."""
    s = line.strip()
    if not s:
        return None
    if s.startswith("nest: types="):
        kv = parse_kv(s)
        try:
            return {"phase": "setup", "ub_gap": int(kv["ub_gap"])}
        except (KeyError, ValueError):
            return {"phase": "setup"}
    if s.startswith("nest: phase1 "):
        m = _P1_COUNTS.search(s)
        if m:
            ns = [int(x) for x in m.group(1).split() if x.lstrip("-").isdigit()]
            if ns:
                return {"phase": "phase1-done", "n0": max(ns), "n": max(ns)}
        return None
    m = _P2_TRY.match(s)
    if m:
        return {"phase": "phase2", "trying": int(m.group(1)), "strip_len": float(m.group(2))}
    m = _P2_GAIN.match(s)
    if m:
        return {"phase": "phase2", "gain": int(m.group(1))}
    if s.startswith("n="):
        return {"solver": parse_kv(s)}
    if s.startswith("nest:") and ("watchdog:" in s or "error:" in s or "failed" in s
                                  or "VALIDATOR BUG" in s):
        return {"warn": s[:500]}
    return None


def used_length(inp: dict, out) -> float | None:
    """Max x over all output vertices (circles: centre x + r)."""
    try:
        radius = {p["id"]: float(p["radius"]) for p in inp.get("pieces", [])
                  if isinstance(p, dict) and "radius" in p}
        best = None
        for pl in out.get("placements", []):
            if "vertices" in pl:
                x = max(float(v[0]) for v in pl["vertices"])
            elif "center" in pl:
                x = float(pl["center"][0]) + radius.get(pl.get("piece_id"), 0.0)
            else:
                continue
            best = x if best is None else max(best, x)
        return best
    except (TypeError, ValueError, KeyError, IndexError, AttributeError):
        return None


def solver_cmd(solver: str) -> list[str]:
    if solver.lower().endswith(".py"):
        return [sys.executable, solver]
    return [solver]


def _fmt_num(v) -> str:
    return f"{v:g}" if isinstance(v, float) else str(v)


def rows_csv(rows: list[dict]) -> str:
    buf = io.StringIO()
    w = csv.writer(buf, lineterminator="\n")
    w.writerow(CSV_COLUMNS)
    for r in rows:
        w.writerow(["" if r.get(c) is None else r.get(c) for c in CSV_COLUMNS])
    return buf.getvalue()


def _write_atomic(path: str, text: str) -> None:
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8", newline="\n") as f:
        f.write(text)
    for attempt in range(20):  # Windows: a reader holding the file makes replace fail briefly
        try:
            os.replace(tmp, path)
            return
        except PermissionError:
            if attempt == 19:
                raise
            time.sleep(0.05)


def _kill(proc) -> None:
    try:
        proc.kill()
    except OSError:
        pass


class ApiError(Exception):
    def __init__(self, code: int, msg: str):
        super().__init__(msg)
        self.code = code
        self.msg = msg


# ---------------------------------------------------------------------------- job state
def _idle_slot(k: int) -> dict:
    return {"slot": k, "file": None, "pid": None, "phase": None, "n0": None, "n": None,
            "trying": None, "strip_len": None, "ub_gap": None, "limit": None, "solver": None,
            "_t0": None}


def _new_row(name: str, ub_gap) -> dict:
    return {"file": name, "status": "queued", "n": None, "n0": None, "ub_gap": ub_gap,
            "n_over_ub_gap": None, "utilization": None, "WA": None, "time_s": None,
            "first_error": ""}


class Job:
    def __init__(self, jid: str, label: str, jdir: str, params: dict, created: float):
        self.id, self.label, self.dir, self.params, self.created = jid, label, jdir, params, created
        self.state = "uploading"
        self.started = None
        self.finished = None
        self.rows: list[dict] = []          # sorted by file name
        self.index: dict[str, dict] = {}    # file -> row
        self.taken: set[str] = set()        # lower-case names (incl. reserved during upload)
        self.rejected: list[dict] = []
        self.events = collections.deque(maxlen=EVENTS_MAX)  # newest first
        self.solver_kv: dict[str, dict] = {}
        self.sheet: dict[str, float] = {}
        self.workers = [_idle_slot(k + 1) for k in range(params["jobs"])]
        self.procs: dict[int, subprocess.Popen] = {}
        self.cancel = False
        self.order: list[str] = []
        self.queue_pos = 0
        self.active_threads = 0
        self.ver = 0                        # bumped on every row change
        self.cache = None                   # (ver, rows copy, counts, summary base)
        self.save_lock = threading.Lock()

    def path(self, *parts) -> str:
        return os.path.join(self.dir, *parts)

    def add_row(self, row: dict) -> None:
        i = bisect.bisect_left([r["file"] for r in self.rows], row["file"])
        self.rows.insert(i, row)
        self.index[row["file"]] = row
        self.ver += 1

    def event(self, level: str, text: str, file: str | None = None) -> None:
        self.events.appendleft({"t": time.time(), "level": level, "file": file, "text": text})

    def to_json(self) -> dict:
        return {"id": self.id, "label": self.label, "state": self.state, "params": self.params,
                "created": self.created, "started": self.started, "finished": self.finished,
                "rows": [dict(r) for r in self.rows], "rejected": list(self.rejected),
                "events": list(self.events), "solver": dict(self.solver_kv)}

    def derived(self):
        """Cached (rows copy, counts, summary base); rebuilt only when rows changed."""
        if self.cache is None or self.cache[0] != self.ver:
            rows = [dict(r) for r in self.rows]
            counts = {s: 0 for s in STATUSES}
            for r in rows:
                counts[r["status"]] = counts.get(r["status"], 0) + 1
            valid = [r for r in rows if r["status"] == "valid"]
            done = [r for r in rows if r["status"] in FINISHED]

            def mean(key, rs):
                xs = [float(r[key]) for r in rs if r.get(key) is not None]
                return sum(xs) / len(xs) if xs else None

            summ = {"files_done": len(done), "valid": len(valid),
                    "n_total": sum(int(r["n"] or 0) for r in valid),
                    "n_mean": mean("n", valid), "util_mean": mean("utilization", valid),
                    "n_over_ub_gap_mean": mean("n_over_ub_gap", valid),
                    "time_mean": mean("time_s", valid), "_wall_mean": mean("time_s", done)}
            self.cache = (self.ver, rows, counts, summ)
        return self.cache[1], self.cache[2], self.cache[3]


# ---------------------------------------------------------------------------- app
class App:
    def __init__(self, runs_dir: str, solver: str, grace: float = KILL_GRACE_S,
                 max_body: int = MAX_BODY, cpu: int | None = None):
        self.runs_dir = os.path.abspath(runs_dir)
        self.solver = os.path.abspath(solver)
        self.grace = float(grace)
        self.max_body = int(max_body)
        self.cpu = cpu or os.cpu_count() or 1
        self.lock = threading.RLock()
        self.jobs: dict[str, Job] = {}
        self.procs: set = set()
        self.closing = False
        os.makedirs(self.runs_dir, exist_ok=True)
        self._load_jobs()

    # -------------------------------------------------------------- config / persistence
    def defaults(self) -> dict:
        return {"time": 15, "jobs": max(1, self.cpu // 4), "threads": min(4, self.cpu)}

    def solver_display(self) -> str:
        try:
            rel = os.path.relpath(self.solver, ROOT)
        except ValueError:
            return self.solver
        return self.solver if rel.startswith("..") else rel.replace(os.sep, "/")

    def config(self) -> dict:
        return {"cpu": self.cpu, "solver": self.solver_display(),
                "solver_found": os.path.isfile(self.solver), "defaults": self.defaults(),
                "limits": {"time": list(TIME_LIMITS), "jobs": [1, self.cpu],
                           "threads": [1, self.cpu]}}

    def _load_jobs(self) -> None:
        for name in sorted(os.listdir(self.runs_dir)):
            jdir = os.path.join(self.runs_dir, name)
            try:
                with open(os.path.join(jdir, "job.json"), "r", encoding="utf-8") as f:
                    d = json.load(f)
                p = d["params"]
                job = Job(name, str(d.get("label", "")), jdir,
                          {"time": p["time"], "jobs": int(p["jobs"]), "threads": int(p["threads"])},
                          float(d.get("created") or 0))
                job.state = d.get("state", "interrupted")
                job.started, job.finished = d.get("started"), d.get("finished")
                for r in d.get("rows", []):
                    row = _new_row(r["file"], r.get("ub_gap"))
                    row.update({k: r.get(k) for k in CSV_COLUMNS if k in r})
                    job.rows.append(row)
                    job.index[row["file"]] = row
                    job.taken.add(row["file"].lower())
                job.rows.sort(key=lambda r: r["file"])
                job.rejected = list(d.get("rejected", []))
                job.events.extend(d.get("events", [])[:EVENTS_MAX])
                job.solver_kv = dict(d.get("solver", {}))
            except (OSError, ValueError, KeyError, TypeError):
                continue
            if job.state in RUNNING_STATES:
                job.state = "interrupted"
                for r in job.rows:
                    if r["status"] in ("solving", "checking"):
                        r["status"] = "cancelled"
                job.event("warn", "interrupted · the server stopped while this run was solving")
                self.jobs[job.id] = job
                self._save(job)
            else:
                if job.state == "uploading":  # can still be started: restore sheet areas
                    for r in job.rows:
                        try:
                            with open(job.path("in", r["file"]), "r", encoding="utf-8") as f:
                                inp = json.load(f)
                            job.sheet[r["file"]] = float(inp["L"]) * float(inp["W"])
                        except (OSError, ValueError, KeyError, TypeError):
                            pass
                self.jobs[job.id] = job

    def _save(self, job: Job) -> None:
        with job.save_lock:
            with self.lock:
                data = job.to_json()
            _write_atomic(job.path("job.json"), json.dumps(data, separators=(",", ":")))
            _write_atomic(job.path("results.csv"), rows_csv(data["rows"]))

    # -------------------------------------------------------------- job lifecycle
    def get(self, jid: str) -> Job:
        with self.lock:
            job = self.jobs.get(jid)
        if job is None:
            raise ApiError(404, f"Job {jid!r} not found. Pick a job from GET /api/jobs.")
        return job

    def _param(self, body: dict, key: str, lo, hi, integer: bool):
        v = body.get(key, self.defaults()[key])
        ok = _is_int(v) if integer else _is_num(v)
        if not ok or not lo <= v <= hi:
            kind = "an integer" if integer else "a number"
            raise ApiError(400, f'"{key}" must be {kind} from {lo} to {hi}. Fix the value and retry.')
        if not integer and float(v).is_integer():
            v = int(v)
        return v

    def create_job(self, body: dict) -> dict:
        if not isinstance(body, dict):
            raise ApiError(400, "Body must be a JSON object. Send {\"time\", \"jobs\", \"threads\", \"label\"}.")
        params = {"time": self._param(body, "time", *TIME_LIMITS, integer=False),
                  "jobs": self._param(body, "jobs", 1, self.cpu, integer=True),
                  "threads": self._param(body, "threads", 1, self.cpu, integer=True)}
        label = re.sub(r"[^A-Za-z0-9._-]+", "-", str(body.get("label") or "")).strip("-.")[:40] or "run"
        with self.lock:
            base = f"{_dt.datetime.now().strftime('%Y%m%d-%H%M%S')}-{label}"
            jid, k = base, 2
            while jid in self.jobs or os.path.exists(os.path.join(self.runs_dir, jid)):
                jid, k = f"{base}-{k}", k + 1
            jdir = os.path.join(self.runs_dir, jid)
            for sub in ("in", "out", "logs"):
                os.makedirs(os.path.join(jdir, sub))
            job = Job(jid, label, jdir, params, time.time())
            job.event("info", f"created · time {_fmt_num(params['time'])} s · "
                              f"{params['jobs']} parallel · {params['threads']} threads")
            self.jobs[jid] = job
        self._save(job)
        return {"id": jid}

    def add_files(self, job: Job, body) -> dict:
        files = body.get("files") if isinstance(body, dict) else None
        if not isinstance(files, list):
            raise ApiError(400, 'Body must be {"files": [{"name", "content"}]}. Fix the request and retry.')
        checked = []  # (raw name, safe name or None, reason, inp, content)
        for it in files:
            raw = it.get("name") if isinstance(it, dict) else None
            content = it.get("content") if isinstance(it, dict) else None
            safe, reason = sanitize_name(raw)
            inp = None
            if safe:
                inp, reason = validate_input(content)
            checked.append((str(raw)[:200] if raw is not None else "", safe if inp else None,
                            reason, inp, content))
        accepted, rejected, todo = [], [], []
        with self.lock:
            if job.state != "uploading":
                raise ApiError(409, f"Job is {job.state}, not accepting files. Create a new job to upload more files.")
            for raw, safe, reason, inp, content in checked:
                if safe is None:
                    rejected.append({"name": raw, "reason": reason})
                    continue
                name = dedup_name(safe, job.taken)
                job.taken.add(name.lower())
                todo.append((name, inp, content))
        written = []
        for name, inp, content in todo:
            try:
                with open(job.path("in", name), "w", encoding="utf-8", newline="") as f:
                    f.write(content)
            except OSError as e:
                rejected.append({"name": name, "reason": f"cannot save: {e}"})
                continue
            try:
                ub_gap = bounds(inp)["ub_gap"]
            except (KeyError, TypeError, ValueError, IndexError, ZeroDivisionError):
                ub_gap = None
            written.append((name, ub_gap, float(inp["L"]) * float(inp["W"])))
        with self.lock:
            for name, ub_gap, sheet in written:
                if job.state != "uploading":
                    rejected.append({"name": name, "reason": "job stopped accepting files"})
                    continue
                job.add_row(_new_row(name, ub_gap))
                job.sheet[name] = sheet
                accepted.append(name)
            job.rejected.extend(rejected)
            for r in rejected:
                job.event("error", f"rejected · {r['reason']}", r["name"])
        self._save(job)
        return {"accepted": accepted, "rejected": rejected}

    def start(self, job: Job) -> dict:
        with self.lock:
            if job.state != "uploading":
                raise ApiError(409, f"Job is {job.state}, it can start only once. Create a new job to run again.")
            if not job.rows:
                raise ApiError(409, "No files uploaded. Upload at least one .json file, then start.")
            if not os.path.isfile(self.solver):
                raise ApiError(409, f"Solver not found at {self.solver_display()}. "
                                    "Build it with scripts/build.ps1, then retry.")
            job.state = "running"
            job.started = time.time()
            job.order = [r["file"] for r in job.rows if r["status"] == "queued"]
            job.queue_pos = 0
            n = min(job.params["jobs"], len(job.order))
            job.active_threads = n
            job.event("info", f"started · {len(job.order)} files")
            for k in range(n):
                threading.Thread(target=self._worker, args=(job, k), daemon=True,
                                 name=f"ui-{job.id}-w{k + 1}").start()
        self._save(job)
        return {"ok": True}

    def cancel(self, job: Job) -> dict:
        with self.lock:
            if job.state in ("done", "cancelled", "interrupted"):
                raise ApiError(409, f"Job is already {job.state}. Nothing to cancel.")
            procs = []
            if job.state in ("uploading", "running"):
                for r in job.rows:
                    if r["status"] == "queued":
                        r["status"] = "cancelled"
                        job.ver += 1
                if job.state == "uploading":
                    job.state = "cancelled"
                    job.finished = time.time()
                    job.event("info", "cancelled")
                else:
                    job.cancel = True
                    job.state = "cancelling"
                    job.event("info", "cancel requested · stopping running solvers")
                    procs = list(job.procs.values())
                    for p in procs:
                        p.ui_killed = True
        for p in procs:
            _kill(p)
        self._save(job)
        return {"ok": True}

    def shutdown(self) -> None:
        """Kill every running solver; running jobs become interrupted."""
        with self.lock:
            if self.closing:
                procs, jobs = list(self.procs), []
            else:
                self.closing = True
                jobs = [j for j in self.jobs.values() if j.state in RUNNING_STATES]
                for j in jobs:
                    j.cancel = True
                    j.state = "interrupted"
                    j.finished = time.time()
                    for r in j.rows:  # their solvers are killed below
                        if r["status"] in ("solving", "checking"):
                            r["status"] = "cancelled"
                            j.ver += 1
                    j.event("warn", "interrupted · the server was stopped")
                procs = list(self.procs)
            for p in procs:
                p.ui_killed = True
        for p in procs:
            _kill(p)
        for p in procs:
            try:
                p.wait(timeout=5)
            except (subprocess.TimeoutExpired, OSError):
                pass
        for j in jobs:
            try:
                self._save(j)
            except OSError:
                pass

    # -------------------------------------------------------------- runner
    def _worker(self, job: Job, k: int) -> None:
        try:
            while True:
                with self.lock:
                    if job.cancel or self.closing:
                        break
                    fname = None
                    while job.queue_pos < len(job.order):
                        f = job.order[job.queue_pos]
                        job.queue_pos += 1
                        if job.index[f]["status"] == "queued":
                            fname = f
                            break
                    if fname is None:
                        break
                    job.index[fname]["status"] = "solving"
                    job.ver += 1
                    slot = _idle_slot(k + 1)
                    slot.update(file=fname, phase="phase1", ub_gap=job.index[fname]["ub_gap"],
                                limit=job.params["time"], _t0=time.monotonic())
                    job.workers[k] = slot
                try:
                    self._run_file(job, k, fname)
                except Exception as e:  # keep the slot loop alive; the file becomes an error
                    self._finish(job, k, fname, "error", reason=f"runner failed: {e}")
        finally:
            with self.lock:
                job.active_threads -= 1
                last = job.active_threads <= 0
                if last:
                    if job.state == "cancelling":
                        job.state = "cancelled"
                    elif job.state == "running":
                        job.state = "done"
                    if job.state != "interrupted":
                        for r in job.rows:
                            if r["status"] == "queued":
                                r["status"] = "cancelled"
                                job.ver += 1
                    job.finished = job.finished or time.time()
                    _rows, counts, s = job.derived()
                    job.event("info", f"{job.state} · {s['files_done']} files · {s['valid']} valid · "
                                      f"n total {s['n_total']}")
            if last:
                try:
                    self._save(job)
                except OSError:
                    pass

    def _run_file(self, job: Job, k: int, fname: str) -> None:
        inp_path, out_path = job.path("in", fname), job.path("out", fname)
        log_path = job.path("logs", fname[:-5] + ".log")
        for p in (out_path, out_path + ".timeout", out_path + ".cancelled"):
            if os.path.exists(p):
                os.remove(p)
        T = job.params["time"]
        cmd = solver_cmd(self.solver) + [inp_path, out_path, "--time", _fmt_num(T),
                                         "--threads", str(job.params["threads"])]
        t0 = time.monotonic()
        log = open(log_path, "w", encoding="utf-8", newline="\n")
        try:
            proc = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                                    stderr=subprocess.PIPE, cwd=job.dir,
                                    creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
        except OSError as e:
            log.write(f"cannot start solver: {e}\n")
            log.close()
            self._finish(job, k, fname, "error", reason=f"cannot start solver: {e}",
                         elapsed=time.monotonic() - t0)
            return
        proc.ui_killed = False
        with self.lock:
            self.procs.add(proc)
            job.procs[k] = proc
            job.workers[k]["pid"] = proc.pid
            if job.cancel or self.closing:
                proc.ui_killed = True
        if proc.ui_killed:
            _kill(proc)
        reader = threading.Thread(target=self._read_stderr, args=(job, k, fname, proc, log),
                                  daemon=True, name=f"ui-{job.id}-r{k + 1}")
        reader.start()
        timed_out = False
        try:
            proc.wait(timeout=float(T) + self.grace)
        except subprocess.TimeoutExpired:
            timed_out = True
            _kill(proc)
            proc.wait()
        reader.join(timeout=10)
        log.close()
        elapsed = time.monotonic() - t0
        with self.lock:
            self.procs.discard(proc)
            job.procs.pop(k, None)
            killed = proc.ui_killed
        rc = proc.returncode
        if killed:
            if os.path.exists(out_path):  # a killed run's partial output does not count
                os.replace(out_path, out_path + ".cancelled")
            self._finish(job, k, fname, "cancelled", elapsed=elapsed)
            return
        if timed_out:
            if os.path.exists(out_path):
                os.replace(out_path, out_path + ".timeout")
            self._finish(job, k, fname, "error", elapsed=elapsed,
                         reason=f"timeout after {float(T) + self.grace:g} s (killed)")
            return
        with self.lock:
            job.index[fname]["status"] = "checking"
            job.ver += 1
            job.workers[k]["phase"] = "checking"
        if not os.path.exists(out_path):
            self._finish(job, k, fname, "error", elapsed=elapsed, reason=f"no output (exit code {rc})")
            return
        try:
            with open(inp_path, "r", encoding="utf-8") as f:
                inp = json.load(f)
            with open(out_path, "r", encoding="utf-8") as f:
                out = json.load(f)
        except (OSError, ValueError) as e:
            self._finish(job, k, fname, "error", elapsed=elapsed,
                         reason=f"unreadable output (exit code {rc}): {e}")
            return
        if rc != 0:
            with self.lock:
                job.event("warn", f"solver exit code {rc}", fname)
        res = check(inp, out, max_errors=CHECK_MAX_ERRORS)
        self._finish(job, k, fname, "valid" if res["valid"] else "invalid", elapsed=elapsed, res=res)

    def _read_stderr(self, job: Job, k: int, fname: str, proc, log) -> None:
        try:
            for raw in proc.stderr:
                line = raw.decode("utf-8", "replace").rstrip("\r\n")
                try:
                    log.write(line + "\n")
                    log.flush()
                except (ValueError, OSError):
                    pass
                upd = parse_line(line)
                if not upd:
                    continue
                with self.lock:
                    slot = job.workers[k]
                    if slot["file"] != fname:
                        continue
                    if "warn" in upd:
                        job.event("warn", upd["warn"], fname)
                    elif "solver" in upd:
                        slot["solver"] = upd["solver"]
                        job.solver_kv[fname] = upd["solver"]
                    elif "gain" in upd:
                        prev = slot["n"]
                        slot["n"] = upd["gain"]
                        slot["phase"] = "phase2"
                        job.event("gain", f"phase 2 · n {prev if prev is not None else '?'} → "
                                          f"{upd['gain']}", fname)
                    else:
                        slot.update(upd)
        except (OSError, ValueError):
            pass
        finally:
            try:
                proc.stderr.close()
            except OSError:
                pass

    def _finish(self, job: Job, k: int, fname: str, status: str, elapsed: float | None = None,
                reason: str = "", res: dict | None = None) -> None:
        with self.lock:
            row = job.index[fname]
            slot = job.workers[k]
            kv = job.solver_kv.get(fname) or {}
            n0 = slot.get("n0") if slot.get("file") == fname else None
            try:
                n0 = int(kv["n0"])
            except (KeyError, ValueError):
                pass
            row["status"] = status
            row["n0"] = n0
            row["time_s"] = round(elapsed, 3) if elapsed is not None else None
            sheet = job.sheet.get(fname)
            if status in FINISHED:
                if res is not None:
                    n, wa, util = int(res["n"]), res["WA"], float(res["utilization"])
                    first = res["errors"][0] if res["errors"] else ""
                else:
                    n, wa, util, first = 0, sheet, 0.0, reason
                row.update(n=n, WA=wa if wa is not None else sheet, utilization=round(util, 6),
                           first_error=first,
                           n_over_ub_gap=round(n / row["ub_gap"], 6) if row["ub_gap"] else None)
            secs = f"{elapsed:.1f} s" if elapsed is not None else ""
            if status == "valid":
                job.event("info", f"done · n={row['n']} · valid · {secs}", fname)
            elif status == "invalid":
                job.event("error", f"invalid · {row['first_error']}", fname)
            elif status == "error":
                job.event("error", f"error · {reason}", fname)
            else:
                job.event("info", "cancelled", fname)
            job.ver += 1
            job.workers[k] = _idle_slot(k + 1)
        self._save(job)

    # -------------------------------------------------------------- views
    def snapshot(self, job: Job) -> dict:
        with self.lock:
            rows, counts, base = job.derived()
            mono, now = time.monotonic(), time.time()
            workers = []
            for s in job.workers:
                w = {key: v for key, v in s.items() if not key.startswith("_")}
                w["elapsed"] = round(mono - s["_t0"], 1) if s["_t0"] is not None else None
                workers.append(w)
            summary = {key: v for key, v in base.items() if not key.startswith("_")}
            eta = None
            if job.state == "running":
                m = base["_wall_mean"] if base["_wall_mean"] is not None else float(job.params["time"]) + 1.0
                left = counts["queued"] * m + sum(max(0.0, m - (w["elapsed"] or 0.0))
                                                  for w in workers if w["file"])
                eta = round(left / max(1, job.params["jobs"]))
            summary["eta_s"] = eta
            pipeline = {"uploaded": len(rows), "rejected": len(job.rejected)}
            pipeline.update(counts)
            return {"id": job.id, "label": job.label, "state": job.state,
                    "params": dict(job.params), "created": job.created, "started": job.started,
                    "finished": job.finished, "now": now, "pipeline": pipeline, "summary": summary,
                    "workers": workers, "rows": rows, "events": list(job.events),
                    "rejected": list(job.rejected)}

    def list_jobs(self) -> list[dict]:
        with self.lock:
            out = []
            for job in self.jobs.values():
                rows, _counts, s = job.derived()
                out.append({"id": job.id, "label": job.label, "state": job.state,
                            "created": job.created, "total": len(rows), "done": s["files_done"],
                            "valid": s["valid"], "n_total": s["n_total"]})
        out.sort(key=lambda j: (j["created"], j["id"]), reverse=True)
        return out

    def file_detail(self, job: Job, name: str) -> dict:
        with self.lock:
            row = job.index.get(name)
            row = dict(row) if row else None
        if row is None:
            raise ApiError(404, f"File {name!r} is not in this job. Pick a file from the job's rows.")
        try:
            with open(job.path("in", name), "r", encoding="utf-8") as f:
                inp = json.load(f)
        except (OSError, ValueError) as e:
            raise ApiError(404, f"Input of {name} cannot be read ({e}). Upload it again in a new job.")
        out, why = None, ""
        if row["status"] in ("queued", "solving"):
            why = f"no output yet (status {row['status']})"
        else:
            try:
                with open(job.path("out", name), "r", encoding="utf-8") as f:
                    out = json.load(f)
            except FileNotFoundError:
                why = "no output file"
            except (OSError, ValueError) as e:
                why = f"unreadable output: {e}"
        if out is not None:
            res = check(inp, out, max_errors=None)
        else:
            res = {"valid": False, "n": 0, "WA": None, "utilization": 0.0, "errors": [why]}
        bad = sorted({int(m) for e in res["errors"] for m in _PLACEMENT.findall(e)})
        return {"input": inp, "output": out,
                "check": {k: res[k] for k in ("valid", "n", "WA", "utilization", "errors")},
                "bad": bad, "used_length": used_length(inp, out) if out is not None else None,
                "row": row}

    def file_log(self, job: Job, name: str) -> str:
        with self.lock:
            known = name in job.index
        if not known:
            raise ApiError(404, f"File {name!r} is not in this job. Pick a file from the job's rows.")
        try:
            with open(job.path("logs", name[:-5] + ".log"), "r", encoding="utf-8",
                      errors="replace") as f:
                return f.read()
        except FileNotFoundError:
            return ""

    def build_zip(self, job: Job) -> str:
        """Write <job>/.download-<thread>.zip (out/*.json of finished files + results.csv)."""
        with self.lock:
            rows = [dict(r) for r in job.rows]
        path = job.path(f".download-{threading.get_ident()}.zip")
        with zipfile.ZipFile(path, "w", compression=zipfile.ZIP_DEFLATED) as z:
            for r in rows:
                if r["status"] not in FINISHED:
                    continue
                src = job.path("out", r["file"])
                if os.path.isfile(src):
                    z.write(src, "out/" + r["file"])
            z.writestr("results.csv", rows_csv(rows))
        return path


# ---------------------------------------------------------------------------- HTTP
class Handler(BaseHTTPRequestHandler):
    app: App = None  # set by make_server
    server_version = "nest-ui/1"

    def log_message(self, format, *args):  # noqa: A002 - quiet; the page polls every second
        pass

    # -------------------------------------------------------------- responses
    def _send(self, code: int, body: bytes, ctype: str, headers: dict | None = None) -> None:
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        for k, v in (headers or {}).items():
            self.send_header(k, v)
        self.end_headers()
        if self.command != "HEAD":
            self.wfile.write(body)

    def _json(self, code: int, obj) -> None:
        self._send(code, json.dumps(obj, separators=(",", ":")).encode("utf-8"),
                   "application/json; charset=utf-8")

    def _text(self, code: int, text: str) -> None:
        self._send(code, text.encode("utf-8"), "text/plain; charset=utf-8")

    def _body(self):
        try:
            n = int(self.headers.get("Content-Length") or 0)
        except ValueError:
            raise ApiError(400, "Bad Content-Length header. Send a valid request.")
        if n > self.app.max_body:
            self.close_connection = True
            raise ApiError(413, f"Request body is larger than {self.app.max_body / 2**20:g} MB. "
                                "Send the files in smaller batches.")
        raw = self.rfile.read(n) if n > 0 else b""
        if not raw.strip():
            return {}
        try:
            return json.loads(raw.decode("utf-8"))
        except (UnicodeDecodeError, ValueError) as e:
            raise ApiError(400, f"Body is not valid JSON ({e}). Fix the request and retry.")

    # -------------------------------------------------------------- dispatch
    def do_GET(self):
        self._dispatch("GET")

    def do_HEAD(self):
        self._dispatch("GET")

    def do_POST(self):
        self._dispatch("POST")

    def _dispatch(self, method: str) -> None:
        path = self.path.split("?", 1)[0].split("#", 1)[0]
        try:
            if method == "GET" and (path == "/" or path == "/index.html"):
                return self._static("index.html")
            if method == "GET" and path.startswith("/static/"):
                return self._static(path[len("/static/"):])
            if path == "/api" or path.startswith("/api/"):
                return self._api(method, [unquote(s) for s in path.split("/")[2:]])
            raise ApiError(404, f"No route for {method} {path}. Open / for the page.")
        except ApiError as e:
            if path.startswith("/api/"):
                self._json(e.code, {"error": e.msg})
            else:
                self._text(e.code, e.msg)
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            pass
        except Exception as e:  # noqa: BLE001 - report instead of dropping the connection
            try:
                self._json(500, {"error": f"Server error: {type(e).__name__}: {e}. Check the server console."})
            except OSError:
                pass

    def _static(self, rel: str) -> None:
        rel = unquote(rel)
        parts = rel.split("/")
        nf = ApiError(404, f"{rel or 'index.html'} not found. Check that tools/ui/static/ has the page files.")
        if not rel or "\\" in rel or ":" in rel or "\x00" in rel or any(p in ("", ".", "..") for p in parts):
            raise nf
        base = os.path.realpath(STATIC_DIR)
        full = os.path.realpath(os.path.join(base, *parts))
        if os.path.commonpath([full, base]) != base or not os.path.isfile(full):
            raise nf
        with open(full, "rb") as f:
            body = f.read()
        ctype = _MIME.get(os.path.splitext(full)[1].lower(), "application/octet-stream")
        self._send(200, body, ctype)

    def _api(self, method: str, seg: list[str]) -> None:
        app = self.app
        if method == "GET" and seg == ["config"]:
            return self._json(200, app.config())
        if seg == ["jobs"]:
            if method == "GET":
                return self._json(200, app.list_jobs())
            return self._json(200, app.create_job(self._body()))
        if len(seg) >= 2 and seg[0] == "jobs":
            job = app.get(seg[1])
            rest = seg[2:]
            if method == "GET":
                if rest == []:
                    return self._json(200, app.snapshot(job))
                if len(rest) == 2 and rest[0] == "files":
                    return self._json(200, app.file_detail(job, rest[1]))
                if len(rest) == 3 and rest[0] == "files" and rest[2] == "log":
                    return self._text(200, app.file_log(job, rest[1]))
                if rest == ["download"]:
                    return self._download(job)
            else:
                if rest == ["files"]:
                    return self._json(200, app.add_files(job, self._body()))
                if rest == ["start"]:
                    self._body()
                    return self._json(200, app.start(job))
                if rest == ["cancel"]:
                    self._body()
                    return self._json(200, app.cancel(job))
        raise ApiError(404, f"No API route for {method} /api/{'/'.join(seg)}. See docs/UI.md section 3.")

    def _download(self, job: Job) -> None:
        path = self.app.build_zip(job)
        try:
            size = os.path.getsize(path)
            self.send_response(200)
            self.send_header("Content-Type", "application/zip")
            self.send_header("Content-Length", str(size))
            self.send_header("Content-Disposition", f'attachment; filename="{job.id}.zip"')
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            with open(path, "rb") as f:
                while True:
                    chunk = f.read(1 << 20)
                    if not chunk:
                        break
                    self.wfile.write(chunk)
        finally:
            try:
                os.remove(path)
            except OSError:
                pass


def make_server(host: str = "127.0.0.1", port: int = 8765, solver: str = DEFAULT_SOLVER,
                runs_dir: str = DEFAULT_RUNS, grace: float = KILL_GRACE_S,
                max_body: int = MAX_BODY, cpu: int | None = None):
    """(httpd, app); call httpd.serve_forever(), then app.shutdown() and httpd.server_close()."""
    app = App(runs_dir, solver, grace=grace, max_body=max_body, cpu=cpu)
    handler = type("BoundHandler", (Handler,), {"app": app})
    httpd = ThreadingHTTPServer((host, port), handler)
    httpd.daemon_threads = True
    return httpd, app


def lan_ipv4() -> list[str]:
    """IPv4 addresses of this machine other than loopback (no network traffic)."""
    try:
        ips = socket.gethostbyname_ex(socket.gethostname())[2]
    except OSError:
        return []
    return sorted({ip for ip in ips if not ip.startswith("127.")})


def page_urls(host: str, port: int, lan: list[str] | None = None) -> tuple[str, list[str]]:
    """(URL to open on this machine, URLs other machines can use).

    A wildcard bind (0.0.0.0 / ::) is not an address a browser can open, so this machine
    gets 127.0.0.1 and other machines get one URL per LAN address.
    """
    if host in ("0.0.0.0", "::", ""):
        return f"http://127.0.0.1:{port}/", [f"http://{ip}:{port}/" for ip in (lan if lan is not None else lan_ipv4())]
    local = f"http://[{host}]:{port}/" if ":" in host else f"http://{host}:{port}/"
    return local, ([] if host.startswith("127.") or host in ("localhost", "::1") else [local])


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Local test bench UI for the nesting solver.")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--host", default="127.0.0.1",
                    help="127.0.0.1 = this machine only (default); 0.0.0.0 = also other machines on the LAN")
    ap.add_argument("--solver", default=DEFAULT_SOLVER, help="solver executable (.py runs with python)")
    ap.add_argument("--runs-dir", default=DEFAULT_RUNS, help="job dirs go here (default runs/ui)")
    ap.add_argument("--open", action="store_true", help="open the page in the default browser")
    ap.add_argument("--grace", type=float, default=KILL_GRACE_S,
                    help="hard kill at time + GRACE seconds (default 15)")
    a = ap.parse_args(argv)
    httpd, app = make_server(a.host, a.port, a.solver, a.runs_dir, grace=a.grace)
    atexit.register(app.shutdown)
    port = httpd.server_address[1]
    url, shared = page_urls(a.host, port)
    found = "" if os.path.isfile(app.solver) else "  (NOT FOUND: build it with scripts/build.ps1)"
    print(f"test bench: {url}", flush=True)
    if shared:
        print("  other machines on this network: " + "  ".join(shared) +
              "\n  (anyone who can reach these can upload files and run the solver here)", flush=True)
    print(f"  solver {app.solver}{found}\n  runs   {app.runs_dir}\n"
          "  Ctrl+C stops the server and kills running solvers", flush=True)
    if a.open:
        import webbrowser
        webbrowser.open(url)
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("stopping: killing running solvers...", flush=True)
    finally:
        app.shutdown()
        httpd.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
