"""Tests for tools/ui/server.py (docs/UI.md sections 2-3) with a fake solver."""
from __future__ import annotations

import csv
import http.client
import io
import json
import os
import shutil
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request
import zipfile
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools" / "ui"))
import server  # noqa: E402

FIX = Path(__file__).resolve().parent / "fixtures"
INPUT_TEXT = (FIX / "example_input.json").read_text()

# Fake solver: prints stderr in the real solver's formats with small sleeps and copies the known
# valid n=1 layout. Name markers: "slow" sleeps 60 s, "badout" writes an invalid layout,
# "noout" exits 3 without output.
FAKE = r'''
import shutil, sys, time
inp, out = sys.argv[1], sys.argv[2]
assert "--time" in sys.argv and "--threads" in sys.argv
SRC = {src!r}
def say(s):
    print(s, file=sys.stderr, flush=True)
say("nest: types=2 pieces_per_set=3 set_area=17453.982 ub=515 ub_gap=503 threads=2 seed=1")
if "slow" in inp:
    time.sleep(60)
    sys.exit(0)
time.sleep(0.2)
say("nest: phase1 0.101 s, variants ran=4 cut=0, n per variant: 0 0 0 0; kinds=4 nfp=8")
time.sleep(0.2)
say("nest: phase2 N=1 len=5000.0 (worker 0) t=0.300")
say("nest: phase2 N=1 by worker 0 (policy 0, strip) at t=0.350 s")
say("nest: phase2 N=2 len=6102.4 (worker 1) t=0.400")
say("some unknown line that is ignored")
time.sleep(1.5)
if "noout" in inp:
    say("nest: error: something went wrong")
    sys.exit(3)
if "badout" in inp:
    open(out, "w").write('{{"placements": [{{"set_id": 1, "piece_id": "R1", "vertices": '
                         '[[-100,0],[-40,0],[-40,80],[-100,80]]}}]}}')
else:
    shutil.copyfile(SRC, out)
say("nest: watchdog: time limit reached, exiting with the last validated layout")
say("n=1 ub=515 ub_gap=503 util=0.0019 n0=0 variant=0 time=2.100")
'''


# ---------------------------------------------------------------------------- helpers
class Client:
    def __init__(self, port: int):
        self.port = port
        self.base = f"http://127.0.0.1:{port}"

    def req(self, method: str, path: str, body=None):
        data = None if body is None else json.dumps(body).encode()
        r = urllib.request.Request(self.base + path, data=data, method=method,
                                   headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(r, timeout=30) as resp:
                return resp.status, resp.headers, resp.read()
        except urllib.error.HTTPError as e:
            return e.code, e.headers, e.read()

    def get(self, path):
        code, _h, raw = self.req("GET", path)
        return code, json.loads(raw)

    def post(self, path, body=None):
        code, _h, raw = self.req("POST", path, body if body is not None else {})
        return code, json.loads(raw)

    def raw(self, method, path, headers=None):
        c = http.client.HTTPConnection("127.0.0.1", self.port, timeout=30)
        try:
            c.putrequest(method, path, skip_accept_encoding=True)
            for k, v in (headers or {}).items():
                c.putheader(k, v)
            c.endheaders()
            r = c.getresponse()
            return r.status, r.getheader("Content-Type"), r.read()
        finally:
            c.close()


@pytest.fixture
def fake_solver(tmp_path):
    p = tmp_path / "fake_solver.py"
    p.write_text(FAKE.format(src=str(FIX / "example_output_n1.json")))
    return str(p)


@pytest.fixture
def make(tmp_path, fake_solver):
    """make(grace=..., max_body=..., runs=...) -> (Client, App); servers stop at teardown."""
    started = []

    def _make(grace=30.0, max_body=server.MAX_BODY, runs=None, solver=None):
        httpd, app = server.make_server("127.0.0.1", 0, solver or fake_solver,
                                        str(runs or tmp_path / "runs"), grace=grace,
                                        max_body=max_body)
        t = threading.Thread(target=httpd.serve_forever, daemon=True)
        t.start()
        started.append((httpd, app))
        return Client(httpd.server_address[1]), app

    yield _make
    for httpd, app in started:
        app.shutdown()
        httpd.shutdown()
        httpd.server_close()


def files(*names, content=INPUT_TEXT):
    return {"files": [{"name": n, "content": content} for n in names]}


def wait_for(fn, timeout=20.0, step=0.05):
    t_end = time.monotonic() + timeout
    while time.monotonic() < t_end:
        v = fn()
        if v:
            return v
        time.sleep(step)
    raise AssertionError("condition not met in time")


def alive(pid: int) -> bool:
    if os.name == "nt":
        out = subprocess.run(["tasklist", "/FI", f"PID eq {pid}", "/NH", "/FO", "CSV"],
                             capture_output=True, text=True).stdout
        return f'"{pid}"' in out
    try:
        os.kill(pid, 0)
    except OSError:
        return False
    return True


def new_job(c: Client, **params):
    code, r = c.post("/api/jobs", {"time": 15, "jobs": 2, "threads": 1, "label": "t", **params})
    assert code == 200, r
    return r["id"]


# ---------------------------------------------------------------------------- unit
def test_parse_line_real_formats():
    p = server.parse_line
    assert p("nest: types=9 pieces_per_set=22 set_area=1.5 ub=23 ub_gap=21 threads=4 seed=1") == \
        {"phase": "setup", "ub_gap": 21}
    assert p("nest: phase1 0.934 s, variants ran=16 cut=0, n per variant: 18 18 17 16; kinds=40") == \
        {"phase": "phase1-done", "n0": 18, "n": 18}
    assert p("nest: phase2 N=20 len=6302.5 (worker 2) t=1.811") == \
        {"phase": "phase2", "trying": 20, "strip_len": 6302.5}
    assert p("nest: phase2 N=19 by worker 0 (policy 0, strip) at t=1.275 s") == \
        {"phase": "phase2", "gain": 19}
    assert p("n=19 ub=23 ub_gap=23 util=0.8017 n0=18 time=6.803")["solver"]["n0"] == "18"
    assert "warn" in p("nest: watchdog: time limit reached")
    assert "warn" in p("nest: variant 3 failed: boom")
    assert p("nest: phase2 1.388 s, workers=2, evals=1108802") is None
    assert p("nest: scratch regions 18374 (0.933 s)") is None
    assert p("") is None


def test_sanitize_and_dedup():
    s = server.sanitize_name
    assert s("../evil name!.json") == ("evil_name_.json", "")
    assert s("C:\\data\\set_1.JSON") == ("set_1.json", "")
    assert s("x.txt")[0] is None and s("x.txt")[1] == "not a .json file"
    assert s(".json")[0] is None
    assert s("con.json")[0] == "_con.json"
    taken = {"a.json", "a-2.json"}
    assert server.dedup_name("A.json", taken) == "A-3.json"
    assert server.dedup_name("b.json", taken) == "b.json"


# ---------------------------------------------------------------------------- HTTP
def test_config(make):
    c, app = make()
    code, cfg = c.get("/api/config")
    assert code == 200
    assert cfg["cpu"] == (os.cpu_count() or 1)
    assert cfg["solver_found"] is True
    assert cfg["limits"]["time"] == [1, 120]
    assert cfg["defaults"] == {"time": 15, "jobs": max(1, cfg["cpu"] // 4),
                               "threads": min(4, cfg["cpu"])}


def test_full_job_flow(make):
    c, app = make()
    jid = new_job(c)
    code, snap = c.get(f"/api/jobs/{jid}")
    assert code == 200 and snap["state"] == "uploading"

    code, r = c.post(f"/api/jobs/{jid}/files",
                     {"files": [{"name": "a.json", "content": INPUT_TEXT},
                                {"name": "bad.json", "content": '{"L": 10, "W": 5}'}]})
    assert code == 200
    assert r["accepted"] == ["a.json"]
    assert r["rejected"] == [{"name": "bad.json", "reason": 'missing "pieces"'}]
    code, r = c.post(f"/api/jobs/{jid}/files", files("b.json", "c_badout.json", "d_noout.json"))
    assert r["accepted"] == ["b.json", "c_badout.json", "d_noout.json"]

    assert c.post(f"/api/jobs/{jid}/start")[1] == {"ok": True}
    code, err = c.post(f"/api/jobs/{jid}/files", files("late.json"))
    assert code == 409 and "error" in err

    # live worker fields while the fake solver sits in phase 2
    def live():
        s = c.get(f"/api/jobs/{jid}")[1]
        ws = [w for w in s["workers"] if w["phase"] == "phase2" and w["trying"] == 2]
        return ws[0] if ws else None
    w = wait_for(live)
    assert w["n0"] == 0 and w["n"] == 1 and w["strip_len"] == 6102.4 and w["ub_gap"] == 503
    assert isinstance(w["pid"], int) and w["limit"] == 15 and w["elapsed"] >= 0
    assert w["file"] in ("a.json", "b.json")
    s = c.get(f"/api/jobs/{jid}")[1]
    assert s["pipeline"]["solving"] + s["pipeline"]["checking"] >= 1
    assert s["summary"]["eta_s"] is not None

    snap = wait_for(lambda: (lambda s: s if s["state"] == "done" else None)(
        c.get(f"/api/jobs/{jid}")[1]), timeout=30)
    st = {r["file"]: r for r in snap["rows"]}
    assert [r["file"] for r in snap["rows"]] == ["a.json", "b.json", "c_badout.json", "d_noout.json"]
    assert st["a.json"]["status"] == "valid" and st["b.json"]["status"] == "valid"
    assert st["c_badout.json"]["status"] == "invalid" and st["c_badout.json"]["first_error"]
    assert st["d_noout.json"]["status"] == "error"
    assert "no output (exit code 3)" in st["d_noout.json"]["first_error"]
    a = st["a.json"]
    assert a["n"] == 1 and a["n0"] == 0 and a["ub_gap"] == 503
    assert a["n_over_ub_gap"] == round(1 / 503, 6) and a["time_s"] > 1.0
    assert a["WA"] == pytest.approx(6000 * 1500 - (2 * 4800 + 3.141592653589793 * 2500))
    assert snap["pipeline"] == {"uploaded": 4, "rejected": 1, "queued": 0, "solving": 0,
                                "checking": 0, "valid": 2, "invalid": 1, "error": 1, "cancelled": 0}
    sm = snap["summary"]
    assert sm["files_done"] == 4 and sm["valid"] == 2 and sm["n_total"] == 2
    assert sm["n_mean"] == 1.0 and sm["eta_s"] is None and sm["time_mean"] > 1.0
    assert all(w["file"] is None and w["pid"] is None for w in snap["workers"])
    assert len(snap["workers"]) == 2
    texts = [e["text"] for e in snap["events"]]
    levels = {e["level"] for e in snap["events"]}
    assert {"info", "gain", "warn", "error"} <= levels
    assert any(t.startswith("done · n=1 · valid") for t in texts)
    assert any(e["level"] == "gain" and e["file"] == "a.json" for e in snap["events"])
    assert snap["events"][0]["t"] >= snap["events"][-1]["t"]  # newest first
    assert snap["rejected"] == [{"name": "bad.json", "reason": 'missing "pieces"'}]
    assert snap["finished"] >= snap["started"] >= snap["created"]

    lst = c.get("/api/jobs")[1]
    assert lst[0]["id"] == jid and lst[0]["total"] == 4 and lst[0]["valid"] == 2
    assert lst[0]["n_total"] == 2 and lst[0]["state"] == "done"

    # file detail
    code, d = c.get(f"/api/jobs/{jid}/files/a.json")
    assert code == 200
    assert d["check"]["valid"] is True and d["check"]["n"] == 1 and d["bad"] == []
    assert d["used_length"] == pytest.approx(310.0)  # circle at x=260, r=50
    assert d["input"]["L"] == 6000 and len(d["output"]["placements"]) == 3
    code, d = c.get(f"/api/jobs/{jid}/files/c_badout.json")
    assert d["check"]["valid"] is False and d["check"]["errors"] and d["bad"] == [0]
    code, d = c.get(f"/api/jobs/{jid}/files/d_noout.json")
    assert code == 200 and d["output"] is None and d["used_length"] is None

    # log
    code, h, raw = c.req("GET", f"/api/jobs/{jid}/files/a.json/log")
    assert code == 200 and h["Content-Type"].startswith("text/plain")
    log = raw.decode()
    assert "nest: phase2 N=1 by worker 0" in log and log.rstrip().endswith("time=2.100")

    # zip
    code, h, raw = c.req("GET", f"/api/jobs/{jid}/download")
    assert code == 200 and h["Content-Type"] == "application/zip"
    z = zipfile.ZipFile(io.BytesIO(raw))
    names = set(z.namelist())
    assert {"out/a.json", "out/b.json", "out/c_badout.json", "results.csv"} <= names
    assert "out/d_noout.json" not in names
    rows = list(csv.reader(io.StringIO(z.read("results.csv").decode())))
    assert rows[0] == server.CSV_COLUMNS and len(rows) == 5
    assert json.loads(z.read("out/a.json")) == json.loads((FIX / "example_output_n1.json").read_text())

    # on disk
    jdir = Path(app.runs_dir) / jid
    disk = json.loads((jdir / "job.json").read_text())
    assert disk["state"] == "done" and len(disk["rows"]) == 4
    assert (jdir / "results.csv").read_text().splitlines()[0] == ",".join(server.CSV_COLUMNS)
    assert (jdir / "in" / "a.json").read_text() == INPUT_TEXT
    assert (jdir / "logs" / "a.log").exists()
    assert not list(jdir.glob(".download-*"))


def test_cancel_kills_running_solvers(make):
    c, app = make()
    jid = new_job(c, jobs=2, time=60)
    c.post(f"/api/jobs/{jid}/files", files("slow1.json", "slow2.json", "slow3.json"))
    c.post(f"/api/jobs/{jid}/start")
    pids = wait_for(lambda: (lambda ws: [w["pid"] for w in ws] if all(w["pid"] for w in ws) else None)(
        c.get(f"/api/jobs/{jid}")[1]["workers"]))
    assert all(alive(p) for p in pids)
    t0 = time.monotonic()
    assert c.post(f"/api/jobs/{jid}/cancel") == (200, {"ok": True})
    snap = wait_for(lambda: (lambda s: s if s["state"] == "cancelled" else None)(
        c.get(f"/api/jobs/{jid}")[1]))
    assert time.monotonic() - t0 < 8
    assert [r["status"] for r in snap["rows"]] == ["cancelled"] * 3
    assert snap["pipeline"]["cancelled"] == 3
    assert all(w["file"] is None for w in snap["workers"])
    for p in pids:
        assert not alive(p), f"solver pid {p} still running"
    assert c.post(f"/api/jobs/{jid}/cancel")[0] == 409


def test_timeout_kills_and_errors(make):
    c, app = make(grace=0.5)
    jid = new_job(c, jobs=1, time=1)
    c.post(f"/api/jobs/{jid}/files", files("slow.json"))
    c.post(f"/api/jobs/{jid}/start")
    pid = wait_for(lambda: c.get(f"/api/jobs/{jid}")[1]["workers"][0]["pid"])
    snap = wait_for(lambda: (lambda s: s if s["state"] == "done" else None)(
        c.get(f"/api/jobs/{jid}")[1]), timeout=15)
    row = snap["rows"][0]
    assert row["status"] == "error" and "timeout after 1.5 s" in row["first_error"]
    assert row["n"] == 0 and row["WA"] == 6000 * 1500
    assert not alive(pid)


def test_upload_names_sanitized_and_deduplicated(make):
    c, app = make()
    jid = new_job(c)
    code, r = c.post(f"/api/jobs/{jid}/files",
                     files("../evil name!.json", "dir\\a.json", "a.json", "A.json", "x.txt"))
    assert code == 200
    assert r["accepted"] == ["evil_name_.json", "a.json", "a-2.json", "A-3.json"]
    assert r["rejected"] == [{"name": "x.txt", "reason": "not a .json file"}]
    code, r = c.post(f"/api/jobs/{jid}/files", files("a.json"))
    assert r["accepted"] == ["a-4.json"]  # "A-3.json" taken case-insensitively
    snap = c.get(f"/api/jobs/{jid}")[1]
    assert [x["file"] for x in snap["rows"]] == sorted(
        ["evil_name_.json", "a.json", "a-2.json", "A-3.json", "a-4.json"])
    assert all(x["status"] == "queued" for x in snap["rows"])
    indir = Path(app.runs_dir) / jid / "in"
    assert sorted(p.name for p in indir.iterdir()) == sorted(x["file"] for x in snap["rows"])
    assert not (Path(app.runs_dir) / "evil name!.json").exists()
    # validation reasons
    code, r = c.post(f"/api/jobs/{jid}/files",
                     {"files": [{"name": "j.json", "content": "{nope"},
                                {"name": "k.json", "content": '{"L": "x", "W": 1, "pieces": [1]}'},
                                {"name": "m.json", "content": '{"L": 1, "W": 1, "pieces": []}'}]})
    assert r["accepted"] == []
    reasons = [x["reason"] for x in r["rejected"]]
    assert reasons[0].startswith("not valid JSON")
    assert reasons[1] == '"L" is not a number'
    assert reasons[2] == '"pieces" must be a non-empty list'


def test_bad_requests(make):
    c, app = make()
    assert c.post("/api/jobs", {"time": 0})[0] == 400
    assert c.post("/api/jobs", {"jobs": 10 ** 6})[0] == 400
    assert c.post("/api/jobs", {"threads": True})[0] == 400
    code, err = c.get("/api/jobs/nope")
    assert code == 404 and "error" in err
    jid = new_job(c)
    code, err = c.post(f"/api/jobs/{jid}/start")
    assert code == 409 and "Upload at least one" in err["error"]
    code, _h, raw = c.req("POST", f"/api/jobs/{jid}/files", None)
    assert code == 400 and "error" in json.loads(raw)


def test_oversize_body_413(make):
    c, app = make(max_body=1000)
    jid = new_job(c)
    status, ctype, raw = c.raw("POST", f"/api/jobs/{jid}/files",
                               {"Content-Type": "application/json", "Content-Length": "5000"})
    assert status == 413 and ctype.startswith("application/json")
    assert "larger than" in json.loads(raw)["error"]


def test_restart_marks_running_job_interrupted(make, tmp_path):
    c, app = make()
    jid = new_job(c, jobs=1, time=60)
    c.post(f"/api/jobs/{jid}/files", files("slow.json", "slow2.json"))
    c.post(f"/api/jobs/{jid}/start")
    pid = wait_for(lambda: c.get(f"/api/jobs/{jid}")[1]["workers"][0]["pid"])
    copy = tmp_path / "runs2"
    shutil.copytree(Path(app.runs_dir), copy)
    jj = copy / jid / "job.json"
    d = json.loads(jj.read_text())
    assert d["state"] == "running"
    d["rows"][0]["status"] = "solving"  # as if saved while the first file was running
    jj.write_text(json.dumps(d))

    app2 = server.App(str(copy), app.solver)
    job2 = app2.jobs[jid]
    assert job2.state == "interrupted"
    snap = app2.snapshot(job2)
    assert [r["status"] for r in snap["rows"]] == ["cancelled", "queued"]
    assert all(w["file"] is None for w in snap["workers"])
    assert json.loads((copy / jid / "job.json").read_text())["state"] == "interrupted"

    # server shutdown kills the running solver and leaves the job interrupted on disk
    app.shutdown()
    wait_for(lambda: not alive(pid), timeout=10)
    disk = wait_for(lambda: (lambda d: d if d["rows"][0]["status"] == "cancelled" else None)(
        json.loads((Path(app.runs_dir) / jid / "job.json").read_text())))
    assert disk["state"] == "interrupted"


def test_static_and_path_traversal(make, tmp_path, monkeypatch):
    static = tmp_path / "web" / "static"
    static.mkdir(parents=True)
    (static / "index.html").write_text("<!doctype html><title>t</title>")
    (static / "app.css").write_text("body{}")
    (tmp_path / "web" / "secret.json").write_text('{"secret": 1}')
    monkeypatch.setattr(server, "STATIC_DIR", str(static))
    c, app = make()
    code, ctype, body = c.raw("GET", "/")
    assert code == 200 and ctype.startswith("text/html") and b"<title>t" in body
    code, ctype, body = c.raw("GET", "/static/app.css")
    assert code == 200 and ctype.startswith("text/css")
    for p in ["/static/../secret.json", "/static/%2e%2e/secret.json", "/static/..%2fsecret.json",
              "/static/..%5csecret.json", "/static/..\\secret.json", "/static//secret.json",
              "/static/C:/Windows/win.ini", "/static/%00", "/static/"]:
        code, _ct, body = c.raw("GET", p)
        assert code == 404, p
        assert b"\"secret\": 1" not in body

    jid = new_job(c)
    c.post(f"/api/jobs/{jid}/files", files("a.json"))
    assert c.raw("GET", f"/api/jobs/{jid}/files/a.json")[0] == 200
    for p in [f"/api/jobs/{jid}/files/..%2Fjob.json", f"/api/jobs/{jid}/files/../job.json",
              f"/api/jobs/{jid}/files/..%2F..%2F{jid}%2Fin%2Fa.json",
              f"/api/jobs/{jid}/files/..%5Cjob.json/log", f"/api/jobs/{jid}/files/..%2Fjob.json/log",
              f"/api/jobs/..%2F{jid}", f"/api/jobs/%2e%2e/download", "/api/jobs/../config/x"]:
        code, ctype, body = c.raw("GET", p)
        assert code == 404, p
        assert ctype.startswith("application/json") and "error" in json.loads(body)

    monkeypatch.setattr(server, "STATIC_DIR", str(tmp_path / "missing"))
    code, ctype, body = c.raw("GET", "/")
    assert code == 404 and ctype.startswith("text/plain") and b"index.html" in body


def test_page_urls_wildcard_and_local():
    # wildcard bind: open 127.0.0.1 here, give LAN URLs to other machines
    local, shared = server.page_urls("0.0.0.0", 8765, lan=["192.168.1.219", "10.0.0.5"])
    assert local == "http://127.0.0.1:8765/"
    assert shared == ["http://192.168.1.219:8765/", "http://10.0.0.5:8765/"]
    # default loopback bind: nothing is shared
    assert server.page_urls("127.0.0.1", 8765) == ("http://127.0.0.1:8765/", [])
    # a specific LAN address is both the local and the shared URL
    assert server.page_urls("192.168.1.219", 80) == ("http://192.168.1.219:80/", ["http://192.168.1.219:80/"])
    assert all(not ip.startswith("127.") for ip in server.lan_ipv4())
