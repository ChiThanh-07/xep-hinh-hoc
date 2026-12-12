/* Test bench UI. Vanilla JS, no framework, same-origin /api only.
   Untrusted strings (file names, logs, errors, events, JSON) are always set via textContent. */
"use strict";
(() => {
  // ---------------------------------------------------------------- helpers
  const $ = (id) => document.getElementById(id);
  const SVG_NS = "http://www.w3.org/2000/svg";
  const nfFixed = (d) => new Intl.NumberFormat("en-US", { minimumFractionDigits: d, maximumFractionDigits: d });
  const NF0 = new Intl.NumberFormat("en-US", { maximumFractionDigits: 0 });
  const NF1 = nfFixed(1), NF2 = nfFixed(2), NF3 = nfFixed(3);
  const DASH = "—";
  const isNum = (v) => typeof v === "number" && Number.isFinite(v);
  const fmtInt = (v) => (isNum(v) ? NF0.format(v) : DASH);
  const fmt1 = (v) => (isNum(v) ? NF1.format(v) : DASH);
  const fmt2 = (v) => (isNum(v) ? NF2.format(v) : DASH);
  const fmt3 = (v) => (isNum(v) ? NF3.format(v) : DASH);
  const fmtPct = (v) => (isNum(v) ? NF1.format(v * 100) + "%" : DASH);
  const fmtM2 = (v) => (isNum(v) ? NF2.format(v / 1e6) : DASH);
  const fmtSec = (v) => (isNum(v) ? NF1.format(v) + " s" : DASH);
  const plural = (n, one, many) => fmtInt(n) + " " + (n === 1 ? one : many);
  const enc = encodeURIComponent;
  const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));

  function fmtDuration(s) {
    if (!isNum(s) || s < 0) return DASH;
    if (s < 60) return Math.max(1, Math.round(s)) + " s";
    return NF0.format(Math.round(s / 60)) + " min";
  }
  function fmtBytes(b) {
    if (b < 1024) return NF0.format(b) + " B";
    if (b < 1024 * 1024) return NF1.format(b / 1024) + " KB";
    return NF1.format(b / (1024 * 1024)) + " MB";
  }
  function fmtClock(t) {
    if (!isNum(t)) return "--:--:--";
    const d = new Date(t * 1000);
    const p = (x) => String(x).padStart(2, "0");
    return p(d.getHours()) + ":" + p(d.getMinutes()) + ":" + p(d.getSeconds());
  }
  function el(tag, cls, text) {
    const e = document.createElement(tag);
    if (cls) e.className = cls;
    if (text !== undefined && text !== null) e.textContent = text;
    return e;
  }
  function svgEl(tag, attrs, cls) {
    const e = document.createElementNS(SVG_NS, tag);
    if (attrs) for (const k in attrs) e.setAttribute(k, attrs[k]);
    if (cls) e.setAttribute("class", cls);
    return e;
  }
  function setText(node, text) { if (node.textContent !== text) node.textContent = text; }
  const idle = window.requestIdleCallback
    ? (fn) => window.requestIdleCallback(fn, { timeout: 120 })
    : (fn) => setTimeout(() => fn({ timeRemaining: () => 8, didTimeout: true }), 16);

  // Set colours: the 500 and 600 steps of blue, amber, green, teal, purple, pink (no red).
  const SET_COLORS = [
    "--blue-600", "--amber-500", "--green-600", "--teal-500", "--purple-600", "--pink-500",
    "--blue-500", "--amber-600", "--green-500", "--teal-600", "--purple-500", "--pink-600",
  ].map((v) => "var(" + v + ")");

  const ACTIVE_STATES = new Set(["uploading", "running", "cancelling"]);
  const LIVE_STATUSES = new Set(["queued", "solving", "checking"]);
  const STATE_TITLES = { uploading: "Uploading", running: "Running", cancelling: "Stopping", done: "Done", cancelled: "Cancelled", interrupted: "Interrupted" };
  const STATUS = {
    queued: { icon: "", text: "Queued" },
    solving: { icon: "", text: "Solving…" },
    checking: { icon: "", text: "Checking…" },
    valid: { icon: "✓", text: "Valid" },
    invalid: { icon: "✕", text: "Invalid" },
    error: { icon: "✕", text: "Error" },
    cancelled: { icon: "", text: "Cancelled" },
  };
  const STATUS_RANK = { error: 0, invalid: 1, solving: 2, checking: 3, queued: 4, valid: 5, cancelled: 6 };

  // ---------------------------------------------------------------- api
  class ApiError extends Error {
    constructor(msg, status) { super(msg); this.status = status; }
  }
  async function api(path, opts = {}) {
    let res;
    try {
      const init = { method: opts.method || "GET", cache: "no-store" };
      if (opts.body !== undefined) {
        init.body = JSON.stringify(opts.body);
        init.headers = { "Content-Type": "application/json" };
      }
      res = await fetch(path, init);
    } catch (e) {
      setOffline(true);
      throw new ApiError("Lost connection to the server. Check that tools/ui/server.py is running, then reload.", 0);
    }
    setOffline(false);
    if (!res.ok) {
      let msg = "Request failed with status " + res.status + ". Try again.";
      try {
        const j = await res.json();
        if (j && typeof j.error === "string") msg = j.error;
      } catch (e) { /* not JSON */ }
      throw new ApiError(msg, res.status);
    }
    if (opts.as === "text") return res.text();
    return res.json();
  }
  function setOffline(off) { $("banner").hidden = !off; }

  // ---------------------------------------------------------------- state
  const S = {
    config: null,
    files: [],            // File objects picked for the next run
    fileKeys: new Set(),
    label: "",
    uploading: false,
    jobId: null,
    job: null,
    pollTimer: 0,
    pollGen: 0,
    rows: new Map(),      // file -> row entry
    sorted: [],           // entries in sort order
    visible: [],          // file names, visible rows in table order
    sortKey: "file",
    sortDir: 1,
    filter: "all",
    search: "",
    selectedFile: null,
    eventTopKey: null,
    workerEls: [],
  };

  // ---------------------------------------------------------------- config / header
  async function loadConfig() {
    try {
      const cfg = await api("/api/config");
      S.config = cfg;
      const ok = !!cfg.solver_found;
      const st = $("solver-status-text");
      st.className = "status-text " + (ok ? "text-green" : "text-red");
      st.textContent = ok ? "✓ Solver Ready" : "✕ Solver Missing";
      $("solver-status-help").hidden = ok;
      const cpu = isNum(cfg.cpu) && cfg.cpu >= 1 ? Math.floor(cfg.cpu) : 64;
      const d = cfg.defaults || {};
      for (const [id, v] of [["jobs-input", d.jobs], ["threads-input", d.threads]]) {
        const inp = $(id);
        inp.max = String(cpu);
        if (isNum(v)) inp.value = String(clamp(Math.round(v), 1, cpu));
      }
      if (isNum(d.time)) {
        const r = document.querySelector('#time-segmented input[value="' + Math.round(d.time) + '"]');
        if (r) r.checked = true;
      }
      updateUploadCard();
      return true;
    } catch (e) {
      const st = $("solver-status-text");
      st.className = "status-text text-secondary";
      st.textContent = "Solver Status Unknown";
      setTimeout(loadConfig, 3000);
      return false;
    }
  }

  async function loadRuns() {
    let list;
    try { list = await api("/api/jobs"); } catch (e) { return; }
    if (!Array.isArray(list)) return;
    const sel = $("runs-select");
    const keep = S.jobId || "";
    while (sel.options.length > 1) sel.remove(1);
    for (const j of list) {
      if (!j || typeof j.id !== "string") continue;
      const o = document.createElement("option");
      o.value = j.id;
      const state = STATE_TITLES[j.state] || String(j.state || "");
      o.textContent = j.id + " · " + state + " · " + fmtInt(j.done) + " / " + fmtInt(j.total);
      sel.appendChild(o);
    }
    sel.value = keep;
    if (sel.value !== keep) sel.value = "";
  }

  $("runs-select").addEventListener("change", (e) => {
    const id = e.target.value;
    if (id) loadJob(id);
    else showUpload();
  });

  // ---------------------------------------------------------------- upload card
  const dropzone = $("dropzone");
  $("choose-files").addEventListener("click", () => $("file-input").click());
  $("choose-folder").addEventListener("click", () => $("folder-input").click());
  $("file-input").addEventListener("change", (e) => {
    addFiles(Array.from(e.target.files || []), "");
    e.target.value = "";
  });
  $("folder-input").addEventListener("change", (e) => {
    const files = Array.from(e.target.files || []);
    const rel = files.length && files[0].webkitRelativePath ? files[0].webkitRelativePath.split("/")[0] : "";
    addFiles(files, rel);
    e.target.value = "";
  });
  $("clear-files").addEventListener("click", () => {
    S.files = [];
    S.fileKeys.clear();
    S.label = "";
    $("upload-rejected").hidden = true;
    $("upload-rejected").textContent = "";
    $("upload-error").hidden = true;
    $("upload-status").textContent = "";
    updateUploadCard();
    $("choose-files").focus();
  });

  // keep a stray drop outside the zone from navigating away
  window.addEventListener("dragover", (e) => e.preventDefault());
  window.addEventListener("drop", (e) => e.preventDefault());
  let dragDepth = 0;
  dropzone.addEventListener("dragenter", (e) => {
    e.preventDefault();
    if (S.uploading) return;
    dragDepth++;
    dropzone.classList.add("is-over");
  });
  dropzone.addEventListener("dragover", (e) => {
    e.preventDefault();
    if (e.dataTransfer) e.dataTransfer.dropEffect = S.uploading ? "none" : "copy";
  });
  dropzone.addEventListener("dragleave", () => {
    dragDepth = Math.max(0, dragDepth - 1);
    if (!dragDepth) dropzone.classList.remove("is-over");
  });
  dropzone.addEventListener("drop", (e) => {
    e.preventDefault();
    dragDepth = 0;
    dropzone.classList.remove("is-over");
    if (S.uploading || !e.dataTransfer) return;
    // entries must be read synchronously inside the drop handler
    const entries = [];
    const loose = [];
    const items = e.dataTransfer.items ? Array.from(e.dataTransfer.items) : [];
    for (const it of items) {
      if (it.kind !== "file") continue;
      const entry = typeof it.webkitGetAsEntry === "function" ? it.webkitGetAsEntry() : null;
      if (entry) entries.push(entry);
      else {
        const f = it.getAsFile();
        if (f) loose.push(f);
      }
    }
    if (!items.length) loose.push(...Array.from(e.dataTransfer.files || []));
    const dir = entries.find((x) => x.isDirectory);
    collectEntries(entries).then((files) => addFiles(loose.concat(files), dir ? dir.name : ""));
  });

  async function collectEntries(entries) {
    const out = [];
    async function walk(entry) {
      if (entry.isFile) {
        if (!/\.json$/i.test(entry.name)) return;
        try {
          out.push(await new Promise((res, rej) => entry.file(res, rej)));
        } catch (e) { /* unreadable entry: skip */ }
      } else if (entry.isDirectory) {
        const reader = entry.createReader();
        for (;;) {
          let batch;
          try { batch = await new Promise((res, rej) => reader.readEntries(res, rej)); } catch (e) { break; }
          if (!batch.length) break;
          for (const child of batch) await walk(child);
        }
      }
    }
    for (const en of entries) await walk(en);
    return out;
  }

  function addFiles(list, label) {
    let added = 0;
    let dup = 0;
    for (const f of list) {
      if (!f || !/\.json$/i.test(f.name)) continue;
      const key = (f.webkitRelativePath || f.name) + "|" + f.size + "|" + f.lastModified;
      if (S.fileKeys.has(key)) { dup++; continue; }
      S.fileKeys.add(key);
      S.files.push(f);
      added++;
    }
    if (label && !S.label) S.label = label;
    S.files.sort((a, b) => (a.name < b.name ? -1 : a.name > b.name ? 1 : 0));
    $("upload-error").hidden = true;
    if (!added && dup) showUploadNote(plural(dup, "file is", "files are") + " already added. Nothing new to add.");
    else if (!added && list.length) showUploadError("No .json files found. Choose .json input files or a folder that contains them.");
    updateUploadCard();
  }

  function showUploadError(msg) {
    const p = $("upload-error");
    p.classList.remove("is-note");
    p.textContent = "✕ " + msg;
    p.hidden = false;
  }

  function showUploadNote(msg) {
    const p = $("upload-error");
    p.classList.add("is-note");
    p.textContent = msg;
    p.hidden = false;
  }

  function getParams() {
    const cpu = S.config && isNum(S.config.cpu) ? Math.max(1, Math.floor(S.config.cpu)) : 64;
    const t = document.querySelector('#time-segmented input:checked');
    const time = t ? Number(t.value) : 15;
    const rd = (id, def) => {
      const v = Math.round(Number($(id).value));
      return Number.isFinite(v) ? clamp(v, 1, cpu) : def;
    };
    return { time, jobs: rd("jobs-input", 1), threads: rd("threads-input", 1) };
  }

  function updateUploadCard() {
    const n = S.files.length;
    const bytes = S.files.reduce((a, f) => a + f.size, 0);
    $("file-summary").hidden = n === 0;
    $("file-summary-text").textContent = plural(n, "file", "files") + " · " + fmtBytes(bytes);
    const p = getParams();
    const est = $("estimate-text");
    if (!n) est.textContent = "Add files to estimate the run time.";
    else {
      const s = Math.ceil(n / p.jobs) * (p.time + 1);
      const when = s < 90 ? Math.round(s) + " s" : NF0.format(Math.round(s / 60)) + " min";
      est.textContent = "About " + when + " for " + plural(n, "file", "files");
    }
    const solverOk = !S.config || S.config.solver_found !== false;
    $("run-button").disabled = S.uploading || n === 0 || !solverOk;
    for (const id of ["choose-files", "choose-folder", "clear-files", "jobs-input", "threads-input"]) $(id).disabled = S.uploading;
    for (const r of document.querySelectorAll('#time-segmented input')) r.disabled = S.uploading;
  }
  for (const id of ["jobs-input", "threads-input"]) {
    $(id).addEventListener("input", updateUploadCard);
    $(id).addEventListener("change", () => {
      const p = getParams();
      $("jobs-input").value = String(p.jobs);
      $("threads-input").value = String(p.threads);
      updateUploadCard();
    });
  }
  $("time-segmented").addEventListener("change", updateUploadCard);

  function addRejected(listEl, items) {
    for (const r of items) {
      if (!r) continue;
      const li = el("li");
      li.appendChild(el("span", "icon-red", "✕"));
      li.lastChild.setAttribute("aria-hidden", "true");
      li.appendChild(el("span", null, String(r.name) + " — " + String(r.reason)));
      listEl.appendChild(li);
    }
    listEl.hidden = !listEl.children.length;
  }

  $("run-button").addEventListener("click", runSolver);

  async function runSolver() {
    if (S.uploading || !S.files.length) return;
    const files = S.files.slice();
    const params = getParams();
    const label = (S.label || "upload").replace(/[^A-Za-z0-9._-]+/g, "-").replace(/^-+|-+$/g, "").slice(0, 40) || "upload";
    const status = $("upload-status");
    const rejList = $("upload-rejected");
    rejList.textContent = "";
    rejList.hidden = true;
    $("upload-error").hidden = true;
    S.uploading = true;
    updateUploadCard();
    status.textContent = "Creating run…";
    let id;
    try {
      const r = await api("/api/jobs", { method: "POST", body: Object.assign({ label }, params) });
      id = r.id;
      if (typeof id !== "string") throw new ApiError("The server returned no run id. Reload the page and try again.", 500);
    } catch (e) {
      S.uploading = false;
      status.textContent = "";
      showUploadError(e.message);
      updateUploadCard();
      return;
    }
    let accepted = 0;
    let sent = 0;
    const total = files.length;
    status.textContent = "Uploading… 0 / " + fmtInt(total);
    try {
      let i = 0;
      while (i < total) {
        // batches of 50 files, capped at ~32 MB per request (server limit is 64 MB)
        const batch = [];
        let size = 0;
        while (i < total && batch.length < 50 && (batch.length === 0 || size + files[i].size < 32 * 1024 * 1024)) {
          size += files[i].size;
          batch.push(files[i++]);
        }
        const payload = [];
        const localRejects = [];
        await Promise.all(batch.map(async (f) => {
          try { payload.push({ name: f.name, content: await f.text() }); }
          catch (e) { localRejects.push({ name: f.name, reason: "could not read the file" }); }
        }));
        if (payload.length) {
          const r = await api("/api/jobs/" + enc(id) + "/files", { method: "POST", body: { files: payload } });
          accepted += Array.isArray(r.accepted) ? r.accepted.length : 0;
          if (Array.isArray(r.rejected)) addRejected(rejList, r.rejected);
        }
        addRejected(rejList, localRejects);
        sent += batch.length;
        status.textContent = "Uploading… " + fmtInt(sent) + " / " + fmtInt(total);
      }
      if (!accepted) {
        throw new ApiError("No files were accepted. Each file needs numeric L and W and a non-empty pieces list.", 400);
      }
      status.textContent = "Starting…";
      await api("/api/jobs/" + enc(id) + "/start", { method: "POST" });
    } catch (e) {
      S.uploading = false;
      status.textContent = "";
      showUploadError(e.message);
      updateUploadCard();
      return;
    }
    S.uploading = false;
    S.files = [];
    S.fileKeys.clear();
    S.label = "";
    status.textContent = "";
    rejList.textContent = "";
    rejList.hidden = true;
    updateUploadCard();
    await loadJob(id);
    loadRuns();
  }

  // ---------------------------------------------------------------- job loading / polling
  function showUpload() {
    stopPolling();
    S.jobId = null;
    S.job = null;
    $("job-view").hidden = true;
    $("upload-card").hidden = false;
    $("runs-select").value = "";
    if (location.hash) history.replaceState(null, "", location.pathname + location.search);
  }

  function stopPolling() {
    S.pollGen++;
    clearTimeout(S.pollTimer);
    S.pollTimer = 0;
  }

  function resetJobView() {
    S.rows.clear();
    S.sorted = [];
    S.visible = [];
    S.selectedFile = null;
    S.eventTopKey = null;
    S.workerEls = [];
    $("results-body").textContent = "";
    $("events").textContent = "";
    $("workers").textContent = "";
    $("job-error").hidden = true;
    $("job-rejected").hidden = true;
    $("search-input").value = "";
    S.search = "";
    setFilter("all", false);
  }

  async function loadJob(id) {
    stopPolling();
    resetJobView();
    S.jobId = id;
    S.job = null;
    history.replaceState(null, "", "#job=" + enc(id));
    $("upload-card").hidden = true;
    $("job-view").hidden = false;
    setText($("progress-label"), "Loading run…");
    $("progress-job-id").textContent = id;
    $("stop-run").hidden = true;
    $("new-run").hidden = false;
    const sel = $("runs-select");
    sel.value = id;
    if (sel.value !== id) sel.value = "";
    await poll(S.pollGen);
  }

  async function poll(gen) {
    if (gen !== S.pollGen || !S.jobId) return;
    const id = S.jobId;
    let job;
    try {
      job = await api("/api/jobs/" + enc(id));
    } catch (e) {
      if (gen !== S.pollGen) return;
      if (e.status === 404) {
        const p = $("job-error");
        p.textContent = "✕ " + e.message;
        p.hidden = false;
        setText($("progress-label"), "Run Not Found");
        return;
      }
      S.pollTimer = setTimeout(() => poll(gen), 2000);
      return;
    }
    if (gen !== S.pollGen || id !== S.jobId) return;
    const wasActive = S.job ? ACTIVE_STATES.has(S.job.state) : true;
    S.job = job;
    try { render(job); } catch (e) { console.warn("render failed", e); }
    if (ACTIVE_STATES.has(job.state)) {
      S.pollTimer = setTimeout(() => poll(gen), 1000);
    } else if (wasActive) {
      loadRuns();
    }
  }

  function render(job) {
    renderProgress(job);
    renderStats(job);
    renderPipeline(job);
    renderWorkers(Array.isArray(job.workers) ? job.workers : []);
    renderEvents(Array.isArray(job.events) ? job.events : []);
    updateRows(Array.isArray(job.rows) ? job.rows : []);
    renderRejected(Array.isArray(job.rejected) ? job.rejected : []);
  }

  // ---------------------------------------------------------------- progress
  function renderProgress(job) {
    const pl = job.pipeline || {};
    const sm = job.summary || {};
    const total = isNum(pl.uploaded) && pl.uploaded > 0 ? pl.uploaded : (Array.isArray(job.rows) ? job.rows.length : 0);
    const done = isNum(sm.files_done) ? sm.files_done
      : (pl.valid || 0) + (pl.invalid || 0) + (pl.error || 0);
    let label;
    switch (job.state) {
      case "uploading": label = "Uploading… " + plural(total, "file", "files"); break;
      case "running":
        label = "Solving… " + fmtInt(done) + " / " + fmtInt(total) + " files";
        if (isNum(sm.eta_s) && done < total) label += " · about " + fmtDuration(sm.eta_s) + " left";
        break;
      case "cancelling": label = "Stopping… " + fmtInt(done) + " / " + fmtInt(total) + " files"; break;
      case "done": {
        const dur = isNum(job.finished) && isNum(job.started) ? job.finished - job.started : NaN;
        label = "Done · " + plural(total, "file", "files") + (isNum(dur) ? " in " + fmtDuration(dur) : "");
        break;
      }
      case "cancelled": label = "Cancelled"; break;
      case "interrupted": label = "Interrupted"; break;
      default: label = String(job.state || "");
    }
    setText($("progress-label"), label);
    setText($("progress-job-id"), String(job.id || S.jobId || ""));
    const pct = total > 0 ? clamp((done / total) * 100, 0, 100) : (job.state === "done" ? 100 : 0);
    $("progress-fill").style.width = pct.toFixed(2) + "%";
    $("progress-bar").setAttribute("aria-valuenow", String(Math.round(pct)));
    const active = ACTIVE_STATES.has(job.state);
    const stop = $("stop-run");
    stop.hidden = !active;
    stop.disabled = job.state === "cancelling";
    $("new-run").hidden = active;
    const dl = $("download-results");
    if (done > 0) {
      dl.href = "/api/jobs/" + enc(job.id || S.jobId) + "/download";
      dl.setAttribute("download", "");
      dl.removeAttribute("aria-disabled");
    } else {
      dl.removeAttribute("href");
      dl.setAttribute("aria-disabled", "true");
    }
  }

  $("download-results").addEventListener("click", (e) => {
    if (e.currentTarget.getAttribute("aria-disabled") === "true") e.preventDefault();
  });
  $("download-results").addEventListener("keydown", (e) => {
    if (e.key === " " && e.currentTarget.getAttribute("aria-disabled") !== "true") { e.preventDefault(); e.currentTarget.click(); }
  });

  $("stop-run").addEventListener("click", async () => {
    if (!S.jobId) return;
    const btn = $("stop-run");
    btn.disabled = true;
    try {
      await api("/api/jobs/" + enc(S.jobId) + "/cancel", { method: "POST" });
      $("job-error").hidden = true;
    } catch (e) {
      const p = $("job-error");
      p.textContent = "✕ " + e.message;
      p.hidden = false;
      btn.disabled = false;
    }
    stopPolling();
    poll(S.pollGen);
  });
  $("new-run").addEventListener("click", () => {
    showUpload();
    $("choose-files").focus();
  });

  function renderRejected(list) {
    const box = $("job-rejected");
    if (!list.length) { box.hidden = true; return; }
    const ul = $("job-rejected-list");
    if (ul.children.length !== list.length) {
      ul.textContent = "";
      addRejected(ul, list);
    }
    setText($("job-rejected-summary"), plural(list.length, "Rejected File", "Rejected Files"));
    box.hidden = false;
  }

  // ---------------------------------------------------------------- stats
  function renderStats(job) {
    const sm = job.summary || {};
    const pl = job.pipeline || {};
    const done = isNum(sm.files_done) ? sm.files_done : 0;
    setText($("stat-valid"), fmtInt(isNum(sm.valid) ? sm.valid : pl.valid) + " / " + fmtInt(done));
    const inval = pl.invalid || 0, err = pl.error || 0;
    const note = $("stat-valid-note");
    const parts = [];
    if (inval) parts.push(fmtInt(inval) + " invalid");
    if (err) parts.push(plural(err, "error", "errors"));
    note.hidden = !parts.length;
    setText(note, parts.length ? "✕ " + parts.join(" · ") : "");
    setText($("stat-total"), fmtInt(sm.n_total));
    setText($("stat-mean"), fmt2(sm.n_mean));
    setText($("stat-util"), fmtPct(sm.util_mean));
    setText($("stat-ratio"), fmt3(sm.n_over_ub_gap_mean));
    setText($("stat-time"), fmtSec(sm.time_mean));
  }

  // ---------------------------------------------------------------- pipeline
  function renderPipeline(job) {
    const pl = job.pipeline || {};
    const n = (k) => (isNum(pl[k]) ? pl[k] : 0);
    setText($("pipe-uploaded"), fmtInt(n("uploaded")));
    const rej = $("pipe-rejected");
    rej.hidden = !n("rejected");
    setText(rej, fmtInt(n("rejected")) + " rejected");
    setText($("pipe-queued"), fmtInt(n("queued")));
    setText($("pipe-solving"), fmtInt(n("solving")));
    setText($("pipe-checking"), fmtInt(n("checking")));
    setText($("pipe-done"), fmtInt(n("valid") + n("invalid") + n("error") + n("cancelled")));
    setText($("pipe-valid"), fmtInt(n("valid")));
    setText($("pipe-bad"), fmtInt(n("invalid") + n("error")));
    setText($("pipe-cancelled"), fmtInt(n("cancelled")));
    $("pipe-cancelled-wrap").hidden = !n("cancelled");
    const running = n("solving") > 0;
    $("stage-solver").classList.toggle("is-active", running);
    $("pipe-solving-note").hidden = !running;
  }

  // ---------------------------------------------------------------- workers
  function stageText(w) {
    const ph = w.phase;
    if (ph === "setup" || ph === "phase1" || !ph) return "Phase 1 · trying 16 variants…";
    if (ph === "phase1-done") return "Phase 1 · n0 " + fmtInt(w.n0) + " · starting Phase 2…";
    if (ph === "phase2") {
      let s = "Phase 2 · n0 " + fmtInt(w.n0) + " → n " + fmtInt(w.n);
      if (isNum(w.trying)) {
        s += " · trying " + fmtInt(w.trying);
        if (isNum(w.strip_len)) s += " (strip " + fmtInt(w.strip_len) + " mm)";
      }
      return s;
    }
    if (ph === "checking") return "Checking…";
    return String(ph);
  }

  function buildWorkers(count) {
    const box = $("workers");
    box.textContent = "";
    S.workerEls = [];
    for (let i = 0; i < count; i++) {
      const b = el("button", "worker");
      b.type = "button";
      const head = el("div", "worker-head");
      const name = el("span", "worker-name");
      const pid = el("span", "worker-pid");
      head.append(name, pid);
      const idleEl = el("span", "worker-idle", "Idle");
      const file = el("span", "worker-file");
      const stage = el("span", "worker-stage");
      const track = el("div", "worker-track");
      track.setAttribute("aria-hidden", "true");
      const fill = el("div", "worker-fill");
      track.appendChild(fill);
      const time = el("span", "worker-time");
      b.append(head, idleEl, file, stage, track, time);
      b.addEventListener("click", () => {
        const f = b.dataset.file;
        if (!f) return;
        const row = S.rows.get(f);
        if (row && !LIVE_STATUSES.has(row.data.status)) openLayout(f, b);
        else openLog(f, b);
      });
      box.appendChild(b);
      S.workerEls.push({ b, name, pid, idleEl, file, stage, track, fill, time });
    }
  }

  function renderWorkers(workers) {
    if (S.workerEls.length !== workers.length) buildWorkers(workers.length);
    workers.forEach((w, i) => {
      const x = S.workerEls[i];
      setText(x.name, "Worker " + (isNum(w.slot) ? w.slot : i + 1));
      const busy = typeof w.file === "string" && w.file !== "";
      x.b.disabled = !busy;
      x.idleEl.hidden = busy;
      x.file.hidden = x.stage.hidden = x.track.hidden = x.time.hidden = x.pid.hidden = !busy;
      if (!busy) { delete x.b.dataset.file; return; }
      x.b.dataset.file = w.file;
      setText(x.pid, isNum(w.pid) ? "pid " + w.pid : "");
      setText(x.file, w.file);
      setText(x.stage, stageText(w));
      const lim = isNum(w.limit) && w.limit > 0 ? w.limit : 0;
      const el2 = isNum(w.elapsed) ? w.elapsed : 0;
      x.fill.style.width = (lim ? clamp(el2 / lim, 0, 1) * 100 : 0).toFixed(1) + "%";
      setText(x.time, fmt1(el2) + " / " + (lim ? fmtInt(lim) : DASH) + " s");
    });
  }

  // ---------------------------------------------------------------- events
  const evKey = (ev) => ev.t + "|" + ev.level + "|" + ev.file + "|" + ev.text;
  function eventRow(ev) {
    const li = el("li");
    const hasFile = typeof ev.file === "string" && ev.file !== "";
    const row = el(hasFile ? "button" : "div", "event");
    if (hasFile) {
      row.type = "button";
      row.addEventListener("click", () => openLog(ev.file, row));
    }
    const text = String(ev.text == null ? "" : ev.text);
    let lv = ev.level;
    if (lv !== "error" && /\binvalid\b/i.test(text) && !/\b0 invalid\b/i.test(text)) lv = "error";
    const icon = lv === "error" ? "✕" : lv === "gain" ? "↑" : lv === "warn" ? "!" : "";
    row.classList.add("lv-" + (lv === "error" || lv === "gain" || lv === "warn" ? lv : "info"));
    const ic = el("span", "event-icon", icon);
    ic.setAttribute("aria-hidden", "true");
    if (icon) {
      const sr = el("span", "sr-only", lv === "error" ? "Error: " : lv === "warn" ? "Warning: " : "Gain: ");
      row.append(el("span", "event-time", fmtClock(ev.t)), ic, sr);
    } else {
      row.append(el("span", "event-time", fmtClock(ev.t)), ic);
    }
    if (hasFile) row.appendChild(el("span", "event-file", ev.file));
    row.appendChild(el("span", "event-text", text));
    li.appendChild(row);
    return li;
  }
  function renderEvents(events) {
    const ul = $("events");
    $("events-empty").hidden = events.length > 0;
    if (!events.length) {
      ul.textContent = "";
      S.eventTopKey = null;
      return;
    }
    const top = S.eventTopKey;
    const fresh = [];
    for (const ev of events) {
      if (evKey(ev) === top) break;
      fresh.push(ev);
    }
    if (top === null || fresh.length === events.length) {
      ul.textContent = "";
      const frag = document.createDocumentFragment();
      for (const ev of events.slice(0, 200)) frag.appendChild(eventRow(ev));
      ul.appendChild(frag);
    } else if (fresh.length) {
      const before = ul.scrollHeight;
      const frag = document.createDocumentFragment();
      for (const ev of fresh) frag.appendChild(eventRow(ev));
      ul.insertBefore(frag, ul.firstChild);
      if (ul.scrollTop > 0) ul.scrollTop += ul.scrollHeight - before;
    }
    const max = Math.min(200, events.length);
    while (ul.children.length > max) ul.removeChild(ul.lastChild);
    S.eventTopKey = evKey(events[0]);
  }

  // ---------------------------------------------------------------- results table
  const COLS = [
    { key: "file", cls: "file", fmt: (r) => String(r.file) },
    { key: "n", cls: "num", fmt: (r) => fmtInt(r.n) },
    { key: "n0", cls: "num", fmt: (r) => fmtInt(r.n0) },
    { key: "ub_gap", cls: "num", fmt: (r) => fmtInt(r.ub_gap) },
    { key: "n_over_ub_gap", cls: "num", fmt: (r) => fmt3(r.n_over_ub_gap) },
    { key: "utilization", cls: "num", fmt: (r) => fmtPct(r.utilization) },
    { key: "WA", cls: "num", fmt: (r) => fmtM2(r.WA) },
    { key: "time_s", cls: "num", fmt: (r) => fmtSec(r.time_s) },
  ];
  const tbody = $("results-body");

  function createRow(r) {
    const tr = document.createElement("tr");
    tr.tabIndex = 0;
    tr.dataset.file = r.file;
    const cells = COLS.map((c) => {
      const td = el("td", c.cls);
      tr.appendChild(td);
      return td;
    });
    const stTd = el("td");
    const st = el("span", "status");
    const stIcon = el("span", "status-icon");
    stIcon.setAttribute("aria-hidden", "true");
    const stText = el("span");
    st.append(stIcon, stText);
    stTd.appendChild(st);
    tr.appendChild(stTd);
    return { tr, cells, st, stIcon, stText, stTd, data: {}, texts: [], status: null, hidden: false };
  }

  function patchRow(e, r) {
    COLS.forEach((c, i) => {
      const t = c.fmt(r);
      if (e.texts[i] !== t) {
        e.texts[i] = t;
        e.cells[i].textContent = t;
        if (i === 0) e.cells[0].title = t;
      }
    });
    const status = STATUS[r.status] ? r.status : "queued";
    if (e.status !== status) {
      e.status = status;
      e.st.className = "status st-" + status;
      e.stIcon.textContent = STATUS[status].icon;
      e.stText.textContent = STATUS[status].text;
    }
    const tip = r.first_error ? String(r.first_error) : "";
    if ((e.data.first_error || "") !== tip) {
      if (tip) e.stTd.title = tip; else e.stTd.removeAttribute("title");
    }
    e.data = r;
  }

  function sortValue(e, key) {
    const r = e.data;
    if (key === "status") return STATUS_RANK[e.status] ?? 9;
    if (key === "file") return r.file;
    const v = r[key];
    return isNum(v) ? v : null;
  }

  function compareEntries(a, b) {
    const k = S.sortKey;
    const va = sortValue(a, k), vb = sortValue(b, k);
    let c = 0;
    if (k === "file") c = va < vb ? -1 : va > vb ? 1 : 0;
    else if (va === null && vb === null) c = 0;
    else if (va === null) return 1;         // empty values always last
    else if (vb === null) return -1;
    else c = va - vb;
    if (c === 0 && k !== "file") c = a.data.file < b.data.file ? -1 : a.data.file > b.data.file ? 1 : 0;
    return c * S.sortDir;
  }

  function rowVisible(e) {
    if (S.filter === "invalid" && e.status !== "invalid" && e.status !== "error") return false;
    if (S.filter === "running" && e.status !== "solving" && e.status !== "checking") return false;
    if (S.search && !String(e.data.file).toLowerCase().includes(S.search)) return false;
    return true;
  }

  function updateRows(rows) {
    const finishedNow = [];
    for (const r of rows) {
      if (!r || typeof r.file !== "string") continue;
      let e = S.rows.get(r.file);
      if (!e) {
        e = createRow(r);
        S.rows.set(r.file, e);
      }
      const prev = e.status;
      patchRow(e, r);
      if (prev && LIVE_STATUSES.has(prev) && !LIVE_STATUSES.has(e.status)) finishedNow.push(r.file);
    }
    reconcileTable();
    updateTabCounts();
    if (layout.open && layout.file && finishedNow.includes(layout.file)) openLayout(layout.file, null, true);
  }

  function reconcileTable() {
    S.sorted = Array.from(S.rows.values()).sort(compareEntries);
    const vis = [];
    let idx = 0;
    for (const e of S.sorted) {
      const show = rowVisible(e);
      if (e.tr.hidden === show) e.tr.hidden = !show;
      if (show) vis.push(e.data.file);
      const cur = tbody.children[idx];
      if (cur !== e.tr) tbody.insertBefore(e.tr, cur || null);
      idx++;
    }
    S.visible = vis;
    $("table-empty").hidden = vis.length > 0 || S.rows.size === 0;
    markSelected();
  }

  function markSelected() {
    for (const e of S.rows.values()) {
      const sel = e.data.file === S.selectedFile;
      if (sel !== e.tr.classList.contains("is-selected")) {
        e.tr.classList.toggle("is-selected", sel);
        if (sel) e.tr.setAttribute("aria-current", "true"); else e.tr.removeAttribute("aria-current");
      }
    }
  }

  function updateTabCounts() {
    let inval = 0, run = 0;
    for (const e of S.rows.values()) {
      if (e.status === "invalid" || e.status === "error") inval++;
      else if (e.status === "solving" || e.status === "checking") run++;
    }
    setText($("tab-all"), "All (" + fmtInt(S.rows.size) + ")");
    setText($("tab-invalid"), "Invalid (" + fmtInt(inval) + ")");
    setText($("tab-running"), "Running (" + fmtInt(run) + ")");
  }

  tbody.addEventListener("click", (e) => {
    const tr = e.target.closest("tr");
    if (tr && tr.dataset.file) openLayout(tr.dataset.file, tr);
  });
  tbody.addEventListener("keydown", (e) => {
    const tr = e.target.closest("tr");
    if (!tr || e.target !== tr) return;
    if (e.key === "Enter") { e.preventDefault(); openLayout(tr.dataset.file, tr); }
    else if (e.key === "ArrowDown" || e.key === "ArrowUp") {
      e.preventDefault();
      const i = S.visible.indexOf(tr.dataset.file);
      const next = S.visible[i + (e.key === "ArrowDown" ? 1 : -1)];
      const ne = next && S.rows.get(next);
      if (ne) ne.tr.focus();
    }
  });

  // sorting
  for (const th of document.querySelectorAll("#results-table th")) {
    th.querySelector("button").addEventListener("click", () => {
      const k = th.dataset.key;
      if (S.sortKey === k) S.sortDir = -S.sortDir;
      else { S.sortKey = k; S.sortDir = 1; }
      for (const h of document.querySelectorAll("#results-table th")) {
        const on = h.dataset.key === S.sortKey;
        h.querySelector(".sort-ind").textContent = on ? (S.sortDir > 0 ? "▲" : "▼") : "";
        if (on) h.setAttribute("aria-sort", S.sortDir > 0 ? "ascending" : "descending");
        else h.removeAttribute("aria-sort");
      }
      reconcileTable();
    });
  }

  // tabs (filter)
  function setFilter(f, focus) {
    S.filter = f;
    for (const t of document.querySelectorAll("#result-tabs .tab")) {
      const on = t.dataset.filter === f;
      t.setAttribute("aria-selected", on ? "true" : "false");
      t.tabIndex = on ? 0 : -1;
      if (on) {
        $("results-scroll").setAttribute("aria-labelledby", t.id);
        if (focus) t.focus();
      }
    }
    reconcileTable();
  }
  function wireTabs(list, onSelect) {
    const tabs = Array.from(list.querySelectorAll(".tab"));
    list.addEventListener("click", (e) => {
      const t = e.target.closest(".tab");
      if (t) onSelect(t, false);
    });
    list.addEventListener("keydown", (e) => {
      const i = tabs.indexOf(document.activeElement);
      if (i < 0) return;
      let j = -1;
      if (e.key === "ArrowRight") j = (i + 1) % tabs.length;
      else if (e.key === "ArrowLeft") j = (i - 1 + tabs.length) % tabs.length;
      else if (e.key === "Home") j = 0;
      else if (e.key === "End") j = tabs.length - 1;
      if (j >= 0) { e.preventDefault(); e.stopPropagation(); onSelect(tabs[j], true); }
    });
  }
  wireTabs($("result-tabs"), (t, focus) => setFilter(t.dataset.filter, focus));

  let searchTimer = 0;
  $("search-input").addEventListener("input", (e) => {
    clearTimeout(searchTimer);
    searchTimer = setTimeout(() => {
      S.search = e.target.value.trim().toLowerCase();
      reconcileTable();
    }, 80);
  });

  // ---------------------------------------------------------------- dialogs (shared shell)
  const FOCUSABLE = 'button:not([disabled]), [href], input:not([disabled]), select:not([disabled]), [tabindex]:not([tabindex="-1"])';
  function openDialog(dlg, opener) {
    if (!dlg.open) {
      dlg._opener = opener || document.activeElement;
      dlg.showModal();
    }
  }
  function trapFocus(dlg) {
    dlg.addEventListener("keydown", (e) => {
      if (e.key !== "Tab") return;
      const items = Array.from(dlg.querySelectorAll(FOCUSABLE)).filter((x) => x.getClientRects().length > 0);
      if (!items.length) return;
      const first = items[0], last = items[items.length - 1];
      if (e.shiftKey && (document.activeElement === first || !dlg.contains(document.activeElement))) { e.preventDefault(); last.focus(); }
      else if (!e.shiftKey && document.activeElement === last) { e.preventDefault(); first.focus(); }
    });
  }
  function restoreFocus(dlg, preferred) {
    const target = preferred && preferred.isConnected && preferred.getClientRects().length ? preferred : dlg._opener;
    dlg._opener = null;
    if (target && target.isConnected && typeof target.focus === "function") {
      try { target.focus(); } catch (e) { /* ignore */ }
    }
  }
  function copyFallback(text, host) {
    const ta = document.createElement("textarea");
    ta.value = text;
    ta.setAttribute("readonly", "");
    ta.className = "sr-only";
    (host || document.body).appendChild(ta);
    ta.select();
    let ok = false;
    try { ok = document.execCommand("copy"); } catch (e) { ok = false; }
    ta.remove();
    return ok;
  }
  async function copyText(text, host) {
    if (navigator.clipboard && window.isSecureContext) {
      try {
        const done = await Promise.race([
          navigator.clipboard.writeText(text).then(() => true),
          new Promise((res) => setTimeout(() => res(false), 1000)),
        ]);
        if (done) return true;
      } catch (e) { /* fall through */ }
    }
    return copyFallback(text, host);
  }

  // ---------------------------------------------------------------- layout dialog
  const layoutDlg = $("layout-dialog");
  const svg = $("sheet-svg");
  const wrap = $("sheet-wrap");
  const tooltip = $("sheet-tooltip");
  trapFocus(layoutDlg);

  const layout = {
    open: false, file: null, token: 0,
    raw: { input: "", output: "" },
    sheet: null,      // built sheet state
    view: { x: 0, y: 0, w: 1, h: 1, k: 1, fitted: true },
    hover: null,      // {kind, i|pid}
    pinned: null,
    hoverTimer: 0,
    json: { input: null, output: null },
  };

  function rowOrder() {
    if (layout.file && S.visible.includes(layout.file)) return S.visible;
    return S.sorted.map((e) => e.data.file);
  }
  function updatePrevNext() {
    const order = rowOrder();
    const i = order.indexOf(layout.file);
    $("layout-prev").disabled = i <= 0;
    $("layout-next").disabled = i < 0 || i >= order.length - 1;
  }
  function stepFile(d) {
    const order = rowOrder();
    const i = order.indexOf(layout.file);
    const f = order[i + d];
    if (i >= 0 && f) openLayout(f, null);
  }
  $("layout-prev").addEventListener("click", () => stepFile(-1));
  $("layout-next").addEventListener("click", () => stepFile(1));
  $("layout-fit").addEventListener("click", () => fitView());
  $("layout-log").addEventListener("click", (e) => { if (layout.file) openLog(layout.file, e.currentTarget); });
  $("layout-close").addEventListener("click", () => layoutDlg.close());
  layoutDlg.addEventListener("close", () => {
    layout.open = false;
    layout.token++;
    clearTimeout(layout.hoverTimer);
    tooltip.hidden = true;
    const row = layout.file && S.rows.get(layout.file);
    const opener = layoutDlg._opener;
    const preferRow = opener && opener.tagName === "TR" && row && !row.tr.hidden ? row.tr : null;
    restoreFocus(layoutDlg, preferRow);
  });
  document.addEventListener("keydown", (e) => {
    if (!layout.open || logDlg.open) return;
    if (e.key !== "ArrowLeft" && e.key !== "ArrowRight") return;
    const t = e.target;
    if (t && (t.tagName === "INPUT" || t.tagName === "TEXTAREA" || t.tagName === "SELECT" || t.closest && t.closest('[role="tablist"]'))) return;
    if (e.altKey || e.ctrlKey || e.metaKey) return;
    e.preventDefault();
    stepFile(e.key === "ArrowLeft" ? -1 : 1);
  });

  // narrow layout: Input / Output tabs
  wireTabs($("pane-tabs"), (t, focus) => {
    $("layout-body").dataset.pane = t.dataset.pane;
    for (const x of document.querySelectorAll("#pane-tabs .tab")) {
      const on = x === t;
      x.setAttribute("aria-selected", on ? "true" : "false");
      x.tabIndex = on ? 0 : -1;
    }
    if (focus) t.focus();
  });

  function setMeta(parts, status) {
    const meta = $("layout-meta");
    meta.textContent = "";
    meta.appendChild(document.createTextNode(parts.join(" · ")));
    if (status) {
      if (parts.length) meta.appendChild(document.createTextNode(" · "));
      meta.appendChild(el("span", status.cls, status.text));
    }
  }

  async function openLayout(file, opener, refresh) {
    if (!S.jobId) return;
    layout.file = file;
    const token = ++layout.token;
    S.selectedFile = file;
    markSelected();
    $("layout-title").textContent = file;
    updatePrevNext();
    if (!refresh) {
      setMeta(["Loading…"], null);
      clearSheet("Loading layout…");
      layout.check = null;
      layout.out = null;
      renderErrors();
      clearJson();
    }
    layout.open = true;
    openDialog(layoutDlg, opener);
    let text, data;
    try {
      text = await api("/api/jobs/" + enc(S.jobId) + "/files/" + enc(file), { as: "text" });
      data = JSON.parse(text);
    } catch (e) {
      if (token !== layout.token) return;
      setMeta([], { cls: "text-red", text: "✕ " + (e.message || "Could not load the layout.") });
      clearSheet("Could not load this file. " + (e.message || ""));
      layout.check = null;
      layout.out = null;
      renderErrors();
      return;
    }
    if (token !== layout.token) return;
    let tree = null;
    try { tree = parseRaw(text); } catch (e) { tree = null; }
    const rawOf = (key) => {
      if (!tree || tree.t !== "o") return null;
      const ent = tree.entries.find(([k]) => k.raw === '"' + key + '"');
      return ent ? ent[1] : null;
    };
    const inNode = rawOf("input"), outNode = rawOf("output");
    layout.raw.input = inNode ? text.slice(inNode.s, inNode.e) : JSON.stringify(data.input);
    layout.raw.output = outNode && outNode.t !== "l" ? text.slice(outNode.s, outNode.e) : "";

    const inp = data.input || {};
    const out = data.output && typeof data.output === "object" ? data.output : null;
    const check = data.check || {};
    const row = S.rows.get(file);
    const used = isNum(data.used_length) ? data.used_length : null;
    const parts = [];
    if (out) {
      parts.push("n " + fmtInt(check.n));
      parts.push("Phase 1 " + fmtInt(row ? row.data.n0 : null));
      parts.push("Fabric Use " + fmtPct(check.utilization));
      parts.push("Used Length " + (used === null ? DASH : fmtInt(used) + " mm"));
      setMeta(parts, check.valid ? { cls: "text-green", text: "✓ Valid" } : { cls: "text-red", text: "✕ Invalid" });
    } else {
      const st = row ? STATUS[row.status] : null;
      setMeta(["No output yet"], st ? { cls: "st-" + row.status, text: (st.icon ? st.icon + " " : "") + st.text } : null);
    }
    layout.pinned = null;
    layout.hover = null;
    layout.check = check;
    layout.out = out;
    buildSheet(inp, out, Array.isArray(data.bad) ? data.bad : [], used);
    renderErrors();
    buildJson(inNode, outNode, inp, out, Array.isArray(data.bad) ? data.bad : []);
    $("sheet-svg-title").textContent = "Layout of " + file + (out ? ", " + fmtInt(check.n) + " sets" : "");
    $("layout-live").textContent = "Showing " + file;
  }

  // ---- orientation: rotated = length runs top→bottom, width left→right (default in three-pane mode)
  const wideMq = window.matchMedia("(min-width: 1200px)");
  const ORIENT_KEY = { wide: "fabric-nesting.layoutOrientation.wide", narrow: "fabric-nesting.layoutOrientation.narrow" };
  function readPref(key) {
    try { return window.localStorage.getItem(key); } catch (e) { return null; }
  }
  function writePref(key, v) {
    try { window.localStorage.setItem(key, v); } catch (e) { /* storage unavailable: keep for this page only */ }
  }
  const orientMemo = {};
  function isRotated() {
    const mode = wideMq.matches ? "wide" : "narrow";
    const pref = orientMemo[mode] || readPref(ORIENT_KEY[mode]);
    if (pref === "rotated") return true;
    if (pref === "horizontal") return false;
    return mode === "wide";
  }
  function toggleRotate() {
    const mode = wideMq.matches ? "wide" : "narrow";
    const next = isRotated() ? "horizontal" : "rotated";
    orientMemo[mode] = next;
    writePref(ORIENT_KEY[mode], next);
    applyOrientation();
  }
  $("layout-rotate").addEventListener("click", toggleRotate);
  wideMq.addEventListener("change", () => applyOrientation());

  function applyOrientation() {
    const rot = isRotated();
    $("layout-body").classList.toggle("is-rotated", rot);
    $("layout-rotate").setAttribute("aria-pressed", rot ? "true" : "false");
    renderErrors();
    const sh = layout.sheet;
    if (sh && sh.rotated !== rot) {
      sh.rotated = rot;
      sh.model.setAttribute("transform", rot ? "matrix(0 1 1 0 0 0)" : "matrix(1 0 0 -1 0 " + sh.W + ")");
      buildOverlay(sh);
    }
    sizeSheetColumn();
    if (sh) fitView();
  }

  // model (x along length, y along width, y up) → svg user coordinates
  function toSvg(sh, x, y) { return sh.rotated ? [y, x] : [x, sh.W - y]; }

  function renderErrors() {
    const check = layout.check || {};
    const out = layout.out;
    const errs = Array.isArray(check.errors) ? check.errors : [];
    const show = !!out && !check.valid && errs.length > 0;
    const rot = isRotated();
    const below = $("sheet-errors"), head = $("layout-errors");
    below.hidden = !show || rot;
    head.hidden = !show || !rot;
    if (!show) return;
    const title = "✕ Invalid layout — " + plural(errs.length, "error", "errors");
    const fill = (ol) => {
      if (ol._errs === errs) return;
      ol._errs = errs;
      ol.textContent = "";
      const frag = document.createDocumentFragment();
      const cap = 500;
      for (const e of errs.slice(0, cap)) frag.appendChild(el("li", null, String(e)));
      if (errs.length > cap) frag.appendChild(el("li", null, "… " + fmtInt(errs.length - cap) + " more"));
      ol.appendChild(frag);
    };
    if (rot) {
      $("layout-errors-summary").textContent = title;
      fill($("layout-errors-list"));
    } else {
      $("sheet-errors-title").textContent = title;
      fill($("sheet-errors-list"));
    }
  }

  // ---- sheet svg
  function clearSheet(msg) {
    while (svg.lastChild && svg.lastChild.nodeName !== "title") svg.removeChild(svg.lastChild);
    layout.sheet = null;
    const m = $("sheet-message");
    m.textContent = msg || "";
    m.hidden = !msg;
    tooltip.hidden = true;
  }

  const f2 = (v) => (Math.round(v * 100) / 100).toString();

  function buildSheet(inp, out, bad, used) {
    clearSheet("");
    const L = Number(inp.L), W = Number(inp.W);
    if (!(L > 0 && W > 0)) { clearSheet("This input has no valid sheet size."); return; }
    const specs = new Map();
    for (const p of Array.isArray(inp.pieces) ? inp.pieces : []) if (p && p.id !== undefined) specs.set(String(p.id), p);
    const badSet = new Set(bad.filter(isNum));

    // one model group in sheet coordinates; orientation is only its transform
    const model = svgEl("g");
    model.appendChild(svgEl("rect", { x: 0, y: 0, width: L, height: W }, "sheet-rect"));
    const piecesG = svgEl("g", null, "pieces");
    const badG = svgEl("g", null, "bad-outlines");
    model.append(piecesG, badG);
    const sh = {
      L, W, used: out ? used : null, model, piecesG, overlay: svgEl("g"), pieces: [], badList: [],
      setMembers: new Map(), typeMembers: new Map(), lit: [], focus: null, scaled: [], rotated: null, labelK: 0,
    };
    const setIndex = new Map();
    const placements = out && Array.isArray(out.placements) ? out.placements : [];
    const piecesFrag = document.createDocumentFragment();
    const badFrag = document.createDocumentFragment();
    placements.forEach((pl, i) => {
      if (!pl || typeof pl !== "object") { sh.pieces.push(null); return; }
      const pid = String(pl.piece_id);
      const spec = specs.get(pid);
      const sid = pl.set_id;
      const skey = String(sid);
      if (!setIndex.has(skey)) setIndex.set(skey, setIndex.size);
      let node = null, cx = 0, cy = 0;
      if (spec && isNum(Number(spec.radius)) && Array.isArray(pl.center) && pl.center.length >= 2) {
        cx = Number(pl.center[0]); cy = Number(pl.center[1]);
        if (Number.isFinite(cx) && Number.isFinite(cy)) {
          node = svgEl("circle", { cx: f2(cx), cy: f2(cy), r: f2(Number(spec.radius)) });
        }
      } else if (Array.isArray(pl.vertices) && pl.vertices.length >= 3) {
        const parts = [];
        let sx = 0, sy = 0, cnt = 0;
        for (const v of pl.vertices) {
          if (!Array.isArray(v)) continue;
          const x = Number(v[0]), y = Number(v[1]);
          if (!Number.isFinite(x) || !Number.isFinite(y)) continue;
          parts.push((cnt ? "L" : "M") + f2(x) + " " + f2(y));
          sx += x; sy += y; cnt++;
        }
        if (cnt >= 3) {
          node = svgEl("path", { d: parts.join("") + "Z" });
          cx = sx / cnt; cy = sy / cnt;
        }
      }
      if (!node) { sh.pieces.push(null); return; }
      node.setAttribute("class", "piece");
      node.style.fill = SET_COLORS[setIndex.get(skey) % SET_COLORS.length];
      node.dataset.i = String(i);
      piecesFrag.appendChild(node);
      const info = { el: node, set: sid, skey, pid, cx, cy, bad: badSet.has(i) };
      sh.pieces.push(info);
      if (!sh.setMembers.has(skey)) sh.setMembers.set(skey, []);
      sh.setMembers.get(skey).push(node);
      if (!sh.typeMembers.has(pid)) sh.typeMembers.set(pid, []);
      sh.typeMembers.get(pid).push(node);
      if (info.bad) {
        const o = node.cloneNode(false);
        o.removeAttribute("style");
        o.removeAttribute("data-i");
        o.setAttribute("class", "bad-outline");
        badFrag.appendChild(o);
        sh.badList.push({ i, cx, cy, text: "✕ #" + i });
      }
    });
    piecesG.appendChild(piecesFrag);
    badG.appendChild(badFrag);
    if (sh.used !== null) model.appendChild(svgEl("line", { x1: f2(sh.used), y1: 0, x2: f2(sh.used), y2: W }, "used-line"));
    svg.append(model, sh.overlay);
    layout.sheet = sh;
    if (!out) {
      const m = $("sheet-message");
      m.textContent = "No output for this file yet.";
      m.hidden = false;
    }
    applyOrientation();
  }

  // axes, used-length label and bad-piece labels, in svg coordinates for the current orientation
  function buildOverlay(sh) {
    const g = sh.overlay;
    g.textContent = "";
    sh.scaled = [];
    sh.labelK = 0;
    const { L, W, rotated } = sh;
    const text = (attrs, str, cls) => {
      const t = svgEl("text", attrs, cls || "axis-label");
      t.textContent = str;
      g.appendChild(t);
      return t;
    };
    // length ticks every 1,000 mm, width ticks every 500 mm
    for (let v = 0; v <= L + 1e-6; v += 1000) {
      const ln = svgEl("line", null, "axis-line");
      g.appendChild(ln);
      if (rotated) {
        ln.setAttribute("y1", v); ln.setAttribute("y2", v); ln.setAttribute("x2", 0);
        const t = text({ y: v, "text-anchor": "end", "dominant-baseline": "middle" }, fmtInt(v));
        sh.scaled.push((k) => { ln.setAttribute("x1", f2(-6 * k)); t.setAttribute("x", f2(-9 * k)); t.setAttribute("font-size", f2(11 * k)); });
      } else {
        ln.setAttribute("x1", v); ln.setAttribute("x2", v); ln.setAttribute("y1", W);
        const t = text({ x: v, "text-anchor": "middle" }, fmtInt(v));
        sh.scaled.push((k) => { ln.setAttribute("y2", f2(W + 6 * k)); t.setAttribute("y", f2(W + 19 * k)); t.setAttribute("font-size", f2(11 * k)); });
      }
    }
    for (let v = 0; v <= W + 1e-6; v += 500) {
      const ln = svgEl("line", null, "axis-line");
      g.appendChild(ln);
      if (rotated) {
        ln.setAttribute("x1", v); ln.setAttribute("x2", v); ln.setAttribute("y2", 0);
        const t = text({ x: v, "text-anchor": "middle" }, fmtInt(v));
        sh.scaled.push((k) => { ln.setAttribute("y1", f2(-6 * k)); t.setAttribute("y", f2(-9 * k)); t.setAttribute("font-size", f2(11 * k)); });
      } else {
        const y = f2(W - v);
        ln.setAttribute("x2", 0); ln.setAttribute("y1", y); ln.setAttribute("y2", y);
        const t = text({ y, "text-anchor": "end", "dominant-baseline": "middle" }, fmtInt(v));
        sh.scaled.push((k) => { ln.setAttribute("x1", f2(-6 * k)); t.setAttribute("x", f2(-9 * k)); t.setAttribute("font-size", f2(11 * k)); });
      }
    }
    if (sh.used !== null) {
      const label = fmtInt(sh.used) + " mm";
      if (rotated) {
        const t = text({ y: f2(sh.used), "text-anchor": "start", "dominant-baseline": "middle" }, label);
        sh.scaled.push((k) => { t.setAttribute("x", f2(W + 6 * k)); t.setAttribute("font-size", f2(11 * k)); });
      } else {
        // near the right edge, end-anchor the label so it stays inside the view
        const t = text({ x: f2(sh.used), "text-anchor": sh.used > L * 0.9 ? "end" : "middle" }, label);
        sh.scaled.push((k) => { t.setAttribute("y", f2(-8 * k)); t.setAttribute("font-size", f2(11 * k)); });
      }
    }
    // bad-piece labels: one per piece, skipped when its box would overlap one already drawn
    const labels = sh.badList.map((b) => {
      const [x, y] = toSvg(sh, b.cx, b.cy);
      const t = text({ x: f2(x), y: f2(y), "text-anchor": "middle", "dominant-baseline": "middle" }, b.text, "bad-label");
      return { t, x, y, n: b.text.length };
    });
    if (labels.length) {
      sh.scaled.push((k) => {
        const fs = f2(11 * k);
        if (sh.labelK === k) return;
        sh.labelK = k;
        const drawn = [];
        for (const lb of labels) {
          lb.t.setAttribute("font-size", fs);
          const hw = (lb.n * 6.6 + 6) * k / 2, hh = 8 * k;
          const box = [lb.x - hw, lb.y - hh, lb.x + hw, lb.y + hh];
          const hit = drawn.some((d) => box[0] < d[2] && box[2] > d[0] && box[1] < d[3] && box[3] > d[1]);
          if (hit) lb.t.setAttribute("visibility", "hidden");
          else { lb.t.removeAttribute("visibility"); drawn.push(box); }
        }
      });
    }
  }

  // ---- view (viewBox kept at the element's aspect, so 1 px = k units both ways)
  function wrapSize() {
    const r = wrap.getBoundingClientRect();
    return { cw: Math.max(1, r.width), ch: Math.max(1, r.height) };
  }
  // content extent in svg units and padding in px (room for axis labels)
  function frame(sh) {
    const len = Math.max(sh.L, sh.used || 0);
    return sh.rotated
      ? { ex: sh.W, ey: len, padL: 52, padR: 72, padT: 28, padB: 16 }
      : { ex: len, ey: sh.W, padL: 56, padR: 24, padT: 28, padB: 40 };
  }
  // three-pane + rotated: the sheet column is as wide as the sheet drawn at the full height
  function sizeSheetColumn() {
    const body = $("layout-body");
    const sh = layout.sheet;
    if (!sh || !sh.rotated || !wideMq.matches) {
      if (body.style.getPropertyValue("--sheet-col")) body.style.removeProperty("--sheet-col");
      return;
    }
    const f = frame(sh);
    const ch = wrapSize().ch;
    const s = Math.max(1e-6, (ch - f.padT - f.padB) / f.ey);
    const bw = body.getBoundingClientRect().width;
    const w = Math.round(clamp(f.ex * s + f.padL + f.padR, 240, Math.max(240, bw * 0.6)));
    const cur = parseFloat(body.style.getPropertyValue("--sheet-col")) || 0;
    if (Math.abs(cur - w) > 1) body.style.setProperty("--sheet-col", w + "px");
  }
  function fitView() {
    const sh = layout.sheet;
    if (!sh) return;
    const { cw, ch } = wrapSize();
    const f = frame(sh);
    const s = Math.max(1e-6, Math.min((cw - f.padL - f.padR) / f.ex, (ch - f.padT - f.padB) / f.ey));
    const k = 1 / s;
    const extraX = Math.max(0, cw - f.padL - f.padR - f.ex * s);
    const extraY = Math.max(0, ch - f.padT - f.padB - f.ey * s);
    layout.view = { x: -(f.padL + extraX / 2) * k, y: -(f.padT + extraY / 2) * k, w: cw * k, h: ch * k, k, fitted: true, fitK: k };
    applyView();
  }
  let viewRaf = 0;
  function applyView() {
    if (viewRaf) return;
    viewRaf = requestAnimationFrame(() => {
      viewRaf = 0;
      const v = layout.view;
      svg.setAttribute("viewBox", [v.x, v.y, v.w, v.h].map((n) => n.toFixed(3)).join(" "));
      if (layout.sheet) for (const fn of layout.sheet.scaled) fn(v.k);
    });
  }
  new ResizeObserver(() => {
    if (!layout.sheet) return;
    sizeSheetColumn();
    if (layout.view.fitted) { fitView(); return; }
    const v = layout.view;
    const { cw, ch } = wrapSize();
    const cx = v.x + v.w / 2, cy = v.y + v.h / 2;
    v.w = cw * v.k; v.h = ch * v.k;
    v.x = cx - v.w / 2; v.y = cy - v.h / 2;
    applyView();
  }).observe(wrap);

  svg.addEventListener("wheel", (e) => {
    if (!layout.sheet) return;
    e.preventDefault();
    const v = layout.view;
    const r = svg.getBoundingClientRect();
    const px = e.clientX - r.left, py = e.clientY - r.top;
    const ux = v.x + px * v.k, uy = v.y + py * v.k;
    const unit = e.deltaMode === 1 ? 0.05 : e.deltaMode === 2 ? 1 : 0.0015;
    const fitK = v.fitK || v.k;
    const nk = clamp(v.k * Math.exp(e.deltaY * unit), fitK / 200, fitK * 4);
    v.k = nk;
    v.w = r.width * nk; v.h = r.height * nk;
    v.x = ux - px * nk; v.y = uy - py * nk;
    v.fitted = false;
    applyView();
  }, { passive: false });

  let pan = null;
  svg.addEventListener("pointerdown", (e) => {
    if (e.button !== 0 || !layout.sheet) return;
    pan = { id: e.pointerId, x: e.clientX, y: e.clientY, vx: layout.view.x, vy: layout.view.y, moved: false };
    svg.setPointerCapture(e.pointerId);
  });
  svg.addEventListener("pointermove", (e) => {
    if (pan && e.pointerId === pan.id) {
      const dx = e.clientX - pan.x, dy = e.clientY - pan.y;
      if (!pan.moved && Math.abs(dx) + Math.abs(dy) > 3) {
        pan.moved = true;
        svg.classList.add("is-panning");
        tooltip.hidden = true;
      }
      if (pan.moved) {
        const v = layout.view;
        v.x = pan.vx - dx * v.k;
        v.y = pan.vy - dy * v.k;
        v.fitted = false;
        applyView();
        return;
      }
    }
    if (!pan || !pan.moved) hoverAt(e);
  });
  const endPan = (e) => {
    if (!pan || e.pointerId !== pan.id) return;
    pan = null;
    svg.classList.remove("is-panning");
  };
  svg.addEventListener("pointerup", endPan);
  svg.addEventListener("pointercancel", endPan);
  svg.addEventListener("pointerleave", () => { if (!pan) setHover(null); });
  svg.addEventListener("dblclick", (e) => { e.preventDefault(); fitView(); });

  function hoverAt(e) {
    const sh = layout.sheet;
    if (!sh) return;
    // with pointer capture the event target is the svg itself, so hit-test explicitly
    const hit = document.elementFromPoint(e.clientX, e.clientY);
    const node = hit && hit.closest ? hit.closest(".piece") : null;
    if (!node || !svg.contains(node)) { setHover(null); return; }
    const i = Number(node.dataset.i);
    const info = sh.pieces[i];
    if (!info) { setHover(null); return; }
    if (!layout.hover || layout.hover.kind !== "placement" || layout.hover.i !== i) setHover({ kind: "placement", i }, true);
    tooltip.textContent = "Set " + String(info.set) + " · " + info.pid + (info.bad ? " · ✕ placement #" + i + " has errors" : "");
    tooltip.hidden = false;
    const wr = wrap.getBoundingClientRect();
    let tx = e.clientX - wr.left + 14, ty = e.clientY - wr.top + 14;
    const tw = tooltip.offsetWidth, tht = tooltip.offsetHeight;
    if (tx + tw > wr.width - 4) tx = e.clientX - wr.left - tw - 10;
    if (ty + tht > wr.height - 4) ty = e.clientY - wr.top - tht - 10;
    tooltip.style.left = Math.max(4, tx) + "px";
    tooltip.style.top = Math.max(4, ty) + "px";
  }

  // highlight: hover wins over the pinned selection
  function setHover(h, fromSheet) {
    layout.hover = h;
    if (!h) tooltip.hidden = true;
    clearTimeout(layout.hoverTimer);
    applyHighlight();
    if (h && fromSheet) {
      layout.hoverTimer = setTimeout(() => scrollLinked(h), 300);
    }
  }
  function applyHighlight() {
    const sh = layout.sheet;
    const h = layout.hover || layout.pinned;
    if (sh) {
      for (const n of sh.lit) n.classList.remove("is-lit");
      if (sh.focus) sh.focus.classList.remove("is-focus");
      sh.lit = [];
      sh.focus = null;
      let els = null, focus = null;
      if (h && h.kind === "placement" && sh.pieces[h.i]) {
        const info = sh.pieces[h.i];
        els = sh.setMembers.get(info.skey) || [];
        focus = info.el;
      } else if (h && h.kind === "type") {
        els = sh.typeMembers.get(h.pid) || [];
      }
      sh.piecesG.classList.toggle("is-dim", !!els);
      if (els) {
        for (const n of els) n.classList.add("is-lit");
        sh.lit = els.slice();
      }
      if (focus) { focus.classList.add("is-focus"); sh.focus = focus; }
    }
    // linked JSON blocks
    const outIdx = new Set(), inIdx = new Set();
    if (h && h.kind === "placement") {
      outIdx.add(h.i);
      const info = sh && sh.pieces[h.i];
      if (info && layout.json.input && layout.json.input.pidIndex.has(info.pid)) inIdx.add(layout.json.input.pidIndex.get(info.pid));
    } else if (h && h.kind === "type" && layout.json.input && layout.json.input.pidIndex.has(h.pid)) {
      inIdx.add(layout.json.input.pidIndex.get(h.pid));
    }
    setJsonHighlight(layout.json.output, outIdx);
    setJsonHighlight(layout.json.input, inIdx);
  }
  function scrollLinked(h) {
    if (!h || h.kind !== "placement") return;
    const jo = layout.json.output;
    if (jo) {
      ensureRendered(jo, h.i);
      const b = jo.blocks[h.i];
      if (b) scrollBlockIntoView(jo, b);
    }
    const ji = layout.json.input;
    const info = layout.sheet && layout.sheet.pieces[h.i];
    if (ji && info && ji.pidIndex.has(info.pid)) {
      const idx = ji.pidIndex.get(info.pid);
      ensureRendered(ji, idx);
      const b = ji.blocks[idx];
      if (b) scrollBlockIntoView(ji, b);
    }
  }
  function scrollBlockIntoView(pane, block) {
    const sc = pane.scroller;
    if (!sc.getClientRects().length) return;
    const top = block.offsetTop - sc.offsetTop;
    const bottom = top + block.offsetHeight;
    if (top < sc.scrollTop || bottom > sc.scrollTop + sc.clientHeight) {
      sc.scrollTop = Math.max(0, top - sc.clientHeight / 3);
    }
  }

  // ---- JSON panes
  // Minimal JSON parser that keeps raw number/string lexemes and source offsets,
  // so numbers are printed exactly as given and Copy JSON copies the original text.
  function parseRaw(text) {
    let i = 0;
    const n = text.length;
    const ws = () => {
      while (i < n) {
        const c = text.charCodeAt(i);
        if (c === 32 || c === 10 || c === 13 || c === 9) i++; else break;
      }
    };
    const str = () => {
      const s = i;
      i++;
      while (i < n) {
        const c = text.charCodeAt(i);
        if (c === 92) i += 2;
        else if (c === 34) { i++; break; }
        else i++;
      }
      return { t: "s", raw: text.slice(s, i), s, e: i };
    };
    const val = () => {
      ws();
      const s = i;
      const c = text[i];
      if (c === "{") {
        i++;
        const entries = [];
        ws();
        if (text[i] === "}") { i++; return { t: "o", entries, s, e: i }; }
        for (;;) {
          ws();
          const k = str();
          ws();
          i++; // :
          entries.push([k, val()]);
          ws();
          if (text[i] === ",") { i++; continue; }
          i++; // }
          break;
        }
        return { t: "o", entries, s, e: i };
      }
      if (c === "[") {
        i++;
        const items = [];
        ws();
        if (text[i] === "]") { i++; return { t: "a", items, s, e: i }; }
        for (;;) {
          items.push(val());
          ws();
          if (text[i] === ",") { i++; continue; }
          i++; // ]
          break;
        }
        return { t: "a", items, s, e: i };
      }
      if (c === '"') return str();
      while (i < n && /[-+0-9.eEa-z]/.test(text[i])) i++;
      const raw = text.slice(s, i);
      return { t: /^[-0-9]/.test(raw) ? "n" : "l", raw, s, e: i };
    };
    return val();
  }

  // Pretty-print into logical lines; arrays of objects at the top level become blocks
  // (one per piece / placement); other arrays (vertices, center) stay on one wrapped line.
  function prettyLines(root) {
    const lines = [];
    let block = -1;
    const line = (ind, toks) => lines.push({ ind, toks, block });
    const inline = (node, toks) => {
      switch (node.t) {
        case "s": toks.push(["j-str", node.raw]); break;
        case "n": toks.push(["j-num", node.raw]); break;
        case "l": toks.push(["j-lit", node.raw]); break;
        case "a":
          toks.push(["", "["]);
          node.items.forEach((it, k) => { if (k) toks.push(["", ", "]); inline(it, toks); });
          toks.push(["", "]"]);
          break;
        case "o":
          toks.push(["", "{"]);
          node.entries.forEach(([k, v], j) => {
            if (j) toks.push(["", ", "]);
            toks.push(["j-key", k.raw], ["", ": "]);
            inline(v, toks);
          });
          toks.push(["", "}"]);
          break;
      }
    };
    const emit = (node, ind, prefix, comma, depth) => {
      const tail = comma ? [["", ","]] : [];
      if (node.t === "o" && node.entries.length) {
        line(ind, prefix.concat([["", "{"]]));
        node.entries.forEach(([k, v], j) => emit(v, ind + 1, [["j-key", k.raw], ["", ": "]], j < node.entries.length - 1, depth + 1));
        line(ind, [["", "}"]].concat(tail));
      } else if (node.t === "a" && node.items.length && node.items.every((x) => x.t === "o")) {
        line(ind, prefix.concat([["", "["]]));
        node.items.forEach((it, k) => {
          const prev = block;
          if (depth === 1) block = k;
          emit(it, ind + 1, [], k < node.items.length - 1, depth + 1);
          block = prev;
        });
        line(ind, [["", "]"]].concat(tail));
      } else {
        const toks = prefix.slice();
        inline(node, toks);
        line(ind, toks.concat(tail));
      }
    };
    emit(root, 0, [], false, 0);
    return lines;
  }

  function clearJson() {
    for (const kind of ["input", "output"]) {
      const sc = $("json-" + kind);
      sc.textContent = "";
      sc.scrollTop = 0;
      layout.json[kind] = null;
      $("pane-" + kind + "-sub").textContent = "";
      $("copy-" + kind).disabled = true;
      $("download-" + kind).disabled = true;
    }
  }

  function makePane(kind, node, bad) {
    const sc = $("json-" + kind);
    sc.textContent = "";
    sc.scrollTop = 0;
    const lines = prettyLines(node);
    // group into units: a block (several lines) or a single loose line
    const units = [];
    for (let li = 0; li < lines.length; li++) {
      const ln = lines[li];
      ln.no = li + 1;
      const last = units[units.length - 1];
      if (ln.block >= 0 && last && last.block === ln.block) last.lines.push(ln);
      else units.push({ block: ln.block, lines: [ln] });
    }
    const pane = {
      kind, scroller: sc, units, next: 0, blocks: [], hl: new Set(), bad: new Set(bad),
      pidIndex: new Map(), token: layout.token, marks: kind === "output",
    };
    return pane;
  }

  function renderUnits(pane, maxBlocks) {
    const frag = document.createDocumentFragment();
    let blocks = 0;
    while (pane.next < pane.units.length && blocks < maxBlocks) {
      const u = pane.units[pane.next++];
      let parent = frag;
      if (u.block >= 0) {
        const b = el("div", "json-block");
        b.dataset.idx = String(u.block);
        if (pane.bad.has(u.block)) b.classList.add("is-bad");
        if (pane.hl.has(u.block)) b.classList.add("is-hl");
        pane.blocks[u.block] = b;
        frag.appendChild(b);
        parent = b;
        blocks++;
      }
      u.lines.forEach((ln, j) => {
        const row = el("div", "json-line");
        row.appendChild(el("span", "json-gutter", String(ln.no)));
        if (pane.marks) {
          const mk = el("span", "json-mark", u.block >= 0 && j === 0 && pane.bad.has(u.block) ? "✕" : "");
          row.appendChild(mk);
        }
        const code = el("span", "json-code");
        code.style.paddingLeft = ln.ind * 2 + "ch";
        for (const [cls, txt] of ln.toks) {
          if (cls) code.appendChild(el("span", cls, txt));
          else code.appendChild(document.createTextNode(txt));
        }
        row.appendChild(code);
        parent.appendChild(row);
      });
    }
    pane.scroller.appendChild(frag);
  }

  function renderRest(pane) {
    if (pane.next >= pane.units.length || pane.token !== layout.token) return;
    idle(() => {
      if (pane.token !== layout.token) return;
      renderUnits(pane, 200);
      renderRest(pane);
    });
  }

  function ensureRendered(pane, idx) {
    if (pane.blocks[idx]) return;
    while (pane.next < pane.units.length && !pane.blocks[idx]) renderUnits(pane, 200);
  }

  function setJsonHighlight(pane, idxSet) {
    if (!pane) return;
    for (const i of pane.hl) if (!idxSet.has(i) && pane.blocks[i]) pane.blocks[i].classList.remove("is-hl");
    for (const i of idxSet) if (pane.blocks[i]) pane.blocks[i].classList.add("is-hl");
    pane.hl = new Set(idxSet);
  }

  function buildJson(inNode, outNode, inp, out, bad) {
    clearJson();
    // input
    if (inNode) {
      const p = makePane("input", inNode, []);
      const pieces = Array.isArray(inp.pieces) ? inp.pieces : [];
      pieces.forEach((pc, i) => { if (pc && pc.id !== undefined) p.pidIndex.set(String(pc.id), i); });
      const perSet = pieces.reduce((a, pc) => a + (pc && isNum(pc.quantity) ? pc.quantity : 0), 0);
      $("pane-input-sub").textContent = plural(pieces.length, "piece type", "piece types") + " · " + plural(perSet, "piece", "pieces") + " per set";
      layout.json.input = p;
      renderUnits(p, 200);
      renderRest(p);
      $("copy-input").disabled = $("download-input").disabled = false;
    }
    // output
    const sc = $("json-output");
    if (out && outNode && outNode.t === "o") {
      const p = makePane("output", outNode, bad);
      const pls = Array.isArray(out.placements) ? out.placements : [];
      const sets = new Set(pls.map((x) => (x ? String(x.set_id) : "")));
      $("pane-output-sub").textContent = plural(pls.length, "placement", "placements") + " · " + plural(sets.size, "set", "sets");
      layout.json.output = p;
      renderUnits(p, 200);
      renderRest(p);
      $("copy-output").disabled = $("download-output").disabled = false;
    } else {
      $("pane-output-sub").textContent = "No output yet";
      sc.appendChild(el("p", "j-more", "The solver has not written an output for this file."));
    }
  }

  // linking from JSON panes to the sheet
  $("json-output").addEventListener("mouseover", (e) => {
    const b = e.target.closest(".json-block");
    if (!b) return;
    const i = Number(b.dataset.idx);
    if (!layout.hover || layout.hover.i !== i) setHover({ kind: "placement", i }, false);
  });
  $("json-output").addEventListener("mouseleave", () => setHover(null));
  $("json-output").addEventListener("click", (e) => {
    const b = e.target.closest(".json-block");
    if (!b) return;
    const i = Number(b.dataset.idx);
    const p = layout.pinned;
    layout.pinned = p && p.kind === "placement" && p.i === i ? null : { kind: "placement", i };
    applyHighlight();
  });
  $("json-input").addEventListener("click", (e) => {
    const b = e.target.closest(".json-block");
    if (!b || !layout.json.input) return;
    const idx = Number(b.dataset.idx);
    let pid = null;
    for (const [k, v] of layout.json.input.pidIndex) if (v === idx) { pid = k; break; }
    if (pid === null) return;
    const p = layout.pinned;
    layout.pinned = p && p.kind === "type" && p.pid === pid ? null : { kind: "type", pid };
    applyHighlight();
  });

  function flash(btn, text) {
    const orig = btn.dataset.label || btn.textContent;
    btn.dataset.label = orig;
    btn.textContent = text;
    clearTimeout(btn._t);
    btn._t = setTimeout(() => { btn.textContent = orig; }, 1500);
  }
  for (const kind of ["input", "output"]) {
    $("copy-" + kind).addEventListener("click", async (e) => {
      const btn = e.currentTarget;
      const ok = await copyText(layout.raw[kind] || "", layoutDlg);
      const label = kind === "input" ? "Input JSON" : "Output JSON";
      flash(btn, ok ? "Copied" : "Copy Failed");
      $("layout-live").textContent = ok ? label + " copied" : "Copy failed. Use Download JSON instead.";
    });
    $("download-" + kind).addEventListener("click", () => {
      const raw = layout.raw[kind];
      if (!raw || !layout.file) return;
      const stem = layout.file.replace(/\.json$/i, "");
      const blob = new Blob([raw], { type: "application/json" });
      const url = URL.createObjectURL(blob);
      const a = document.createElement("a");
      a.href = url;
      a.download = kind === "input" ? stem + ".json" : stem + ".output.json";
      document.body.appendChild(a);
      a.click();
      a.remove();
      setTimeout(() => URL.revokeObjectURL(url), 5000);
    });
  }

  // ---------------------------------------------------------------- log dialog
  const logDlg = $("log-dialog");
  trapFocus(logDlg);
  const logState = { file: null, timer: 0, token: 0, text: "" };
  $("log-close").addEventListener("click", () => logDlg.close());
  logDlg.addEventListener("close", () => {
    logState.token++;
    clearTimeout(logState.timer);
    restoreFocus(logDlg, null);
  });
  $("log-copy").addEventListener("click", async (e) => {
    const btn = e.currentTarget;
    const ok = await copyText(logState.text, logDlg);
    $("log-copy-status").textContent = ok ? "Log copied" : "Copy failed. Select the text and press Ctrl+C.";
    flash(btn, ok ? "Copied" : "Copy Failed");
    setTimeout(() => { $("log-copy-status").textContent = ""; }, 2500);
  });

  function openLog(file, opener) {
    if (!S.jobId) return;
    logState.file = file;
    const token = ++logState.token;
    clearTimeout(logState.timer);
    $("log-title").textContent = file;
    $("log-meta").textContent = "Solver Log";
    const pre = $("log-text");
    pre.textContent = "Loading log…";
    logState.text = "";
    openDialog(logDlg, opener);
    refreshLog(token, true);
  }

  async function refreshLog(token, first) {
    if (token !== logState.token) return;
    const file = logState.file;
    const pre = $("log-text");
    let text = null;
    try {
      text = await api("/api/jobs/" + enc(S.jobId) + "/files/" + enc(file) + "/log", { as: "text" });
    } catch (e) {
      if (token !== logState.token) return;
      if (first) pre.textContent = e.status === 404 ? "No log for this file yet." : e.message;
    }
    if (token !== logState.token) return;
    if (text !== null && text !== logState.text) {
      const atBottom = pre.scrollTop + pre.clientHeight >= pre.scrollHeight - 8;
      logState.text = text;
      pre.textContent = text || "No log output yet.";
      if (atBottom || first) pre.scrollTop = pre.scrollHeight;
    }
    const row = S.rows.get(file);
    const live = row ? LIVE_STATUSES.has(row.data.status) : false;
    $("log-meta").textContent = live ? "Solver Log · updating every second" : "Solver Log";
    if (live && S.job && ACTIVE_STATES.has(S.job.state)) {
      logState.timer = setTimeout(() => refreshLog(token, false), 1000);
    }
  }

  // ---------------------------------------------------------------- boot
  async function boot() {
    updateUploadCard();
    await loadConfig();
    await loadRuns();
    const m = /^#job=(.+)$/.exec(location.hash);
    if (m) {
      let id = "";
      try { id = decodeURIComponent(m[1]); } catch (e) { id = ""; }
      if (id) { loadJob(id); return; }
    }
    showUpload();
  }
  boot();
})();
