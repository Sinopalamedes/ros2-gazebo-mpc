(() => {
  "use strict";

  const DATA = window.LIMO_DEMO;
  if (!DATA) return;
  const $ = (id) => document.getElementById(id);
  const params = new URLSearchParams(window.location.search);
  const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
  const fmt = (v, n = 2) => Number(v).toFixed(n);
  const ACCENT = "#47e0b7";
  const prefersReduced = window.matchMedia && window.matchMedia("(prefers-reduced-motion: reduce)").matches;
  const S = DATA.samples;
  const N = S.t.length;

  const state = {
    t: DATA.startT,
    playing: params.get("play") !== "0" && !prefersReduced,
    speed: [1, 2, 4, 8].includes(Number(params.get("speed"))) ? Number(params.get("speed")) : 4,
    lastTs: null,
    phaseId: 0,
    toastTimer: 0,
  };

  const el = {
    map: $("mapCanvas"),
    speed: $("chartSpeed"),
    error: $("chartError"),
    steer: $("chartSteer"),
    timeline: $("timeline"),
  };

  const phase0 = { id: 0, name: "任务准备", desc: "等待第一个受控动作下发", t0: DATA.startT, t1: DATA.stages[0].t0, color: "#8d9ab0" };
  const phases = [phase0, ...DATA.stages.map((x) => ({ ...x, desc: x.desc }))];
  const starts = DATA.stages.map((s) => s.t0);

  function bracket(ts, t) {
    let lo = 0, hi = ts.length - 1;
    if (t <= ts[0]) return [0, 0, 0];
    if (t >= ts[hi]) return [hi, hi, 0];
    while (hi - lo > 1) {
      const mid = (lo + hi) >> 1;
      if (ts[mid] <= t) lo = mid;
      else hi = mid;
    }
    return [lo, hi, (t - ts[lo]) / Math.max(1e-9, ts[hi] - ts[lo])];
  }

  function sampleAt(t) {
    const [i0, i1, f] = bracket(S.t, t);
    const out = { i0, i1, t };
    ["x", "y", "yaw", "v", "accel", "steer", "steerAct", "target"].forEach((k) => {
      out[k] = S[k][i0] + (S[k][i1] - S[k][i0]) * f;
    });
    ["ct", "heading", "solveMs", "roundTripMs"].forEach((k) => {
      out[k] = S[k][i0] == null || S[k][i1] == null ? null : S[k][i0] + (S[k][i1] - S[k][i0]) * f;
    });
    return out;
  }

  function phaseFor(t) {
    let id = 0;
    for (let i = 0; i < starts.length; i++) if (t >= starts[i]) id = i + 1;
    return id;
  }

  function fitCanvas(canvas) {
    const rect = canvas.getBoundingClientRect();
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const w = Math.max(1, Math.round(rect.width * dpr));
    const h = Math.max(1, Math.round(rect.height * dpr));
    if (canvas.width !== w || canvas.height !== h) {
      canvas.width = w;
      canvas.height = h;
    }
    const ctx = canvas.getContext("2d");
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    return { ctx, w: rect.width, h: rect.height };
  }

  function trace(ctx, pts) {
    ctx.beginPath();
    pts.forEach((p, i) => i ? ctx.lineTo(p[0], p[1]) : ctx.moveTo(p[0], p[1]));
  }

  function updateStageButtons(phaseId) {
    document.querySelectorAll(".stage-btn").forEach((btn) => {
      const id = Number(btn.dataset.stage);
      btn.classList.toggle("is-active", id === phaseId);
      btn.classList.toggle("is-done", id < phaseId);
      btn.setAttribute("aria-pressed", String(id === phaseId));
    });
  }

  function updatePhase(s, t) {
    const id = phaseFor(t);
    state.phaseId = id;
    const p = phases[id];
    $("phaseNumber").textContent = id === 0 ? "--" : String(id).padStart(2, "0");
    $("phaseName").textContent = p.name;
    $("phaseDesc").textContent = p.desc;
    document.documentElement.style.setProperty("--phase-color", p.color);
    const pr = clamp((t - p.t0) / (p.t1 - p.t0), 0, 1);
    $("phaseProgress").style.width = `${pr * 100}%`;
    $("phaseProgressText").textContent = `${Math.round(pr * 100)}%`;
    $("mapPhase").textContent = `当前阶段 · ${p.name}`;
    updateStageButtons(id);
  }

  function updateTelemetry(s) {
    $("liveSpeed").textContent = fmt(s.v, 2);
    $("ringSpeed").textContent = fmt(s.v, 2);
    $("liveTarget").textContent = fmt(s.target, 2);
    $("speedRing").style.setProperty("--speed-pct", clamp((s.v / 0.4) * 100, 0, 100));
    $("liveErr").textContent = s.ct == null ? "—" : fmt(s.ct, 2);
    $("liveSteer").textContent = fmt((s.steer * 180) / Math.PI, 1);
    $("liveSolve").textContent = s.solveMs == null ? "—" : fmt(s.solveMs, 1);
    $("liveRound").textContent = s.roundTripMs == null ? "—" : fmt(s.roundTripMs, 1);

    const p = clamp((state.t - DATA.startT) / (DATA.endT - DATA.startT), 0, 1);
    el.timeline.value = Math.round(p * 1000);
    el.timeline.style.setProperty("--progress", `${p * 100}%`);
    $("timeCurrent").textContent = `${fmt(state.t, 1)} s`;
    $("timeTotal").textContent = `/ ${fmt(DATA.endT, 1)} s`;
  }

  function updatePlayingUI() {
    const ended = state.t >= DATA.endT - 0.001;
    $("playIcon").textContent = state.playing ? "❚❚" : "▶";
    $("playBtn").setAttribute("aria-label", state.playing ? "暂停回放" : "播放回放");
    $("playState").innerHTML = `<i></i> ${state.playing ? "回放中" : ended ? "已完成" : "已暂停"}`;
    $("playState").classList.toggle("is-paused", !state.playing);
  }

  function drawMap(s) {
    const { ctx, w, h } = fitCanvas(el.map);
    ctx.clearRect(0, 0, w, h);
    const ptsAll = [];
    DATA.road.forEach((lane) => { ptsAll.push(...lane.left, ...lane.right); });
    DATA.paths.forEach((path) => ptsAll.push(...path));
    DATA.waypoints.forEach((p) => ptsAll.push(p));
    for (let i = 0; i < N; i += 4) ptsAll.push([S.x[i], S.y[i]]);
    const ob = DATA.obstacle; const halfW = ob.size_xyz_m[0] / 2, halfH = ob.size_xyz_m[1] / 2;
    ptsAll.push([ob.center_xy_m[0] - halfW, ob.center_xy_m[1] - halfH], [ob.center_xy_m[0] + halfW, ob.center_xy_m[1] + halfH]);
    const minX = Math.min(...ptsAll.map((p) => p[0])) - 0.7;
    const maxX = Math.max(...ptsAll.map((p) => p[0])) + 0.7;
    const minY = Math.min(...ptsAll.map((p) => p[1])) - 0.7;
    const maxY = Math.max(...ptsAll.map((p) => p[1])) + 0.7;
    const pad = 18;
    const scale = Math.min((w - pad * 2) / (maxX - minX), (h - pad * 2) / (maxY - minY));
    const cx = (minX + maxX) / 2, cy = (minY + maxY) / 2;
    const X = (x) => w / 2 + (x - cx) * scale;
    const Y = (y) => h / 2 - (y - cy) * scale;
    const map = (pts) => pts.map((p) => [X(p[0]), Y(p[1])]);
    const poly = (pts, fill, stroke, width = 1) => {
      ctx.save(); ctx.beginPath(); pts.forEach((p, i) => i ? ctx.lineTo(p[0], p[1]) : ctx.moveTo(p[0], p[1])); ctx.closePath();
      if (fill) { ctx.fillStyle = fill; ctx.fill(); }
      if (stroke) { ctx.strokeStyle = stroke; ctx.lineWidth = width; ctx.stroke(); }
      ctx.restore();
    };
    const line = (pts, color, width = 1, dash = []) => {
      ctx.save(); ctx.setLineDash(dash); ctx.strokeStyle = color; ctx.lineWidth = width; ctx.lineJoin = "round"; ctx.lineCap = "round";
      trace(ctx, pts); ctx.stroke(); ctx.restore();
    };

    // Subtle meter grid.
    ctx.strokeStyle = "rgba(136,163,199,.045)"; ctx.lineWidth = 1;
    for (let gx = Math.floor(minX / 5) * 5; gx <= maxX; gx += 5) { ctx.beginPath(); ctx.moveTo(X(gx), Y(minY)); ctx.lineTo(X(gx), Y(maxY)); ctx.stroke(); }
    for (let gy = Math.floor(minY / 5) * 5; gy <= maxY; gy += 5) { ctx.beginPath(); ctx.moveTo(X(minX), Y(gy)); ctx.lineTo(X(maxX), Y(gy)); ctx.stroke(); }

    // Road corridor polygons.
    DATA.road.forEach((lane) => {
      const boundary = lane.left.concat(lane.right.slice().reverse());
      poly(map(boundary), "rgba(112,141,183,.105)", "rgba(166,190,225,.24)", 1);
    });

    // All reference stages: finished stages brighter, upcoming dashed.
    DATA.paths.forEach((path, idx) => {
      const done = idx + 1 <= state.phaseId;
      line(map(path), done ? "rgba(211,255,240,.33)" : "rgba(197,214,238,.40)", 1.3, [5, 5]);
    });

    // The current reference segment gets a stronger line.
    if (state.phaseId >= 1) {
      const p = phases[state.phaseId];
      ctx.save(); ctx.shadowColor = p.color; ctx.shadowBlur = 8; line(map(DATA.paths[state.phaseId - 1]), p.color, 1.8, [5, 4]); ctx.restore();
    }

    // Full actual trace dim, traveled trace bright.
    const actual = map(S.x.map((x, i) => [x, S.y[i]]));
    line(actual, "rgba(71,224,183,.20)", 2.1);
    ctx.save(); ctx.shadowColor = "rgba(71,224,183,.75)"; ctx.shadowBlur = 16; ctx.strokeStyle = ACCENT; ctx.lineWidth = 3.1; ctx.lineCap = "round"; ctx.lineJoin = "round";
    trace(ctx, actual.slice(0, s.i0 + 1).concat([[X(s.x), Y(s.y)]])); ctx.stroke(); ctx.restore();

    // Known static obstacle.
    ctx.save();
    const sx = X(ob.center_xy_m[0]), sy = Y(ob.center_xy_m[1]);
    const ow = Math.max(7, ob.size_xyz_m[0] * scale), oh = Math.max(7, ob.size_xyz_m[1] * scale);
    ctx.fillStyle = "rgba(255,117,116,.30)"; ctx.strokeStyle = "#ff8d85"; ctx.lineWidth = 1.6;
    ctx.beginPath(); ctx.rect(sx - ow / 2, sy - oh / 2, ow, oh); ctx.fill(); ctx.stroke();
    ctx.strokeStyle = "rgba(255,213,184,.85)"; ctx.lineWidth = 1.1;
    ctx.beginPath(); ctx.moveTo(sx - 4, sy); ctx.lineTo(sx + 4, sy); ctx.moveTo(sx, sy - 4); ctx.lineTo(sx, sy + 4); ctx.stroke();
    ctx.restore();

    // Checkpoints 1..4.
    DATA.waypoints.forEach((p, i) => {
      const active = state.phaseId >= i + 1; const color = DATA.stages[i].color;
      ctx.save(); ctx.beginPath(); ctx.arc(X(p[0]), Y(p[1]), 8.5, 0, Math.PI * 2);
      ctx.fillStyle = active ? color : "#111a26"; ctx.fill();
      ctx.strokeStyle = color; ctx.lineWidth = 1.5; ctx.stroke();
      ctx.fillStyle = active ? "#07131a" : color; ctx.textAlign = "center"; ctx.textBaseline = "middle"; ctx.font = "700 10px 'Cascadia Code', Consolas, monospace";
      ctx.fillText(String(i + 1), X(p[0]), Y(p[1]) + 0.5); ctx.restore();
    });
    ctx.save();
    ctx.fillStyle = "#8fe7d1"; ctx.font = "600 10px 'Segoe UI', sans-serif";
    ctx.fillText("START", X(DATA.paths[0][0][0]) - 14, Y(DATA.paths[0][0][1]) + 19);
    ctx.restore();

    // Vehicle marker.
    ctx.save(); ctx.translate(X(s.x), Y(s.y)); ctx.rotate(-s.yaw);
    ctx.shadowColor = ACCENT; ctx.shadowBlur = 17; ctx.fillStyle = ACCENT;
    ctx.beginPath(); ctx.arc(0, 0, 6.3, 0, Math.PI * 2); ctx.fill();
    ctx.shadowBlur = 0; ctx.fillStyle = "#071510";
    ctx.beginPath(); ctx.moveTo(5.8, 0); ctx.lineTo(-3.8, -3.2); ctx.lineTo(-1.8, 0); ctx.lineTo(-3.8, 3.2); ctx.closePath(); ctx.fill();
    ctx.restore();

    ctx.fillStyle = "rgba(131,153,181,.58)"; ctx.font = "9px 'Cascadia Code', Consolas, monospace";
    ctx.fillText(`X ${fmt(s.x, 2)} m   Y ${fmt(s.y, 2)} m   YAW ${fmt((s.yaw * 180) / Math.PI, 1)}°`, 15, h - 12);
  }

  function drawChart(canvas, key, opts) {
    const { ctx, w, h } = fitCanvas(canvas);
    ctx.clearRect(0, 0, w, h);
    const m = { l: 33, r: 9, t: 8, b: 18 };
    const pw = w - m.l - m.r, ph = h - m.t - m.b;
    const t0 = S.t[0], t1 = S.t[N - 1], t = state.t;
    const yMax = opts.yMax;
    const X = (x) => m.l + ((x - t0) / (t1 - t0)) * pw;
    const Y = (v) => m.t + ph - (clamp(v, 0, yMax) / yMax) * ph;
    const keys = [key, opts.secondKey].filter(Boolean);

    ctx.font = "9px 'Cascadia Code', Consolas, monospace";
    (opts.ticks || [0, yMax / 2, yMax]).forEach((tv) => {
      const yy = Y(tv); ctx.strokeStyle = "rgba(155,177,211,.085)"; ctx.lineWidth = 1; ctx.beginPath(); ctx.moveTo(m.l, yy + .5); ctx.lineTo(w - m.r, yy + .5); ctx.stroke();
      ctx.fillStyle = "rgba(130,148,173,.65)"; ctx.textAlign = "right"; ctx.fillText(opts.yFmt ? opts.yFmt(tv) : fmt(tv, tv === 0 ? 0 : 1), m.l - 5, yy + 3);
    });
    ctx.textAlign = "center"; [0, .5, 1].forEach((f) => { const xt = t0 + (t1 - t0) * f; ctx.fillStyle = "rgba(122,140,164,.52)"; ctx.fillText(`${Math.round(xt)}s`, X(xt), h - 3); });

    ctx.save(); ctx.beginPath(); ctx.rect(m.l, m.t - 1, pw, ph + 2); ctx.clip();
    function series(values, color, width, dash = [], endIndex = N - 1) {
      ctx.save(); ctx.setLineDash(dash); ctx.strokeStyle = color; ctx.lineWidth = width; ctx.lineJoin = "round"; ctx.lineCap = "round";
      ctx.beginPath(); let drawing = false;
      for (let i = 0; i <= endIndex; i++) {
        const v = values[i];
        if (v == null) { drawing = false; continue; }
        if (!drawing) { ctx.moveTo(X(S.t[i]), Y(v)); drawing = true; } else ctx.lineTo(X(S.t[i]), Y(v));
      }
      ctx.stroke(); ctx.restore();
    }
    if (opts.secondKey) series(S[opts.secondKey], "rgba(196,211,232,.48)", 1.35, [5, 4]);
    series(S[key], "rgba(71,224,183,.22)", 1.7);
    const i0 = sampleAt(t).i0;
    ctx.save(); ctx.shadowColor = "rgba(71,224,183,.38)"; ctx.shadowBlur = 7; series(S[key], ACCENT, 2.0, [], i0); ctx.restore();

    // Scrub cursor and dot.
    const xc = X(t); ctx.save(); ctx.setLineDash([3, 4]); ctx.strokeStyle = "rgba(255,255,255,.25)"; ctx.lineWidth = 1; ctx.beginPath(); ctx.moveTo(xc, m.t); ctx.lineTo(xc, m.t + ph); ctx.stroke(); ctx.restore();
    const cur = sampleAt(t);
    if (cur[key] != null) {
      ctx.save(); ctx.fillStyle = "#0c131d"; ctx.strokeStyle = ACCENT; ctx.lineWidth = 2; ctx.beginPath(); ctx.arc(xc, Y(cur[key]), 3.6, 0, Math.PI * 2); ctx.fill(); ctx.stroke(); ctx.restore();
    }
    if (opts.secondKey && cur[opts.secondKey] != null) {
      ctx.save(); ctx.fillStyle = "rgba(210,224,244,.9)"; ctx.beginPath(); ctx.arc(xc, Y(cur[opts.secondKey]), 2.2, 0, Math.PI * 2); ctx.fill(); ctx.restore();
    }
    ctx.restore();
  }

  function drawCharts(s) {
    drawChart(el.speed, "v", { yMax: 0.4, ticks: [0, 0.2, 0.4], secondKey: "target", yFmt: (v) => (v === 0 ? "0" : v.toFixed(1)) });
    drawChart(el.error, "ct", { yMax: 3.0, ticks: [0, 1.5, 3.0], yFmt: (v) => (v === 0 ? "0" : v.toFixed(1)) });
    drawChart(el.steer, "steer", {
      yMax: 28,
      ticks: [0, 14, 28],
      yFmt: (v) => (v === 0 ? "0" : `${Math.round(v)}`),
    });
  }

  function render() {
    const s = sampleAt(state.t);
    updatePlayingUI();
    updatePhase(s, state.t);
    updateTelemetry(s);
    drawMap(s);
    // The steering series is stored in radians; use a derived degrees series for the chart.
    const oldSteer = S.steer;
    S.steer = oldSteer.map((v) => (v * 180) / Math.PI);
    drawCharts(s);
    S.steer = oldSteer;
  }

  function showToast(msg) {
    const t = $("toast"); t.textContent = msg; t.classList.add("show"); window.clearTimeout(state.toastTimer);
    state.toastTimer = window.setTimeout(() => t.classList.remove("show"), 2200);
  }

  function setTime(t) {
    state.t = clamp(t, DATA.startT, DATA.endT);
    render();
  }

  function togglePlay() {
    if (state.t >= DATA.endT - 0.001) state.t = DATA.startT;
    state.playing = !state.playing;
    state.lastTs = null;
    render();
  }

  function restart() {
    state.t = DATA.startT; state.playing = true; state.lastTs = null; render();
  }

  // Static summary values.
  $("metricRms").textContent = fmt(DATA.metrics.lateralRmsCm, 2);
  $("metricMax").textContent = fmt(DATA.metrics.maxCrossTrackCm, 2);
  $("metricRound").textContent = fmt(DATA.metrics.maxRoundTripMs, 1);
  $("metricSolve").textContent = fmt(DATA.metrics.maxSolveMs, 1);
  $("stripCommands").textContent = DATA.metrics.acceptedCommands.toLocaleString("en-US");
  $("stripGoal").textContent = `${fmt(DATA.metrics.goalDistanceCm, 2)} cm`;
  $("insightReject").textContent = String(DATA.metrics.rejectedObservations);
  $("runHash").textContent = DATA.meta.sourceRun.slice(0, 12) + "…";
  $("speedBtn").textContent = `${state.speed}×`;

  document.querySelectorAll(".stage-btn").forEach((btn) => {
    btn.addEventListener("click", () => {
      const id = Number(btn.dataset.stage);
      state.t = DATA.stages[id - 1].t0;
      state.playing = true;
      state.lastTs = null;
      render();
    });
  });
  $("playBtn").addEventListener("click", togglePlay);
  $("restartBtn").addEventListener("click", restart);
  $("speedBtn").addEventListener("click", () => {
    const speeds = [1, 2, 4, 8];
    state.speed = speeds[(speeds.indexOf(state.speed) + 1) % speeds.length];
    $("speedBtn").textContent = `${state.speed}×`;
    showToast(`回放速度 ${state.speed}×`);
  });
  el.timeline.addEventListener("input", (e) => {
    state.playing = false; state.lastTs = null;
    const p = clamp(Number(e.target.value) / 1000, 0, 1);
    setTime(DATA.startT + p * (DATA.endT - DATA.startT));
  });
  window.addEventListener("keydown", (e) => {
    const tag = (e.target && e.target.tagName) || "";
    if (["INPUT", "TEXTAREA", "SELECT"].includes(tag)) return;
    if (e.code === "Space") {
      if (e.target.closest && e.target.closest("button, a")) return;
      e.preventDefault(); togglePlay();
    }
    if (e.code === "ArrowLeft" || e.code === "ArrowRight") {
      e.preventDefault(); state.playing = false; state.lastTs = null; setTime(state.t + (e.code === "ArrowRight" ? 1 : -1));
    }
  });
  window.addEventListener("resize", () => { window.clearTimeout(window.__resize); window.__resize = window.setTimeout(render, 120); });
  document.addEventListener("visibilitychange", () => { state.lastTs = null; });

  function frame(ts) {
    if (state.lastTs === null) state.lastTs = ts;
    const dt = Math.min(0.1, Math.max(0, (ts - state.lastTs) / 1000));
    state.lastTs = ts;
    if (state.playing) {
      state.t += dt * state.speed;
      if (state.t >= DATA.endT) { state.t = DATA.endT; state.playing = false; showToast("四段任务完成 · GOAL_VERIFIED"); }
      render();
    }
    window.requestAnimationFrame(frame);
  }

  const initialT = Number(params.get("t"));
  if (params.has("t") && Number.isFinite(initialT)) state.t = clamp(initialT, DATA.startT, DATA.endT);
  render();
  window.requestAnimationFrame(frame);

  window.__LIMO_DEMO__ = { state, setTime, togglePlay, phases, sampleAt: () => sampleAt(state.t) };
})();
