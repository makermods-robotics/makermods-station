// makermods-station dashboard. Everything shown comes from the station API; every button is a call
// to the same API the CLI uses, so the station stays the single source of truth.
//
// With a station token, open the page as /#token=<token>: the fragment never leaves the browser.
// API calls send it as a Bearer header; the stream and camera URLs get short-lived tickets.

import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import { STLLoader } from "three/examples/jsm/loaders/STLLoader.js";
import URDFLoader from "urdf-loader";

const $ = (id) => document.getElementById(id);
const TOKEN = new URLSearchParams(location.hash.slice(1)).get("token");
const HEADERS = TOKEN ? { Authorization: `Bearer ${TOKEN}` } : {};
const DEG = 180 / Math.PI;
const HISTORY_S = 15 * 60;
const COLORS = ["#4e79a7", "#f28e2b", "#e15759", "#76b7b2", "#59a14f", "#b07aa1", "#9c755f"];
// The gripper's measured range (SDK limit, rad) and the URDF jaw travel it drives (m, per jaw).
// Intermediate positions are a linear estimate: the motor-angle-to-gap curve is not calibrated.
const GRIPPER_OPEN_RAD = 1.6755, GRIPPER_HALF_GAP_M = 0.0524125;

const S = {
  status: {}, names: [], q: null, tau: null, temp: null, faults: null,
  peak: [], limits: {}, history: [], runId: null, lastRunShown: null, lastRecShown: null,
  ws: null, wsOpen: false,
};

// ── API ──
async function api(path, { method = "GET", body } = {}) {
  const opts = { method, headers: { ...HEADERS } };
  if (body !== undefined) { opts.headers["Content-Type"] = "application/json"; opts.body = JSON.stringify(body); }
  const r = await fetch(path, opts);
  const text = await r.text();
  let data = null;
  try { data = text ? JSON.parse(text) : null; } catch { data = text; }
  if (!r.ok) {
    let detail = data && data.detail !== undefined ? data.detail : text || r.statusText;
    if (Array.isArray(detail)) detail = detail.map((d) => d.msg || JSON.stringify(d)).join("; ");
    throw new Error(typeof detail === "string" ? detail : JSON.stringify(detail));
  }
  return data;
}

async function ticketQuery() {
  if (!TOKEN) return "";
  const t = await api("/v1/tickets", { method: "POST" });
  return `ticket=${encodeURIComponent(t.ticket)}`;
}

function toast(text, bad = false) {
  const el = document.createElement("div");
  el.className = "toast" + (bad ? " bad" : "");
  el.textContent = text;
  $("toasts").append(el);
  setTimeout(() => el.remove(), bad ? 9000 : 4500);
}

async function act(fn, okText) {
  try {
    const res = await fn();
    if (okText) toast(typeof okText === "function" ? okText(res) : okText);
    pollStatus();
    return res;
  } catch (e) {
    toast(e.message, true);
    return null;
  }
}

// ── live stream ──
async function connectStream() {
  let q = "";
  try { q = await ticketQuery(); } catch (e) { setConn(false, e.message); setTimeout(connectStream, 3000); return; }
  const proto = location.protocol === "https:" ? "wss" : "ws";
  const ws = new WebSocket(`${proto}://${location.host}/v1/stream?rate=30${q ? "&" + q : ""}`);
  S.ws = ws;
  ws.onopen = () => setConn(true);
  ws.onclose = (ev) => {
    setConn(false, ev.reason);
    if (S.ws === ws) setTimeout(connectStream, 2000);
  };
  ws.onmessage = (ev) => {
    const m = JSON.parse(ev.data);
    if (m.type === "status") applyStatus(m);
    else if (m.type === "joints") { S.q = m.q; S.tau = m.tau; renderJoints(); }
    else if (m.type === "telemetry") onTelemetry(m);
  };
}

function setConn(open, why) {
  S.wsOpen = open;
  const el = $("conn");
  el.textContent = open ? "live" : "reconnecting";
  el.className = "pill " + (open ? "ok" : "bad");
  el.title = open ? "Streaming from the station" : `Not connected${why ? ": " + why : ""}`;
}

async function pollStatus() {
  try { applyStatus(await api("/v1/status")); } catch (e) { /* the stream shows the outage */ }
}

// ── status ──
function applyStatus(st) {
  if (!st) return;
  S.status = { ...S.status, ...st };
  st = S.status;
  const names = st.robot && st.robot.joints;
  if (names && names.join() !== S.names.join()) { S.names = names; buildJointRows(); }
  if (st.api && st.api.version) $("version").textContent = "v" + st.api.version;

  const state = st.state || "unavailable";
  const phase = st.phase ? ` · ${st.phase}` : "";
  const stateEl = $("state");
  stateEl.textContent = state + phase;
  stateEl.className = "pill " + ({ idle: "ok", running: "live", stopping: "warn", recording: "warn" }[state] || "bad");

  const tq = st.torque || "unknown";
  const tEl = $("torque");
  tEl.textContent = `torque ${tq}`;
  tEl.className = "pill " + (tq === "off" ? "ok" : tq === "on" ? "live" : "warn");

  if (st.loop_hz !== undefined && st.loop_hz !== null) {
    $("loop").textContent = `${Number(st.loop_hz).toFixed(0)} Hz`;
    $("loop").title = `Arm loop rate${st.loop_gap_max_ms ? `, longest gap ${st.loop_gap_max_ms} ms` : ""}`;
  }

  const msg = st.fault || st.message;
  $("message").hidden = !msg;
  $("message").textContent = msg || "";
  $("message").className = "message" + (st.fault || ["recovery", "fault", "offline", "unavailable"].includes(state) ? " bad" : "");

  const idle = state === "idle" && tq === "off";
  const running = state === "running" || state === "stopping" || !!st.run;
  $("run-start").disabled = !idle;
  $("run-stop").disabled = !(running || state === "recovery");
  $("rec-start").disabled = !idle;
  $("rec-stop").disabled = state !== "recording";
  $("recovery").hidden = !["recovery", "fault", "offline"].includes(state);

  const run = st.run;
  if (run) {
    if (run.id !== S.runId) { S.runId = run.id; S.peak = S.names.map(() => null); }
    const total = run.loops ? `/${run.loops}` : "";
    $("run-info").textContent = `${run.trajectory} · loop ${run.loop}${total} · ${fmtDuration(run.elapsed_s)} · ×${run.speed}`;
  } else {
    $("run-info").textContent = "";
  }
  const rec = st.recording;
  $("rec-info").textContent = rec ? `recording ${rec.name} · ${fmtDuration(rec.elapsed_s)} · ${rec.samples} samples` : "";

  const lr = st.last_run;
  if (lr && lr.id !== S.lastRunShown) { S.lastRunShown = lr.id; showLastRun(lr); }
  const lrec = st.last_recording;
  const recKey = lrec ? `${lrec.name}|${lrec.saved}|${lrec.reason}` : null;
  if (recKey && recKey !== S.lastRecShown) {
    const first = S.lastRecShown === null;
    S.lastRecShown = recKey;
    if (!first) {
      toast(lrec.saved ? `Saved recording ${lrec.name}` : `Recording ${lrec.name} not saved: ${lrec.reason}`, !lrec.saved);
      loadTrajectories(lrec.saved ? lrec.name : null);
    }
  }
}

function fmtDuration(s) {
  if (s === null || s === undefined) return "";
  s = Math.round(s);
  const h = Math.floor(s / 3600), m = Math.floor((s % 3600) / 60), sec = s % 60;
  return h ? `${h}h ${String(m).padStart(2, "0")}m` : m ? `${m}m ${String(sec).padStart(2, "0")}s` : `${sec}s`;
}

async function showLastRun(lr) {
  const box = $("last-run");
  box.innerHTML = "";
  const head = document.createElement("div");
  head.innerHTML = `Last run <b></b>: <span></span>`;
  head.querySelector("b").textContent = `${lr.trajectory}, ${lr.loops_completed} loop(s)`;
  head.querySelector("span").textContent = `${lr.stop_reason} → ${lr.result}`;
  box.append(head);
  try {
    const d = await api(`/v1/runs/${encodeURIComponent(lr.id)}`);
    if (d.limits && d.limits.joint_temp_c) S.limits = d.limits.joint_temp_c;
    const peaks = Object.entries(d.peak_temp_c || {}).map(([n, t]) => `${n} ${t}°`).join(" · ");
    const line = document.createElement("div");
    line.textContent = `${fmtDuration(d.duration_s)} · peak temperature: ${peaks}`;
    box.append(line);
    const a = document.createElement("a");
    a.textContent = "Download CSV";
    a.onclick = () => download(`/v1/runs/${encodeURIComponent(lr.id)}.csv`, `${lr.id}.csv`);
    box.append(a);
    renderJoints();
  } catch (e) { /* summary not written yet */ }
}

async function download(path, filename) {
  try {
    const r = await fetch(path, { headers: HEADERS });
    if (!r.ok) throw new Error(`${r.status} ${r.statusText}`);
    const url = URL.createObjectURL(await r.blob());
    const a = document.createElement("a");
    a.href = url; a.download = filename; a.click();
    setTimeout(() => URL.revokeObjectURL(url), 5000);
  } catch (e) { toast(`Download failed: ${e.message}`, true); }
}

// ── actuators ──
const fixed = (v, n) => { const t = v.toFixed(n); return /^-0\.?0*$/.test(t) ? t.slice(1) : t; };

function limitFor(name) {
  if (S.limits[name] !== undefined) return S.limits[name];
  return name === "gripper" ? 55 : 70;
}

function buildJointRows() {
  const body = $("joints");
  body.innerHTML = "";
  S.peak = S.names.map(() => null);
  S.names.forEach((n, i) => {
    const tr = document.createElement("tr");
    tr.innerHTML = `<td><span class="name"><span class="dot"></span><span class="jn"></span><span class="fault"></span></span></td>
      <td class="num q">–</td><td class="num tau">–</td>
      <td><div class="tbar"><div class="track"><div class="fill"></div></div><span class="t">–</span></div></td>
      <td class="num peak">–</td>`;
    tr.querySelector(".dot").style.background = COLORS[i % COLORS.length];
    tr.querySelector(".jn").textContent = n;
    body.append(tr);
  });
  $("legend").innerHTML = "";
  S.names.forEach((n, i) => {
    const s = document.createElement("span");
    s.innerHTML = `<span class="dot"></span>`;
    s.querySelector(".dot").style.background = COLORS[i % COLORS.length];
    s.append(n);
    $("legend").append(s);
  });
}

function renderJoints() {
  const rows = $("joints").children;
  S.names.forEach((n, i) => {
    const tr = rows[i];
    if (!tr) return;
    const q = S.q && S.q[i], tau = S.tau && S.tau[i], t = S.temp && S.temp[i];
    tr.querySelector(".q").textContent = q === null || q === undefined ? "–" : `${fixed(q * DEG, 1)}°`;
    tr.querySelector(".tau").textContent = tau === null || tau === undefined ? "–" : `${fixed(tau, 2)} N·m`;
    const lim = limitFor(n);
    const fill = tr.querySelector(".fill");
    if (t === null || t === undefined) {
      tr.querySelector(".t").textContent = "–";
      fill.style.width = "0";
    } else {
      tr.querySelector(".t").textContent = `${t.toFixed(0)} °C`;
      fill.style.width = `${Math.max(0, Math.min(100, (t / lim) * 100))}%`;
      fill.className = "fill" + (t >= lim - 5 ? " bad" : t >= lim - 15 ? " warn" : "");
    }
    const p = S.peak[i];
    tr.querySelector(".peak").textContent = p === null || p === undefined ? "–" : `${p.toFixed(0)} °C`;
    const f = S.faults && S.faults[i];
    tr.querySelector(".fault").textContent = f ? `fault ${f}` : "";
  });
}

function onTelemetry(m) {
  if (m.loop_hz !== null && m.loop_hz !== undefined) $("loop").textContent = `${Number(m.loop_hz).toFixed(0)} Hz`;
  if (!m.temp) return;
  S.temp = m.temp;
  S.faults = m.faults;
  m.temp.forEach((t, i) => {
    if (t !== null && t !== undefined && (S.peak[i] === null || S.peak[i] === undefined || t > S.peak[i])) S.peak[i] = t;
  });
  const now = Date.now() / 1000;
  S.history.push({ t: now, temp: m.temp.slice() });
  while (S.history.length && S.history[0].t < now - HISTORY_S) S.history.shift();
  renderJoints();
  drawChart();
}

// ── temperature chart ──
function drawChart() {
  const c = $("chart");
  const dpr = window.devicePixelRatio || 1;
  const w = c.clientWidth, h = c.clientHeight;
  if (c.width !== Math.round(w * dpr) || c.height !== Math.round(h * dpr)) { c.width = Math.round(w * dpr); c.height = Math.round(h * dpr); }
  const g = c.getContext("2d");
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.clearRect(0, 0, w, h);
  const css = getComputedStyle(document.documentElement);
  const muted = css.getPropertyValue("--muted").trim(), line = css.getPropertyValue("--line").trim();
  const danger = css.getPropertyValue("--danger").trim();
  const pad = { l: 34, r: 8, t: 8, b: 18 };
  const now = Date.now() / 1000;
  const tMin = now - HISTORY_S;
  let lo = 20, hi = 75;
  for (const p of S.history) for (const v of p.temp) if (v !== null) { lo = Math.min(lo, v - 2); hi = Math.max(hi, v + 2); }
  const x = (t) => pad.l + ((t - tMin) / HISTORY_S) * (w - pad.l - pad.r);
  const y = (v) => pad.t + (1 - (v - lo) / (hi - lo)) * (h - pad.t - pad.b);
  g.font = "11px system-ui, sans-serif";
  g.fillStyle = muted; g.strokeStyle = line; g.lineWidth = 1;
  for (let v = Math.ceil(lo / 10) * 10; v <= hi; v += 10) {
    g.beginPath(); g.moveTo(pad.l, y(v)); g.lineTo(w - pad.r, y(v)); g.stroke();
    g.fillText(`${v}°`, 4, y(v) + 4);
  }
  for (let m = 0; m <= 15; m += 5) g.fillText(m ? `-${m}m` : "now", x(now - m * 60) - (m ? 12 : 22), h - 4);
  g.setLineDash([5, 4]); g.strokeStyle = danger;
  g.beginPath(); g.moveTo(pad.l, y(70)); g.lineTo(w - pad.r, y(70)); g.stroke();
  g.setLineDash([]);
  S.names.forEach((_, i) => {
    g.strokeStyle = COLORS[i % COLORS.length]; g.lineWidth = 1.6; g.beginPath();
    let started = false;
    for (const p of S.history) {
      const v = p.temp[i];
      if (v === null || v === undefined) { started = false; continue; }
      if (!started) { g.moveTo(x(p.t), y(v)); started = true; } else g.lineTo(x(p.t), y(v));
    }
    g.stroke();
  });
}

// ── trajectories ──
async function loadTrajectories(select) {
  try {
    const list = await api("/v1/trajectories");
    const sel = $("traj");
    const keep = select || sel.value || (list.find((t) => t.name === "stress1") ? "stress1" : "default");
    sel.innerHTML = "";
    for (const t of list) {
      const o = document.createElement("option");
      o.value = t.name;
      o.textContent = `${t.name} (${t.duration.toFixed(1)} s${t.source === "built-in" ? ", built-in" : ""})`;
      sel.append(o);
    }
    if ([...sel.options].some((o) => o.value === keep)) sel.value = keep;
  } catch (e) { toast(`Could not list trajectories: ${e.message}`, true); }
}

// ── buttons ──
function wire() {
  $("run-start").onclick = () => {
    const trajectory = $("traj").value;
    const speed = Number($("speed").value);
    const loopsText = $("loops").value.trim();
    const loops = loopsText ? Number(loopsText) : null;
    if (!trajectory) return toast("Pick a trajectory", true);
    if (!(speed > 0 && speed <= 1)) return toast("Speed must be between 0 and 1", true);
    if (loops !== null && !(Number.isInteger(loops) && loops >= 1)) return toast("Loops must be a whole number ≥ 1", true);
    const what = `${trajectory} at ×${speed}, ${loops ? `${loops} loop(s)` : "until stopped"}`;
    if (!confirm(`The arm will move: ${what}.\n\nIt must be at the folded rest pose. Clear the area around the arm.`)) return;
    act(() => api("/v1/run", { method: "POST", body: { trajectory, speed, loops } }), `Started ${what}`);
  };
  $("run-stop").onclick = () => act(() => api("/v1/stop", { method: "POST" }), "Stopping: returning to rest");
  $("rec-start").onclick = () => {
    const name = $("rec-name").value.trim();
    if (!/^[A-Za-z0-9_-]{1,64}$/.test(name)) return toast("Name: letters, digits, - and _ only", true);
    if (!confirm("Torque turns OFF while recording: the arm drops unless you hold it.\n\nHold the arm, then press OK.")) return;
    act(async () => {
      try {
        return await api("/v1/record/start", { method: "POST", body: { name } });
      } catch (e) {
        if (/exist/i.test(e.message) && confirm(`${e.message}\n\nOverwrite it?`)) {
          return api("/v1/record/start", { method: "POST", body: { name, overwrite: true } });
        }
        throw e;
      }
    }, `Recording ${name}: guide the arm, finish at rest`);
  };
  $("rec-stop").onclick = () => act(() => api("/v1/record/stop", { method: "POST" }),
    (r) => (r && r.samples ? `Saved ${r.name || ""}: ${r.samples} samples` : "Recording stopped"));
  $("btn-connect").onclick = () => act(() => api("/v1/connect", { method: "POST", body: { clear_faults: false } }), "Reconnecting");
  $("btn-clear").onclick = () => act(() => api("/v1/faults/clear", { method: "POST" }), "Faults cleared");
  $("btn-release").onclick = () => {
    if (!confirm("Release torque now?\n\nIf the arm is not resting on its base it will DROP. Support it first.")) return;
    act(() => api("/v1/release", { method: "POST", body: { confirm: true } }), "Torque released");
  };
}

// ── cameras ──
async function loadCameras() {
  let cams = [];
  try { cams = await api("/v1/cameras"); } catch (e) { $("cams").textContent = `No cameras: ${e.message}`; return; }
  const box = $("cams");
  box.innerHTML = "";
  for (const cam of cams) {
    const fig = document.createElement("figure");
    const img = document.createElement("img");
    img.alt = cam.name || cam.id;
    const cap = document.createElement("figcaption");
    cap.innerHTML = `<span></span><span class="fps"></span>`;
    cap.firstChild.textContent = cam.name || cam.id;
    fig.append(img, cap);
    box.append(fig);
    const start = async () => {
      try { const q = await ticketQuery(); img.src = `/v1/cameras/${encodeURIComponent(cam.id)}/mjpeg${q ? "?" + q : ""}`; }
      catch (e) { setTimeout(start, 3000); }
    };
    img.onerror = () => setTimeout(start, 3000);
    start();
  }
  setInterval(async () => {
    try {
      const info = await api("/v1/cameras");
      info.forEach((c, i) => {
        const el = box.children[i] && box.children[i].querySelector(".fps");
        if (el) el.textContent = c.error ? c.error : c.active ? `${c.fps.toFixed(0)} fps` : "";
      });
    } catch { /* ignore */ }
  }, 5000);
}

// ── robot model ──
function startViewer() {
  const host = $("viewer");
  const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
  renderer.setPixelRatio(window.devicePixelRatio || 1);
  host.append(renderer.domElement);
  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(40, 1, 0.01, 20);
  camera.up.set(0, 0, 1);
  camera.position.set(0.7, -0.7, 0.55);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.target.set(0, 0, 0.15);
  controls.update();
  scene.add(new THREE.HemisphereLight(0xffffff, 0x8899aa, 1.6));
  const sun = new THREE.DirectionalLight(0xffffff, 1.6);
  sun.position.set(1, -1, 2);
  scene.add(sun);
  const grid = new THREE.GridHelper(1, 20, 0x8a96a3, 0xc4ccd4);
  grid.rotation.x = Math.PI / 2;
  scene.add(grid);

  const resize = () => {
    const w = host.clientWidth, h = host.clientHeight;
    renderer.setSize(w, h);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
  };
  new ResizeObserver(resize).observe(host);
  resize();

  const wrapper = new THREE.Group();
  wrapper.rotation.x = Math.PI / 2;   // the CAD export is Y-up; the scene is Z-up
  scene.add(wrapper);

  const material = new THREE.MeshStandardMaterial({ color: 0x5b6470, metalness: 0.15, roughness: 0.6 });
  const loader = new URDFLoader();
  loader.fetchOptions = { headers: HEADERS };
  loader.loadMeshCb = (path, _manager, _urdfMaterial, done) => {
    fetch(path, { headers: HEADERS })
      .then((r) => { if (!r.ok) throw new Error(`${r.status} ${path}`); return r.arrayBuffer(); })
      .then((buf) => done(new THREE.Mesh(new STLLoader().parse(buf), material)))
      .catch((err) => done(null, err));
  };

  let robot = null, armJoints = [], shown = null;
  loader.load("/v1/robot/urdf", (r) => {
    robot = r;
    wrapper.add(robot);
    armJoints = Object.values(robot.joints).filter((j) => j.jointType === "revolute");
    $("viewer-note").textContent = "live from the arm · drag to orbit";
    setTimeout(() => {
      const box = new THREE.Box3().setFromObject(wrapper);
      if (!box.isEmpty()) {
        const c = box.getCenter(new THREE.Vector3());
        controls.target.copy(c);
        const size = box.getSize(new THREE.Vector3()).length();
        camera.position.set(c.x + size * 1.1, c.y - size * 1.1, c.z + size * 0.7);
        controls.update();
      }
    }, 1500);
  }, undefined, (err) => { $("viewer-note").textContent = `model failed to load: ${err && err.message ? err.message : err}`; });

  const tick = () => {
    requestAnimationFrame(tick);
    if (robot && S.q) {
      if (!shown || shown.length !== S.q.length) shown = S.q.map((v) => v ?? 0);
      S.q.forEach((v, i) => { if (v !== null && v !== undefined) shown[i] += (v - shown[i]) * 0.5; });
      armJoints.forEach((j, i) => { if (i < shown.length && S.names[i] !== "gripper") robot.setJointValue(j.name, shown[i]); });
      const gi = S.names.indexOf("gripper");
      if (gi >= 0 && robot.joints.gripper_left_joint) {
        const frac = Math.max(0, Math.min(1, -shown[gi] / GRIPPER_OPEN_RAD));
        robot.setJointValue("gripper_left_joint", frac * GRIPPER_HALF_GAP_M);
        const right = robot.joints.gripper_right_joint;
        if (right && !right.mimicJoint) robot.setJointValue("gripper_right_joint", frac * GRIPPER_HALF_GAP_M);
      }
    }
    controls.update();
    renderer.render(scene, camera);
  };
  tick();
}

// ── start ──
wire();
setConn(false);
pollStatus();
setInterval(pollStatus, 1000);
connectStream();
loadTrajectories();
loadCameras();
startViewer();
window.addEventListener("resize", drawChart);
