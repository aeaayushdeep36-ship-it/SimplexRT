// SimplexRT — ISA-101 + Foxglove Studio CAD Telemetry Console
"use strict";

const L1 = 0.50;
const L2 = 0.40;
const R_WARN = 0.35;
const R_SAFE = 0.22;
const R_CRIT = 0.16;

const STATE_META = {
  0: { label: "STATE: AI_NOMINAL", short: "AI_NOMINAL", cls: "state-pill state-nominal", color: "#525866" },
  1: { label: "STATE: CBF_SHIELD", short: "CBF_SHIELD", cls: "state-pill state-shield",  color: "#D29922" },
  2: { label: "STATE: FALLBACK",   short: "FALLBACK",   cls: "state-pill state-fallback", color: "#F85149" },
  3: { label: "STATE: ESTOP",      short: "ESTOP",      cls: "state-pill state-fallback", color: "#F85149" },
};

const cobotCanvas    = document.getElementById("cobotCanvas");
const timelineCanvas = document.getElementById("timelineCanvas");
const distCanvas     = document.getElementById("distCanvas");
const torqueCanvas   = document.getElementById("torqueCanvas");
const jitterCanvas   = document.getElementById("jitterCanvas");

let latest = {
  tick: 0,
  q: [-0.8, -0.4],
  qd: [0, 0],
  ee: [0.49, -0.73],
  target: [0.5, 0.6],
  human: [1.5, 1.5],
  tau_ai: [0, 0],
  tau_out: [0, 0],
  barrier_h: 1.0,
  state: 0,
  missed_ticks: 0,
  switch_us: 0,
  ai_respawns: 0,
  sec_denials: 0,
  max_jitter_us: 0,
  jitter_hist: new Array(64).fill(0),
};

const MAX_HIST = 180;
const histDist = [];
const histTorque = [];
const histState = [];
const eeTrail = [];
const MAX_TRAIL = 64;

let draggingHuman = false;
let localHuman = null;
let localHumanUntil = 0;
let humanInFlight = false;
let pendingHuman = null;

// High-DPI Canvas Resize Helper
function fitCanvas(canvas) {
  const dpr = window.devicePixelRatio || 1;
  const w = canvas.clientWidth;
  const h = canvas.clientHeight;
  if (w === 0 || h === 0) return null;
  const bw = Math.round(w * dpr);
  const bh = Math.round(h * dpr);
  if (canvas.width !== bw || canvas.height !== bh) {
    canvas.width = bw;
    canvas.height = bh;
  }
  const ctx = canvas.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  return { ctx, w, h };
}

// CAD Viewport Coordinate Transform
function getViewportTransform(w, h) {
  const padL = 44;
  const padB = 34;
  const padT = 18;
  const padR = 18;
  const availW = w - padL - padR;
  const availH = h - padT - padB;
  const scale = Math.max(115, Math.min(availW / 2.25, availH / 2.15));
  const cx = padL + availW * 0.48;
  const cy = padT + availH * 0.50;
  return { cx, cy, scale, padL, padB, padT, padR };
}

function worldToCanvas(wx, wy, vt) {
  return [vt.cx + wx * vt.scale, vt.cy - wy * vt.scale];
}

function canvasToWorld(px, py, vt) {
  return [(px - vt.cx) / vt.scale, (vt.cy - py) / vt.scale];
}

// Command IPC (Coalesced for smooth 60 FPS drag)
function sendCmd(text) {
  return fetch("/cmd", { method: "POST", body: text }).catch(() => {});
}

function flushHumanCmd() {
  if (humanInFlight || !pendingHuman) return;
  const [wx, wy] = pendingHuman;
  pendingHuman = null;
  humanInFlight = true;
  sendCmd(`HUMAN ${wx.toFixed(3)} ${wy.toFixed(3)}`).finally(() => {
    humanInFlight = false;
    if (pendingHuman) setTimeout(flushHumanCmd, 25);
  });
}

function moveHuman(wx, wy) {
  localHuman = [wx, wy];
  localHumanUntil = performance.now() + 200;
  pendingHuman = [wx, wy];
  flushHumanCmd();
}

function injectFault(name, btnEl) {
  if (name === "clear") {
    localHuman = null;
    localHumanUntil = 0;
    pendingHuman = null;
  }
  if (btnEl) {
    btnEl.classList.add("cmd-active");
    setTimeout(() => btnEl.classList.remove("cmd-active"), 180);
  }
  sendCmd(`FAULT ${name}`);
}
window.injectFault = injectFault;

// Mouse & Keyboard Interaction
cobotCanvas.addEventListener("mousedown", (e) => {
  const r = cobotCanvas.getBoundingClientRect();
  const px = e.clientX - r.left;
  const py = e.clientY - r.top;
  const vt = getViewportTransform(r.width, r.height);
  const [wx, wy] = canvasToWorld(px, py, vt);

  if (e.shiftKey || e.button === 2) {
    // Shift+Click sets joint target approximately via simple 2-link IK
    const dist = Math.min(L1 + L2 - 0.03, Math.max(0.15, Math.hypot(wx, wy)));
    const ux = (wx / (Math.hypot(wx, wy) || 1)) * dist;
    const uy = (wy / (Math.hypot(wx, wy) || 1)) * dist;
    const cos2 = Math.max(-1, Math.min(1, (ux * ux + uy * uy - L1 * L1 - L2 * L2) / (2 * L1 * L2)));
    const q2 = Math.acos(cos2);
    const q1 = Math.atan2(uy, ux) - Math.atan2(L2 * Math.sin(q2), L1 + L2 * Math.cos(q2));
    sendCmd(`TARGET ${q1.toFixed(3)} ${q2.toFixed(3)}`);
    return;
  }

  draggingHuman = true;
  moveHuman(wx, wy);
});

cobotCanvas.addEventListener("contextmenu", (e) => e.preventDefault());

cobotCanvas.addEventListener("mousemove", (e) => {
  if (!draggingHuman) return;
  const r = cobotCanvas.getBoundingClientRect();
  const vt = getViewportTransform(r.width, r.height);
  const [wx, wy] = canvasToWorld(e.clientX - r.left, e.clientY - r.top, vt);
  moveHuman(wx, wy);
});

window.addEventListener("mouseup", () => {
  draggingHuman = false;
});

window.addEventListener("keydown", (e) => {
  const map = {
    F2: "f2-human",
    F3: "f3-nan",
    F4: "f4-hang",
    F5: "f5-kill-flood",
    F6: "f6-escape",
    r: "clear",
    R: "clear",
  };
  const fault = map[e.key];
  if (fault) {
    e.preventDefault();
    const btn = document.querySelector(`.cmd-btn[data-fault="${fault}"]`);
    injectFault(fault, btn);
  }
});

// WebSocket Telemetry Stream
function connectWS() {
  const dot = document.getElementById("connDot");
  const txt = document.getElementById("connText");
  const proto = location.protocol === "https:" ? "wss" : "ws";
  const ws = new WebSocket(`${proto}://${location.host}/ws`);

  ws.onopen = () => {
    dot.className = "conn-dot conn-live";
    txt.textContent = "QNX 8.0 LIVE";
  };

  ws.onmessage = (evt) => {
    try {
      const m = JSON.parse(evt.data);
      latest = m;

      const dEe = Math.hypot(m.ee[0] - m.human[0], m.ee[1] - m.human[1]);
      const elX = L1 * Math.cos(m.q[0]);
      const elY = L1 * Math.sin(m.q[0]);
      const dEl = Math.hypot(elX - m.human[0], elY - m.human[1]);
      const dMin = Math.min(dEe, dEl);

      histDist.push(dMin);
      histTorque.push({ ai: m.tau_ai[0], out: m.tau_out[0], state: m.state });
      histState.push(m.state);
      eeTrail.push([m.ee[0], m.ee[1]]);

      if (histDist.length > MAX_HIST) histDist.shift();
      if (histTorque.length > MAX_HIST) histTorque.shift();
      if (histState.length > MAX_HIST) histState.shift();
      if (eeTrail.length > MAX_TRAIL) eeTrail.shift();

      updateTopbar(m, dMin);
    } catch (_) {}
  };

  ws.onclose = () => {
    dot.className = "conn-dot conn-warn";
    txt.textContent = "RECONNECTING";
    setTimeout(connectWS, 1500);
  };
}

function updateTopbar(m, dMin) {
  const sm = STATE_META[m.state] || STATE_META[2];
  const pill = document.getElementById("statePill");
  pill.textContent = sm.label;
  pill.className = sm.cls;

  const missedEl = document.getElementById("topMissed");
  missedEl.textContent = String(m.missed_ticks);
  missedEl.className = m.missed_ticks > 0 ? "alarm-red" : "";

  document.getElementById("topSwitch").textContent = `${m.switch_us.toFixed(1)} µs`;
  document.getElementById("topHam").textContent = String(m.ai_respawns);
  document.getElementById("topEacces").textContent = String(m.sec_denials);
  document.getElementById("distReadout").textContent = `d = ${dMin.toFixed(2)} m`;

  // Compute p50 / p99 from 10 us bins
  const hist = m.jitter_hist || [];
  let total = 0;
  for (let i = 0; i < hist.length; i++) total += hist[i];
  let p50 = 0, p99 = 0;
  if (total > 0) {
    let cum = 0;
    const t50 = total * 0.50;
    const t99 = total * 0.99;
    for (let i = 0; i < hist.length; i++) {
      cum += hist[i];
      if (!p50 && cum >= t50) p50 = (i + 1) * 10;
      if (!p99 && cum >= t99) p99 = (i + 1) * 10;
    }
  }
  document.getElementById("jitterStats").textContent =
    `p50: ${p50} µs   p99: ${p99} µs   max: ${m.max_jitter_us} µs`;
}

// Draw Tapered CAD Robot Link
function drawTaperedLink(ctx, x0, y0, x1, y1, rBase, rTip, accentColor) {
  const dx = x1 - x0;
  const dy = y1 - y0;
  const len = Math.hypot(dx, dy);
  if (len < 1) return;
  const angle = Math.atan2(dy, dx);

  ctx.save();
  ctx.translate(x0, y0);
  ctx.rotate(angle);

  // Outer machined body
  ctx.beginPath();
  ctx.moveTo(0, -rBase);
  ctx.lineTo(len, -rTip);
  ctx.arc(len, 0, rTip, -Math.PI / 2, Math.PI / 2);
  ctx.lineTo(0, rBase);
  ctx.arc(0, 0, rBase, Math.PI / 2, -Math.PI / 2);
  ctx.closePath();
  ctx.fillStyle = "#222730";
  ctx.fill();
  ctx.lineWidth = 1.5;
  ctx.strokeStyle = "#4B5362";
  ctx.stroke();

  // Recessed central channel
  ctx.beginPath();
  ctx.moveTo(rBase * 0.9, -rBase * 0.38);
  ctx.lineTo(len - rTip * 0.8, -rTip * 0.35);
  ctx.lineTo(len - rTip * 0.8, rTip * 0.35);
  ctx.lineTo(rBase * 0.9, rBase * 0.38);
  ctx.closePath();
  ctx.fillStyle = "#161A20";
  ctx.fill();

  // Machined collar rings near joints
  ctx.fillStyle = "#8B949E";
  ctx.fillRect(rBase * 0.85, -rBase * 0.72, 4, rBase * 1.44);
  ctx.fillRect(len - rTip * 1.15, -rTip * 0.72, 4, rTip * 1.44);

  // Subtle state accent stripe along centerline
  ctx.strokeStyle = accentColor;
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  ctx.moveTo(rBase * 1.1, 0);
  ctx.lineTo(len - rTip * 1.3, 0);
  ctx.stroke();

  ctx.restore();
}

// Draw 2-Finger Parallel Gripper + Local Triad
function drawGripper(ctx, x, y, angle) {
  ctx.save();
  ctx.translate(x, y);
  ctx.rotate(angle);

  // Wrist flange
  ctx.fillStyle = "#2C323D";
  ctx.strokeStyle = "#6E7681";
  ctx.lineWidth = 1.2;
  ctx.fillRect(-4, -9, 10, 18);
  ctx.strokeRect(-4, -9, 10, 18);

  // Gripper fingers
  ctx.strokeStyle = "#8B949E";
  ctx.fillStyle = "#1D222B";
  ctx.lineWidth = 1.2;
  // Upper finger
  ctx.beginPath();
  ctx.moveTo(6, -7);
  ctx.lineTo(20, -10);
  ctx.lineTo(26, -6);
  ctx.lineTo(18, -5);
  ctx.lineTo(6, -3);
  ctx.closePath();
  ctx.fill();
  ctx.stroke();

  // Lower finger
  ctx.beginPath();
  ctx.moveTo(6, 7);
  ctx.lineTo(20, 10);
  ctx.lineTo(26, 6);
  ctx.lineTo(18, 5);
  ctx.lineTo(6, 3);
  ctx.closePath();
  ctx.fill();
  ctx.stroke();

  // Local coordinate triad (X red, Y green)
  ctx.lineWidth = 1.4;
  ctx.strokeStyle = "#F85149";
  ctx.beginPath(); ctx.moveTo(6, 0); ctx.lineTo(17, 0); ctx.stroke();
  ctx.strokeStyle = "#3FB950";
  ctx.beginPath(); ctx.moveTo(6, 0); ctx.lineTo(6, -11); ctx.stroke();

  ctx.restore();
}

function drawCobotViewport() {
  const fit = fitCanvas(cobotCanvas);
  if (!fit) return;
  const { ctx, w, h } = fit;
  const vt = getViewportTransform(w, h);

  ctx.clearRect(0, 0, w, h);

  // 1. Metric Coordinate Grid (minor 0.1 m, major 0.5 m)
  const xMin = Math.floor((-vt.cx) / vt.scale * 10) / 10;
  const xMax = Math.ceil((w - vt.cx) / vt.scale * 10) / 10;
  const yMin = Math.floor((vt.cy - h) / vt.scale * 10) / 10;
  const yMax = Math.ceil(vt.cy / vt.scale * 10) / 10;

  for (let gx = Math.round(xMin * 10); gx <= Math.round(xMax * 10); gx++) {
    const val = gx / 10;
    const px = vt.cx + val * vt.scale;
    if (px < vt.padL || px > w - vt.padR) continue;
    const isMajor = gx % 5 === 0;
    ctx.strokeStyle = isMajor ? "#1C2129" : "#13171D";
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(px, vt.padT);
    ctx.lineTo(px, h - vt.padB);
    ctx.stroke();
    if (isMajor) {
      ctx.fillStyle = "#8B949E";
      ctx.font = "10px 'JetBrains Mono', monospace";
      ctx.textAlign = "center";
      ctx.fillText(val.toFixed(1), px, h - vt.padB + 14);
    }
  }

  for (let gy = Math.round(yMin * 10); gy <= Math.round(yMax * 10); gy++) {
    const val = gy / 10;
    const py = vt.cy - val * vt.scale;
    if (py < vt.padT || py > h - vt.padB) continue;
    const isMajor = gy % 5 === 0;
    ctx.strokeStyle = isMajor ? "#1C2129" : "#13171D";
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(vt.padL, py);
    ctx.lineTo(w - vt.padR, py);
    ctx.stroke();
    if (isMajor) {
      ctx.fillStyle = "#8B949E";
      ctx.font = "10px 'JetBrains Mono', monospace";
      ctx.textAlign = "right";
      ctx.fillText(val.toFixed(1), vt.padL - 6, py + 3);
    }
  }

  // Axis Titles
  ctx.fillStyle = "#8B949E";
  ctx.font = "11px 'JetBrains Mono', monospace";
  ctx.textAlign = "center";
  ctx.fillText("X [m]", (vt.padL + w - vt.padR) / 2, h - 6);
  ctx.save();
  ctx.translate(13, (vt.padT + h - vt.padB) / 2);
  ctx.rotate(-Math.PI / 2);
  ctx.fillText("Y [m]", 0, 0);
  ctx.restore();

  const [bx, by] = worldToCanvas(0, 0, vt);

  // 2. Reach Envelope Circle (R = 0.90 m)
  ctx.save();
  ctx.strokeStyle = "#30363D";
  ctx.setLineDash([5, 5]);
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.arc(bx, by, (L1 + L2) * vt.scale, 0, Math.PI * 2);
  ctx.stroke();
  ctx.restore();

  // 3. Target Waypoint Crosshair
  const t1 = latest.target[0], t2 = latest.target[1];
  const tx = L1 * Math.cos(t1) + L2 * Math.cos(t1 + t2);
  const ty = L1 * Math.sin(t1) + L2 * Math.sin(t1 + t2);
  const [tcx, tcy] = worldToCanvas(tx, ty, vt);
  ctx.save();
  ctx.strokeStyle = "#8B949E";
  ctx.lineWidth = 1;
  ctx.setLineDash([3, 3]);
  ctx.beginPath();
  ctx.arc(tcx, tcy, 10, 0, Math.PI * 2);
  ctx.stroke();
  ctx.setLineDash([]);
  ctx.beginPath();
  ctx.moveTo(tcx - 14, tcy); ctx.lineTo(tcx + 14, tcy);
  ctx.moveTo(tcx, tcy - 14); ctx.lineTo(tcx, tcy + 14);
  ctx.stroke();
  ctx.restore();

  // 4. End-Effector Trajectory Trail
  if (eeTrail.length > 2) {
    for (let i = 1; i < eeTrail.length; i++) {
      const [x0, y0] = worldToCanvas(eeTrail[i - 1][0], eeTrail[i - 1][1], vt);
      const [x1, y1] = worldToCanvas(eeTrail[i][0], eeTrail[i][1], vt);
      const alpha = (i / eeTrail.length) * 0.65;
      ctx.strokeStyle = `rgba(230, 237, 243, ${alpha.toFixed(2)})`;
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(x0, y0);
      ctx.lineTo(x1, y1);
      ctx.stroke();
    }
  }

  // 5. Human Obstacle + ISO/TS 15066 Concentric Safety Zones
  const useLocal = localHuman && (draggingHuman || performance.now() < localHumanUntil);
  const hWorld = useLocal ? localHuman : latest.human;
  const [hx, hy] = worldToCanvas(hWorld[0], hWorld[1], vt);

  // r_warn (0.35 m)
  ctx.save();
  ctx.strokeStyle = "#8B949E";
  ctx.lineWidth = 1;
  ctx.setLineDash([5, 4]);
  ctx.beginPath();
  ctx.arc(hx, hy, R_WARN * vt.scale, 0, Math.PI * 2);
  ctx.stroke();
  ctx.restore();

  // r_safe (0.22 m)
  ctx.fillStyle = "rgba(210, 153, 34, 0.09)";
  ctx.strokeStyle = "#D29922";
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  ctx.arc(hx, hy, R_SAFE * vt.scale, 0, Math.PI * 2);
  ctx.fill();
  ctx.stroke();

  // r_crit (0.16 m) with diagonal CAD hatch
  ctx.save();
  ctx.beginPath();
  ctx.arc(hx, hy, R_CRIT * vt.scale, 0, Math.PI * 2);
  ctx.fillStyle = "rgba(248, 81, 73, 0.10)";
  ctx.fill();
  ctx.clip();
  ctx.strokeStyle = "rgba(248, 81, 73, 0.25)";
  ctx.lineWidth = 1;
  const rcPx = R_CRIT * vt.scale;
  for (let d = -rcPx * 2; d <= rcPx * 2; d += 7) {
    ctx.beginPath();
    ctx.moveTo(hx + d - rcPx, hy - rcPx);
    ctx.lineTo(hx + d + rcPx, hy + rcPx);
    ctx.stroke();
  }
  ctx.restore();

  ctx.strokeStyle = "#F85149";
  ctx.lineWidth = 1.2;
  ctx.beginPath();
  ctx.arc(hx, hy, R_CRIT * vt.scale, 0, Math.PI * 2);
  ctx.stroke();

  // Human center marker + ISO labels
  ctx.fillStyle = "#F85149";
  ctx.beginPath();
  ctx.arc(hx, hy, 4, 0, Math.PI * 2);
  ctx.fill();

  ctx.font = "10px 'JetBrains Mono', monospace";
  ctx.fillStyle = "#D29922";
  ctx.textAlign = "center";
  ctx.fillText("r_safe 0.22m", hx, hy - R_SAFE * vt.scale - 6);
  ctx.fillStyle = "#8B949E";
  ctx.fillText("r_warn 0.35m", hx, hy + R_WARN * vt.scale + 12);
  ctx.fillStyle = "#E6EDF3";
  ctx.fillText("Human Obstacle", hx, hy - 12);

  // 6. Bolted Base Pedestal at (0, 0)
  ctx.save();
  ctx.fillStyle = "#181C23";
  ctx.strokeStyle = "#4B5362";
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  ctx.roundRect(bx - 22, by - 22, 44, 44, 6);
  ctx.fill();
  ctx.stroke();
  for (const [ox, oy] of [[-15, -15], [15, -15], [-15, 15], [15, 15]]) {
    ctx.fillStyle = "#0D0F12";
    ctx.strokeStyle = "#8B949E";
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.arc(bx + ox, by + oy, 2.5, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();
  }
  ctx.restore();

  // 7. 2-DOF Tapered Cobot Arm + Joints + Gripper
  const q1 = latest.q[0], q2 = latest.q[1];
  const ex = L1 * Math.cos(q1), ey = L1 * Math.sin(q1);
  const eex = ex + L2 * Math.cos(q1 + q2), eey = ey + L2 * Math.sin(q1 + q2);
  const [elx, ely] = worldToCanvas(ex, ey, vt);
  const [eefx, eefy] = worldToCanvas(eex, eey, vt);

  const sm = STATE_META[latest.state] || STATE_META[2];
  drawTaperedLink(ctx, bx, by, elx, ely, 14, 10, sm.color);
  drawTaperedLink(ctx, elx, ely, eefx, eefy, 10, 7, sm.color);
  drawGripper(ctx, eefx, eefy, -(q1 + q2));

  // Machined rotary bearings at Base & Elbow
  for (const [jx, jy, rad] of [[bx, by, 11], [elx, ely, 8.5]]) {
    ctx.fillStyle = "#14171C";
    ctx.strokeStyle = "#8B949E";
    ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.arc(jx, jy, rad, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
    ctx.strokeStyle = "#4B5362";
    ctx.lineWidth = 1;
    ctx.beginPath(); ctx.arc(jx, jy, rad * 0.55, 0, Math.PI * 2); ctx.stroke();
  }

  // Joint angle labels q1, q2
  ctx.fillStyle = "#8B949E";
  ctx.font = "10px 'JetBrains Mono', monospace";
  ctx.textAlign = "left";
  ctx.fillText(`q1=${q1.toFixed(2)}`, bx + 28, by - 18);
  ctx.fillText(`q2=${q2.toFixed(2)}`, elx + 14, ely - 12);

  // 8. Live Distance Line & Callout Box (d = X.XX m)
  const dEe = Math.hypot(eex - hWorld[0], eey - hWorld[1]);
  ctx.save();
  ctx.strokeStyle = dEe < R_SAFE ? "#D29922" : "#525866";
  ctx.lineWidth = 1;
  ctx.setLineDash([3, 3]);
  ctx.beginPath();
  ctx.moveTo(eefx, eefy);
  ctx.lineTo(hx, hy);
  ctx.stroke();
  ctx.restore();

  const mx = (eefx + hx) / 2;
  const my = (eefy + hy) / 2;
  const dText = `d = ${dEe.toFixed(2)} m`;
  ctx.font = "10px 'JetBrains Mono', monospace";
  const tw = ctx.measureText(dText).width + 10;
  ctx.fillStyle = "#14171C";
  ctx.strokeStyle = "#262B33";
  ctx.lineWidth = 1;
  ctx.fillRect(mx - tw / 2, my - 9, tw, 18);
  ctx.strokeRect(mx - tw / 2, my - 9, tw, 18);
  ctx.fillStyle = dEe < R_CRIT ? "#F85149" : (dEe < R_SAFE ? "#D29922" : "#E6EDF3");
  ctx.textAlign = "center";
  ctx.fillText(dText, mx, my + 3);

  // 9. Projected Safe / Raw AI Vector Indicator at End-Effector when Shield Active
  if (latest.state === 1) {
    const vAngle = -(q1 + q2) + 0.5;
    const vx = eefx + Math.cos(vAngle) * 42;
    const vy = eefy + Math.sin(vAngle) * 42;
    ctx.strokeStyle = "#3FB950";
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(eefx, eefy);
    ctx.lineTo(vx, vy);
    ctx.stroke();
    ctx.fillStyle = "#3FB950";
    ctx.font = "10px 'JetBrains Mono', monospace";
    ctx.textAlign = "left";
    ctx.fillText("ECBF-projected safe", vx + 5, vy + 3);
  }
}

// Panel 1: State Timeline Ribbon
function drawTimeline() {
  const fit = fitCanvas(timelineCanvas);
  if (!fit) return;
  const { ctx, w, h } = fit;
  ctx.clearRect(0, 0, w, h);

  ctx.fillStyle = "#0D0F12";
  ctx.strokeStyle = "#262B33";
  ctx.lineWidth = 1;
  ctx.fillRect(0, 0, w, h);
  ctx.strokeRect(0.5, 0.5, w - 1, h - 1);

  if (histState.length === 0) return;
  const segW = w / MAX_HIST;
  const offset = MAX_HIST - histState.length;

  for (let i = 0; i < histState.length; i++) {
    const st = histState[i];
    ctx.fillStyle = st === 1 ? "#D29922" : (st >= 2 ? "#F85149" : "#2D333B");
    ctx.fillRect((offset + i) * segW, 2, Math.ceil(segW), h - 4);
  }

  // Current state pill overlay on right edge
  const cur = histState[histState.length - 1];
  const lbl = (STATE_META[cur] || STATE_META[2]).short;
  ctx.font = "600 10px 'JetBrains Mono', monospace";
  const bw = ctx.measureText(lbl).width + 14;
  ctx.fillStyle = "#14171C";
  ctx.strokeStyle = cur === 1 ? "#D29922" : (cur >= 2 ? "#F85149" : "#363C46");
  ctx.fillRect(w - bw - 4, 3, bw, h - 6);
  ctx.strokeRect(w - bw - 4, 3, bw, h - 6);
  ctx.fillStyle = cur === 1 ? "#D29922" : (cur >= 2 ? "#F85149" : "#E6EDF3");
  ctx.textAlign = "center";
  ctx.fillText(lbl, w - bw / 2 - 4, h / 2 + 3.5);
}

// Panel 2: Separation Distance d(t) [m]
function drawDistChart() {
  const fit = fitCanvas(distCanvas);
  if (!fit) return;
  const { ctx, w, h } = fit;
  ctx.clearRect(0, 0, w, h);

  const padL = 42, padR = 6, padT = 6, padB = 8;
  const cw = w - padL - padR;
  const ch = h - padT - padB;
  const peak = histDist.length ? Math.max(...histDist) : 0.6;
  const minV = 0.0, maxV = Math.max(0.60, Math.min(2.40, peak * 1.12));

  const yOf = (v) => padT + ch - ((Math.max(minV, Math.min(maxV, v)) - minV) / (maxV - minV)) * ch;

  // Grid & Y-axis ticks
  ctx.font = "9px 'JetBrains Mono', monospace";
  ctx.textAlign = "right";
  const ticks = maxV > 1.2 ? [0.22, 0.50, 1.00, 1.50] : [0.10, 0.22, 0.35, 0.50];
  for (const tick of ticks) {
    if (tick > maxV) continue;
    const y = yOf(tick);
    ctx.strokeStyle = tick === 0.22 ? "rgba(248, 81, 73, 0.7)" : "#1C2129";
    ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(padL, y); ctx.lineTo(w - padR, y); ctx.stroke();
    ctx.fillStyle = tick === 0.22 ? "#F85149" : "#8B949E";
    ctx.fillText(`${tick.toFixed(2)}m`, padL - 4, y + 3);
  }

  if (histDist.length < 2) return;
  ctx.strokeStyle = "#E6EDF3";
  ctx.lineWidth = 1.4;
  ctx.beginPath();
  const offset = MAX_HIST - histDist.length;
  for (let i = 0; i < histDist.length; i++) {
    const x = padL + ((offset + i) / (MAX_HIST - 1)) * cw;
    const y = yOf(histDist[i]);
    if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
  }
  ctx.stroke();
}

// Panel 3: Torque Envelope [N·m]
function drawTorqueChart() {
  const fit = fitCanvas(torqueCanvas);
  if (!fit) return;
  const { ctx, w, h } = fit;
  ctx.clearRect(0, 0, w, h);

  const padL = 38, padR = 6, padT = 6, padB = 8;
  const cw = w - padL - padR;
  const ch = h - padT - padB;
  const minV = -45, maxV = 45;
  const yOf = (v) => padT + ch - ((Math.max(minV, Math.min(maxV, v)) - minV) / (maxV - minV)) * ch;

  ctx.font = "9px 'JetBrains Mono', monospace";
  ctx.textAlign = "right";
  for (const tick of [-40, -20, 0, 20, 40]) {
    const y = yOf(tick);
    ctx.strokeStyle = tick === 0 ? "#262B33" : "#1C2129";
    ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(padL, y); ctx.lineTo(w - padR, y); ctx.stroke();
    ctx.fillStyle = "#8B949E";
    ctx.fillText(`${tick > 0 ? "+" : ""}${tick} N`, padL - 4, y + 3);
  }

  if (histTorque.length < 2) return;
  const offset = MAX_HIST - histTorque.length;

  // Raw AI torque (dashed muted)
  ctx.save();
  ctx.strokeStyle = "#8B949E";
  ctx.lineWidth = 1.1;
  ctx.setLineDash([4, 3]);
  ctx.beginPath();
  for (let i = 0; i < histTorque.length; i++) {
    const x = padL + ((offset + i) / (MAX_HIST - 1)) * cw;
    const y = yOf(histTorque[i].ai);
    if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
  }
  ctx.stroke();
  ctx.restore();

  // Filtered safe output torque (solid crisp)
  ctx.strokeStyle = "#E6EDF3";
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  for (let i = 0; i < histTorque.length; i++) {
    const x = padL + ((offset + i) / (MAX_HIST - 1)) * cw;
    const y = yOf(histTorque[i].out);
    if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
  }
  ctx.stroke();
}

// Panel 4: 1 kHz Loop Jitter Histogram
function drawJitterChart() {
  const fit = fitCanvas(jitterCanvas);
  if (!fit) return;
  const { ctx, w, h } = fit;
  ctx.clearRect(0, 0, w, h);

  const hist = latest.jitter_hist || [];
  const bins = Math.min(36, hist.length);
  const maxVal = Math.max(1, ...hist.slice(0, bins));
  const padL = 16, padR = 6, padT = 4, padB = 4;
  const cw = w - padL - padR;
  const ch = h - padT - padB;
  const bw = cw / bins;

  ctx.strokeStyle = "#1C2129";
  ctx.lineWidth = 1;
  ctx.beginPath(); ctx.moveTo(padL, padT + ch); ctx.lineTo(w - padR, padT + ch); ctx.stroke();

  ctx.fillStyle = "#8B949E";
  ctx.font = "9px 'JetBrains Mono', monospace";
  ctx.textAlign = "right";
  ctx.fillText("0", padL - 4, padT + ch);

  for (let i = 0; i < bins; i++) {
    const barH = (Math.log1p(hist[i]) / Math.log1p(maxVal)) * ch;
    ctx.fillStyle = i < 15 ? "#8B949E" : "#D29922";
    ctx.fillRect(padL + i * bw + 1, padT + ch - barH, Math.max(2, bw - 2), barH);
  }
}

function renderLoop() {
  drawCobotViewport();
  drawTimeline();
  drawDistChart();
  drawTorqueChart();
  drawJitterChart();
  requestAnimationFrame(renderLoop);
}

connectWS();
renderLoop();
