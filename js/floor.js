// Robot floor in the page background: layout, rendering and interaction.
// The path finding lives in mapf.js.

import { generateFloor, Fleet, poseAt } from "./mapf.js";

const stage = document.querySelector(".stage");
const canvas = document.getElementById("floor");
const ctx = canvas.getContext("2d");
const card = document.querySelector(".card");
const controls = document.querySelector(".floor-controls");
const statsEl = document.getElementById("floor-stats");
const btnPause = document.getElementById("btn-pause");
const btnPaths = document.getElementById("btn-paths");
const btnShuffle = document.getElementById("btn-shuffle");

const SPEED = 1.3; // simulation seconds per real second
const reducedMotion = matchMedia("(prefers-reduced-motion: reduce)");

let W = 0;
let H = 0;
let dpr = 1;
let cell = 30;
let ox = 0;
let oy = 0;
let g = null;
let fleet = null;
let floorLayer = null;
let colors = null;
let simTime = 0;
let lastFrame = 0;
let paused = reducedMotion.matches;
let showPaths = true;
let seed = (Math.random() * 1e9) | 0;
let markers = []; // click markers {x, y, t}
let pops = []; // pick / drop animations {node, t, kind}
let hover = null; // robot id under the pointer
let lastSize = [0, 0];

// --------------------------------------------------------------------------
// Theme
// --------------------------------------------------------------------------

function readColors() {
  const cs = getComputedStyle(document.documentElement);
  const v = (n) => cs.getPropertyValue(n).trim();
  colors = {
    line: v("--floor-line"),
    node: v("--floor-node"),
    bay: v("--floor-bay"),
    crate: v("--crate"),
    crateEdge: v("--crate-edge"),
    bots: [v("--bot-1"), v("--bot-2"), v("--bot-3"), v("--bot-4"), v("--bot-5")],
    botTop: v("--bot-top"),
    botLed: v("--bot-led"),
    shadow: v("--bot-shadow"),
    accent: v("--accent"),
  };
}

// --------------------------------------------------------------------------
// Layout
// --------------------------------------------------------------------------

/** Cutouts: everything the robots must not drive under (card + controls). */
function obstacles() {
  const s = stage.getBoundingClientRect();
  const rects = [];
  for (const el of [card, controls]) {
    if (!el) continue;
    const r = el.getBoundingClientRect();
    rects.push({ x0: r.left - s.left, y0: r.top - s.top, x1: r.right - s.left, y1: r.bottom - s.top });
  }
  return rects;
}

function layout(force = false) {
  const rect = stage.getBoundingClientRect();
  const w = Math.round(rect.width);
  const h = Math.round(rect.height);
  const obsSig = obstacles()
    .map((o) => [o.x0, o.y0, o.x1, o.y1].map(Math.round).join(","))
    .join(";");
  // Mobile browsers resize the viewport while scrolling (address bar); ignore small height changes.
  if (!force && w === lastSize[0] && Math.abs(h - lastSize[1]) < 140 && obsSig === lastSize[2]) return;
  lastSize = [w, h, obsSig];
  W = w;
  H = h;
  dpr = Math.min(window.devicePixelRatio || 1, 2);
  canvas.width = Math.round(W * dpr);
  canvas.height = Math.round(H * dpr);
  cell = W < 640 ? 28 : 34;

  const cols = Math.max(2, Math.floor(W / cell));
  const rows = Math.max(2, Math.floor(H / cell));
  ox = (W - cols * cell) / 2 + cell / 2;
  oy = (H - rows * cell) / 2 + cell / 2;
  const margin = 4;
  const obs = obstacles();
  const blocked = (c, r) => {
    const x0 = ox + (c - 0.5) * cell;
    const y0 = oy + (r - 0.5) * cell;
    const x1 = x0 + cell;
    const y1 = y0 + cell;
    return obs.some((o) => x0 < o.x1 + margin && o.x0 - margin < x1 && y0 < o.y1 + margin && o.y0 - margin < y1);
  };

  g = generateFloor({ cols, rows, blocked, seed });
  const robots = Math.min(W < 640 ? 18 : 36, Math.round(g.n / 11));
  fleet = new Fleet(g, { robots, seed });
  simTime = 0;
  markers = [];
  pops = [];
  drawFloorLayer();
  render();
}

// --------------------------------------------------------------------------
// Rendering
// --------------------------------------------------------------------------

const px = (x) => ox + x * cell;
const py = (y) => oy + y * cell;

function roundRect(c, x, y, w, h, r) {
  c.beginPath();
  c.roundRect(x, y, w, h, r);
}

function drawFloorLayer() {
  floorLayer = document.createElement("canvas");
  floorLayer.width = canvas.width;
  floorLayer.height = canvas.height;
  const c = floorLayer.getContext("2d");
  c.scale(dpr, dpr);
  if (!g) return;

  // Edges
  c.strokeStyle = colors.line;
  c.lineWidth = 1;
  c.beginPath();
  for (let u = 0; u < g.n; u++)
    for (const e of g.adj[u]) {
      if (e.to < u) continue;
      c.moveTo(px(g.x[u]), py(g.y[u]));
      c.lineTo(px(g.x[e.to]), py(g.y[e.to]));
    }
  c.stroke();

  // Bays (endpoints) and waypoints
  const s = cell * 0.74;
  c.strokeStyle = colors.bay;
  c.fillStyle = colors.node;
  for (let u = 0; u < g.n; u++) {
    const x = px(g.x[u]);
    const y = py(g.y[u]);
    if (g.endpoint[u]) {
      drawBracket(c, x, y, s);
    } else {
      c.beginPath();
      c.arc(x, y, 1.6, 0, Math.PI * 2);
      c.fill();
    }
  }
}

/** Corner brackets marking a parking / storage bay. */
function drawBracket(c, x, y, s) {
  const h = s / 2;
  const l = s * 0.28;
  c.lineWidth = 1.25;
  c.beginPath();
  for (const [sx, sy] of [
    [-1, -1],
    [1, -1],
    [1, 1],
    [-1, 1],
  ]) {
    c.moveTo(x + sx * h, y + sy * (h - l));
    c.lineTo(x + sx * h, y + sy * h);
    c.lineTo(x + sx * (h - l), y + sy * h);
  }
  c.stroke();
}

function drawCrate(x, y, s, alpha = 1) {
  ctx.globalAlpha = alpha;
  ctx.fillStyle = colors.crate;
  ctx.strokeStyle = colors.crateEdge;
  ctx.lineWidth = 1;
  roundRect(ctx, x - s / 2, y - s / 2, s, s, s * 0.14);
  ctx.fill();
  ctx.stroke();
  ctx.beginPath();
  ctx.moveTo(x - s / 2 + 2, y);
  ctx.lineTo(x + s / 2 - 2, y);
  ctx.stroke();
  ctx.globalAlpha = 1;
}

/** Remaining path of a robot as canvas points, starting at its current pose. */
function remainingPath(r, pose) {
  const pts = [[px(pose.x), py(pose.y)]];
  for (let i = r.cursor; i < r.steps.length; i++) {
    const s = r.steps[i];
    if (s.kind !== "drive") continue;
    let from = 1;
    if (i === r.cursor && simTime >= s.t0) {
      const d = s.P.sAt(simTime - s.t0);
      while (from < s.cum.length && s.cum[from] <= d) from++;
    }
    for (let k = from; k < s.run.length; k++) pts.push([px(g.x[s.run[k]]), py(g.y[s.run[k]])]);
  }
  return pts;
}

function render() {
  ctx.setTransform(1, 0, 0, 1, 0, 0);
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  if (!g || !fleet) return;
  ctx.drawImage(floorLayer, 0, 0);
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

  // Crates waiting in their bays
  const cs = cell * 0.5;
  for (const e of fleet.endpoints) if (fleet.crate[e]) drawCrate(px(g.x[e]), py(g.y[e]), cs, 0.9);

  const poses = fleet.robots.map((r) => poseAt(g, r, simTime));

  // Planned paths
  if (showPaths || hover !== null) {
    ctx.lineWidth = 2;
    ctx.lineJoin = "round";
    ctx.lineCap = "round";
    fleet.robots.forEach((r, i) => {
      if (!r.busy) return;
      const highlight = r.user || hover === r.id;
      if (!showPaths && !highlight) return;
      const pts = remainingPath(r, poses[i]);
      if (pts.length < 2) return;
      ctx.strokeStyle = r.user ? colors.accent : colors.bots[r.id % colors.bots.length];
      ctx.globalAlpha = highlight ? 0.85 : 0.42;
      ctx.setLineDash(highlight ? [] : [2, 5]);
      ctx.beginPath();
      ctx.moveTo(pts[0][0], pts[0][1]);
      for (const p of pts) ctx.lineTo(p[0], p[1]);
      ctx.stroke();
      // Destination marker
      const [gx, gy] = pts[pts.length - 1];
      ctx.setLineDash([]);
      ctx.beginPath();
      ctx.arc(gx, gy, cell * 0.12, 0, Math.PI * 2);
      ctx.fillStyle = ctx.strokeStyle;
      ctx.fill();
    });
    ctx.setLineDash([]);
    ctx.globalAlpha = 1;
  }

  // Click markers (pending user requests)
  for (const m of markers) {
    const age = (performance.now() - m.t) / 1000;
    const pulse = (age * 1.2) % 1;
    ctx.strokeStyle = colors.accent;
    ctx.lineWidth = 2;
    ctx.globalAlpha = 1 - pulse;
    ctx.beginPath();
    ctx.arc(px(g.x[m.node]), py(g.y[m.node]), cell * (0.3 + pulse * 0.5), 0, Math.PI * 2);
    ctx.stroke();
    ctx.globalAlpha = 1;
  }

  // Pick / drop pops
  for (const p of pops) {
    const age = simTime - p.t;
    if (age > 0.8) continue;
    const f = age / 0.8;
    ctx.strokeStyle = colors.crateEdge;
    ctx.globalAlpha = 1 - f;
    ctx.lineWidth = 1.5;
    const s = cell * (0.55 + f * 0.5);
    roundRect(ctx, px(g.x[p.node]) - s / 2, py(g.y[p.node]) - s / 2, s, s, 4);
    ctx.stroke();
    ctx.globalAlpha = 1;
  }

  // Robots
  const bs = cell * 0.66;
  fleet.robots.forEach((r, i) => {
    const p = poses[i];
    const x = px(p.x);
    const y = py(p.y);
    ctx.save();
    ctx.translate(x, y);
    ctx.rotate(p.h);
    // Shadow, slightly behind when moving fast
    ctx.fillStyle = colors.shadow;
    roundRect(ctx, -bs / 2 - p.v * 1.2 + 1, -bs / 2 + 2, bs, bs, bs * 0.22);
    ctx.fill();
    // Body
    ctx.fillStyle = r.user ? colors.accent : colors.bots[r.id % colors.bots.length];
    roundRect(ctx, -bs / 2, -bs / 2, bs, bs, bs * 0.22);
    ctx.fill();
    // Lid
    ctx.fillStyle = colors.botTop;
    roundRect(ctx, -bs / 2 + 3, -bs / 2 + 3, bs - 6, bs - 6, bs * 0.16);
    ctx.fill();
    // Front LED bar (shows the heading)
    ctx.fillStyle = colors.botLed;
    roundRect(ctx, bs / 2 - 4.5, -bs * 0.22, 2.5, bs * 0.44, 1.2);
    ctx.fill();
    ctx.restore();
    if (r.loaded) drawCrate(x, y, cs * 0.92);
    if (hover === r.id) {
      ctx.strokeStyle = colors.accent;
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.arc(x, y, bs * 0.85, 0, Math.PI * 2);
      ctx.stroke();
    }
  });
}

// --------------------------------------------------------------------------
// Loop
// --------------------------------------------------------------------------

let delivered = 0;
let statsShown = -1;

function frame(now) {
  const dt = Math.min(0.1, (now - lastFrame) / 1000);
  lastFrame = now;
  if (!paused && fleet) {
    simTime += dt * SPEED;
    fleet.step(simTime, 1);
    for (const e of fleet.events) {
      pops.push(e);
      if (e.kind === "drop") delivered++;
    }
    fleet.events.length = 0;
    if (pops.length > 40) pops = pops.slice(-40);
    // Drop markers once a robot is on its way there
    markers = markers.filter((m) => fleet.requests.some((q) => q.node === m.node));
  }
  render();
  updateStats();
  requestAnimationFrame(frame);
}

function updateStats() {
  if (!fleet || !statsEl) return;
  const key = delivered * 1000 + fleet.robots.length;
  if (key === statsShown) return;
  statsShown = key;
  const s = fleet.planner.stats;
  const ms = s.plans ? (s.ms / s.plans).toFixed(1) : "–";
  statsEl.textContent = `${fleet.robots.length} robots · ${delivered} crates moved · ${ms} ms/plan`;
}

// --------------------------------------------------------------------------
// Interaction
// --------------------------------------------------------------------------

function toGrid(ev) {
  const s = stage.getBoundingClientRect();
  return { x: (ev.clientX - s.left - ox) / cell, y: (ev.clientY - s.top - oy) / cell };
}

function robotAt(ev) {
  if (!fleet) return null;
  const { x, y } = toGrid(ev);
  let best = null;
  let bd = 0.6;
  for (const r of fleet.robots) {
    const p = poseAt(g, r, simTime);
    const d = Math.hypot(p.x - x, p.y - y);
    if (d < bd) {
      bd = d;
      best = r.id;
    }
  }
  return best;
}

function onFloor(ev) {
  return !ev.target.closest(".card, .floor-controls, a, button");
}

stage.addEventListener("click", (ev) => {
  if (!onFloor(ev) || !fleet) return;
  const { x, y } = toGrid(ev);
  const req = fleet.request(x, y);
  if (req) {
    markers.push({ node: req.node, t: performance.now() });
    if (paused) setPaused(false);
  }
});

stage.addEventListener("pointermove", (ev) => {
  if (ev.pointerType !== "mouse") return;
  hover = onFloor(ev) ? robotAt(ev) : null;
});
stage.addEventListener("pointerleave", () => (hover = null));

function setPaused(p) {
  paused = p;
  btnPause.setAttribute("aria-pressed", String(p));
  btnPause.querySelector(".label").textContent = p ? "Play" : "Pause";
  btnPause.dataset.state = p ? "paused" : "playing";
}

btnPause.addEventListener("click", () => setPaused(!paused));
btnPaths.addEventListener("click", () => {
  showPaths = !showPaths;
  btnPaths.setAttribute("aria-pressed", String(showPaths));
});
btnShuffle.addEventListener("click", () => {
  seed = (Math.random() * 1e9) | 0;
  delivered = 0;
  layout(true);
});

// --------------------------------------------------------------------------
// Boot
// --------------------------------------------------------------------------

readColors();
setPaused(paused);
btnPaths.setAttribute("aria-pressed", String(showPaths));
let resizeTimer = 0;
function boot() {
  layout(true);
  new ResizeObserver(() => {
    clearTimeout(resizeTimer);
    resizeTimer = setTimeout(() => layout(), 250);
  }).observe(stage);
}
// Lay out once the card has its final size (portrait, fonts), so the floor
// doesn't get regenerated right after the first paint.
if (document.readyState === "complete") boot();
else window.addEventListener("load", boot, { once: true });

const themeChanged = () => {
  readColors();
  drawFloorLayer();
};
matchMedia("(prefers-color-scheme: dark)").addEventListener("change", themeChanged);
reducedMotion.addEventListener("change", () => setPaused(reducedMotion.matches));

lastFrame = performance.now();
requestAnimationFrame(frame);
