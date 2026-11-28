// Multi-agent path finding for the robot floor in the page background.
//
// The approach follows the ideas of WHCA*v in RAWSim-O (github.com/merschformann/RAWSim-O):
//  * Robots move in "hops": straight runs that start and end at rest, with a
//    trapezoidal velocity profile (accelerate, cruise, decelerate).
//  * Robots turn on the spot at nodes with a constant angular velocity.
//  * Reservations are continuous time intervals per node, so no time discretization.
//
// On top of that, the search is a safe-interval (SIPP-style) space-time A*, and
// robots are coordinated via token passing (Ma et al., 2017): a robot only plans
// once it is idle, always plans all the way to its goal, and keeps its goal
// reserved forever after arrival. Goals are always "endpoints", i.e. nodes that
// are never needed to connect the rest of the floor. That makes the instance
// "well-formed", which guarantees that every robot can always find a path:
// no deadlocks, no collisions, no fallbacks needed.
//
// Everything in here is DOM-free so it can be tested headless (node).

const TAU = Math.PI * 2;

// ---------------------------------------------------------------------------
// Random numbers
// ---------------------------------------------------------------------------

export function mulberry32(seed) {
  let a = seed >>> 0;
  return function () {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

function shuffle(arr, rng) {
  for (let i = arr.length - 1; i > 0; i--) {
    const j = Math.floor(rng() * (i + 1));
    [arr[i], arr[j]] = [arr[j], arr[i]];
  }
  return arr;
}

// ---------------------------------------------------------------------------
// Angles
// ---------------------------------------------------------------------------

export function normAngle(a) {
  a %= TAU;
  return a < 0 ? a + TAU : a;
}

/** Smallest signed difference to rotate from a to b, in (-PI, PI]. */
export function angleDelta(a, b) {
  let d = normAngle(b) - normAngle(a);
  if (d > Math.PI) d -= TAU;
  if (d <= -Math.PI) d += TAU;
  return d;
}

function headingIndex(a) {
  return Math.round(normAngle(a) / (Math.PI / 8)) & 15;
}

// ---------------------------------------------------------------------------
// Graph
// ---------------------------------------------------------------------------

/**
 * Generic graph with node positions (in "meters", one grid cell = 1) and
 * undirected edges. Each node keeps its outgoing edges with angle and length.
 */
export class Graph {
  constructor() {
    this.x = [];
    this.y = [];
    this.adj = [];
    this.endpoint = [];
    this.cell = []; // optional grid coordinates [c, r]
    this.comp = null; // connected component per node (set by markEndpoints)
  }
  get n() {
    return this.x.length;
  }
  addNode(x, y) {
    this.x.push(x);
    this.y.push(y);
    this.adj.push([]);
    this.endpoint.push(false);
    return this.x.length - 1;
  }
  addEdge(u, v) {
    const dx = this.x[v] - this.x[u];
    const dy = this.y[v] - this.y[u];
    const len = Math.hypot(dx, dy);
    this.adj[u].push({ to: v, len, ang: normAngle(Math.atan2(dy, dx)) });
    this.adj[v].push({ to: u, len, ang: normAngle(Math.atan2(-dy, -dx)) });
  }
  hasEdge(u, v) {
    return this.adj[u].some((e) => e.to === v);
  }
  removeEdge(u, v) {
    this.adj[u] = this.adj[u].filter((e) => e.to !== v);
    this.adj[v] = this.adj[v].filter((e) => e.to !== u);
  }
  /** The edge leaving u in (almost exactly) direction ang, if any. */
  straight(u, ang) {
    for (const e of this.adj[u]) if (Math.abs(angleDelta(e.ang, ang)) < 1e-3) return e;
    return null;
  }
  /** Single-source shortest path lengths (Dijkstra, graphs are small). */
  distancesFrom(src) {
    const dist = new Float64Array(this.n).fill(Infinity);
    dist[src] = 0;
    const heap = new MinHeap();
    heap.push(src, 0);
    while (heap.size) {
      const [u, d] = heap.pop();
      if (d > dist[u]) continue;
      for (const e of this.adj[u]) {
        const nd = d + e.len;
        if (nd < dist[e.to]) {
          dist[e.to] = nd;
          heap.push(e.to, nd);
        }
      }
    }
    return dist;
  }
}

/** Count nodes reachable from start, optionally skipping nodes or one edge. */
function reachable(g, start, skipNode, skipEdge) {
  const seen = new Uint8Array(g.n);
  const stack = [start];
  seen[start] = 1;
  let count = 1;
  while (stack.length) {
    const u = stack.pop();
    for (const e of g.adj[u]) {
      const v = e.to;
      if (seen[v] || (skipNode && skipNode(v))) continue;
      if (skipEdge && ((u === skipEdge[0] && v === skipEdge[1]) || (u === skipEdge[1] && v === skipEdge[0]))) continue;
      seen[v] = 1;
      count++;
      stack.push(v);
    }
  }
  return { count, seen };
}

/**
 * Generates a random grid floor.
 *
 * @param {object} o
 * @param {number} o.cols  number of grid columns
 * @param {number} o.rows  number of grid rows
 * @param {(c:number, r:number) => boolean} [o.blocked]  cells that must stay empty
 * @param {number} [o.seed]
 * @returns {Graph}
 */
export function generateFloor({ cols, rows, blocked = () => false, seed = 1, holeDensity = 1, edgeDrop = 0.1 }) {
  const rng = mulberry32(seed);
  const alive = Array.from({ length: cols }, (_, c) => Array.from({ length: rows }, (_, r) => !blocked(c, r)));

  // Cut out some random blocks ("racks", pillars, ...).
  const holes = Math.round(((cols * rows) / 70) * holeDensity);
  for (let i = 0; i < holes; i++) {
    let w = 1 + Math.floor(rng() * 3);
    let h = 1 + Math.floor(rng() * 3);
    if (rng() < 0.25) (rng() < 0.5 ? (w = 4 + Math.floor(rng() * 3)) : (h = 4 + Math.floor(rng() * 3)));
    const c0 = Math.floor(rng() * (cols - w + 1));
    const r0 = Math.floor(rng() * (rows - h + 1));
    for (let c = c0; c < c0 + w; c++) for (let r = r0; r < r0 + h; r++) alive[c][r] = false;
  }

  // Nodes and 4-neighborhood edges.
  let g = new Graph();
  const id = Array.from({ length: cols }, () => new Int32Array(rows).fill(-1));
  for (let c = 0; c < cols; c++)
    for (let r = 0; r < rows; r++)
      if (alive[c][r]) {
        id[c][r] = g.addNode(c, r);
        g.cell.push([c, r]);
      }
  for (let c = 0; c < cols; c++)
    for (let r = 0; r < rows; r++) {
      if (id[c][r] < 0) continue;
      if (c + 1 < cols && id[c + 1][r] >= 0) g.addEdge(id[c][r], id[c + 1][r]);
      if (r + 1 < rows && id[c][r + 1] >= 0) g.addEdge(id[c][r], id[c][r + 1]);
    }
  if (g.n === 0) return g;

  // Drop tiny islands. Larger separate areas (e.g. above and below the
  // content card on narrow screens) are kept, robots just stay in their area.
  g = keepComponents(g, 12);

  // Drop some edges (walls), but never disconnect the floor.
  const edges = [];
  for (let u = 0; u < g.n; u++) for (const e of g.adj[u]) if (u < e.to) edges.push([u, e.to]);
  shuffle(edges, rng);
  const drop = Math.round(edges.length * edgeDrop);
  let dropped = 0;
  for (const [u, v] of edges) {
    if (dropped >= drop) break;
    if (g.adj[u].length <= 2 || g.adj[v].length <= 2) continue;
    if (!reachable(g, u, null, [u, v]).seen[v]) continue;
    g.removeEdge(u, v);
    dropped++;
  }

  markEndpoints(g, rng);
  return g;
}

/** Connected component id per node. */
function componentIds(g) {
  const comp = new Int32Array(g.n).fill(-1);
  const sizes = [];
  for (let s = 0; s < g.n; s++) {
    if (comp[s] >= 0) continue;
    const { count, seen } = reachable(g, s);
    for (let i = 0; i < g.n; i++) if (seen[i]) comp[i] = sizes.length;
    sizes.push(count);
  }
  return { comp, sizes };
}

function keepComponents(g, minSize) {
  const { comp, sizes } = componentIds(g);
  const largest = Math.max(...sizes);
  const keep = (i) => sizes[comp[i]] >= Math.min(minSize, largest);
  const h = new Graph();
  const map = new Int32Array(g.n).fill(-1);
  for (let i = 0; i < g.n; i++)
    if (keep(i)) {
      map[i] = h.addNode(g.x[i], g.y[i]);
      h.cell.push(g.cell[i]);
    }
  for (let u = 0; u < g.n; u++) for (const e of g.adj[u]) if (u < e.to && map[u] >= 0 && map[e.to] >= 0) h.addEdge(map[u], map[e.to]);
  return h;
}

/**
 * Greedily marks endpoints (parking / storage spots) such that the remaining
 * "corridor" nodes stay connected and every endpoint touches the corridor.
 * Dead ends are preferred; they are natural parking spots.
 */
export function markEndpoints(g, rng, share = 0.22) {
  const target = Math.floor(g.n * share);
  const leaves = [];
  const others = [];
  for (let i = 0; i < g.n; i++) (g.adj[i].length <= 1 ? leaves : others).push(i);
  const order = [...shuffle(leaves, rng), ...shuffle(others, rng)];
  const { comp, sizes } = componentIds(g);
  g.comp = comp;
  const corridors = sizes.slice(); // corridor nodes per component
  let count = 0;
  const isEp = g.endpoint;
  for (const v of order) {
    if (count >= target) break;
    const corridor = corridors[comp[v]];
    if (corridor <= 2) continue;
    // Must keep at least one corridor neighbor.
    if (!g.adj[v].some((e) => !isEp[e.to])) continue;
    // Every endpoint next to v needs another corridor neighbor.
    let ok = true;
    for (const e of g.adj[v]) {
      if (!isEp[e.to]) continue;
      if (!g.adj[e.to].some((f) => f.to !== v && !isEp[f.to])) {
        ok = false;
        break;
      }
    }
    if (!ok) continue;
    // The corridor must stay connected without v.
    const start = g.adj[v].find((e) => !isEp[e.to]).to;
    const { count: reached } = reachable(g, start, (u) => u === v || isEp[u]);
    if (reached !== corridor - 1) continue;
    isEp[v] = true;
    corridors[comp[v]]--;
    count++;
  }
}

// ---------------------------------------------------------------------------
// Motion profile (trapezoid, from rest to rest) - see RAWSim-O Physics.cs
// ---------------------------------------------------------------------------

export class Profile {
  constructor(D, acc, dec, vmax) {
    this.D = D;
    this.acc = acc;
    this.dec = dec;
    const dA = (vmax * vmax) / (2 * acc);
    const dB = (vmax * vmax) / (2 * dec);
    if (dA + dB <= D) {
      this.vp = vmax;
      this.sA = dA;
      this.sC = D - dA - dB;
    } else {
      this.vp = Math.sqrt((2 * D * acc * dec) / (acc + dec));
      this.sA = (this.vp * this.vp) / (2 * acc);
      this.sC = 0;
    }
    this.tA = this.vp / acc;
    this.tC = this.sC / this.vp;
    this.tB = this.vp / dec;
    this.T = this.tA + this.tC + this.tB;
  }
  /** Time at which distance s is reached. */
  tAt(s) {
    if (s <= 0) return 0;
    if (s >= this.D) return this.T;
    if (s <= this.sA) return Math.sqrt((2 * s) / this.acc);
    if (s <= this.sA + this.sC) return this.tA + (s - this.sA) / this.vp;
    return this.T - Math.sqrt((2 * (this.D - s)) / this.dec);
  }
  /** Distance driven after time t. */
  sAt(t) {
    if (t <= 0) return 0;
    if (t >= this.T) return this.D;
    if (t <= this.tA) return 0.5 * this.acc * t * t;
    if (t <= this.tA + this.tC) return this.sA + this.vp * (t - this.tA);
    const r = this.T - t;
    return this.D - 0.5 * this.dec * r * r;
  }
  /** Velocity at time t. */
  vAt(t) {
    if (t <= 0 || t >= this.T) return 0;
    if (t <= this.tA) return this.acc * t;
    if (t <= this.tA + this.tC) return this.vp;
    return this.dec * (this.T - t);
  }
}

// ---------------------------------------------------------------------------
// Reservation table (continuous time intervals per node)
// ---------------------------------------------------------------------------

export class Reservations {
  constructor(n, buffer = 0.1) {
    this.lists = Array.from({ length: n }, () => []);
    this.byOwner = new Map();
    this.buffer = buffer;
  }
  add(node, t0, t1, owner) {
    this.lists[node].push({ t0, t1, owner });
    let s = this.byOwner.get(owner);
    if (!s) this.byOwner.set(owner, (s = new Set()));
    s.add(node);
  }
  clearOwner(owner) {
    const s = this.byOwner.get(owner);
    if (!s) return;
    for (const node of s) this.lists[node] = this.lists[node].filter((r) => r.owner !== owner);
    this.byOwner.delete(owner);
  }
  /** Drops everything that ended before t (keeps the table small). */
  prune(t) {
    for (let i = 0; i < this.lists.length; i++) {
      const l = this.lists[i];
      if (l.length && l.some((r) => r.t1 < t)) this.lists[i] = l.filter((r) => r.t1 >= t);
    }
  }
  /**
   * If [t0, t1] at node collides with a reservation of someone else, returns
   * the earliest time the window has to start at to clear all of them
   * (Infinity if blocked forever). Returns -1 if free.
   */
  conflictEnd(node, t0, t1, owner) {
    const b = this.buffer;
    let end = -1;
    for (const r of this.lists[node]) {
      if (r.owner === owner) continue;
      if (r.t0 - b < t1 && t0 < r.t1 + b) end = Math.max(end, r.t1 + b);
    }
    return end;
  }
  /** The free interval at node fully containing [t0, t1], or null. */
  safeInterval(node, t0, t1, owner) {
    const b = this.buffer;
    let start = -Infinity;
    let end = Infinity;
    for (const r of this.lists[node]) {
      if (r.owner === owner) continue;
      const r0 = r.t0 - b;
      const r1 = r.t1 + b;
      if (r0 < t1 && t0 < r1) return null;
      if (r1 <= t0) start = Math.max(start, r1);
      else end = Math.min(end, r0);
    }
    return { start, end };
  }
}

class MinHeap {
  constructor() {
    this.items = [];
    this.keys = [];
  }
  get size() {
    return this.items.length;
  }
  push(item, key) {
    const it = this.items;
    const ks = this.keys;
    let i = it.length;
    it.push(item);
    ks.push(key);
    while (i > 0) {
      const p = (i - 1) >> 1;
      if (ks[p] <= key) break;
      it[i] = it[p];
      ks[i] = ks[p];
      i = p;
    }
    it[i] = item;
    ks[i] = key;
  }
  pop() {
    const it = this.items;
    const ks = this.keys;
    const top = it[0];
    const topKey = ks[0];
    const lastItem = it.pop();
    const lastKey = ks.pop();
    if (it.length) {
      let i = 0;
      const n = it.length;
      for (;;) {
        const l = 2 * i + 1;
        if (l >= n) break;
        const r = l + 1;
        const c = r < n && ks[r] < ks[l] ? r : l;
        if (ks[c] >= lastKey) break;
        it[i] = it[c];
        ks[i] = ks[c];
        i = c;
      }
      it[i] = lastItem;
      ks[i] = lastKey;
    }
    return [top, topKey];
  }
}

// ---------------------------------------------------------------------------
// Planner
// ---------------------------------------------------------------------------

export const DEFAULT_PHYSICS = {
  acc: 1.0, // m/s^2  (RAWSim-O default)
  dec: 1.0, // m/s^2
  vmax: 1.5, // m/s
  turnTime: 2.5, // s per full revolution
  clearance: 0.65, // a robot "occupies" a node while its center is closer than this
};

export class Planner {
  constructor(graph, physics = {}, { buffer = 0.1, maxExpansions = 40000 } = {}) {
    this.g = graph;
    this.p = { ...DEFAULT_PHYSICS, ...physics };
    this.res = new Reservations(graph.n, buffer);
    this.maxExpansions = maxExpansions;
    this.distCache = new Map();
    this.profileCache = new Map();
    this.stats = { plans: 0, failures: 0, expansions: 0, ms: 0 };
  }

  profile(D) {
    const key = Math.round(D * 1000);
    let p = this.profileCache.get(key);
    if (!p) this.profileCache.set(key, (p = new Profile(D, this.p.acc, this.p.dec, this.p.vmax)));
    return p;
  }

  distTo(goal) {
    let d = this.distCache.get(goal);
    if (!d) {
      d = this.g.distancesFrom(goal);
      this.distCache.set(goal, d);
      if (this.distCache.size > 256) this.distCache.delete(this.distCache.keys().next().value);
    }
    return d;
  }

  turnDuration(from, to) {
    return (Math.abs(angleDelta(from, to)) / TAU) * this.p.turnTime;
  }

  /** Reserves a robot standing at node from t on, forever. */
  park(owner, node, t) {
    this.res.add(node, t, Infinity, owner);
  }

  /**
   * Plans a path for robot `owner` standing still at `start` with `heading`
   * at time t0 to `goal`. On success, the robot's old reservations are
   * replaced by the ones of the new plan (ending parked at goal).
   * @returns {null | {steps: object[], nodes: number[], arrival: number}}
   */
  plan(owner, start, heading, t0, goal) {
    const t = performance.now();
    this.res.clearOwner(owner);
    const result = this._search(owner, start, heading, t0, goal);
    this.stats.ms += performance.now() - t;
    this.stats.plans++;
    if (!result) {
      this.stats.failures++;
      this.park(owner, start, t0);
      return null;
    }
    for (const r of result.reservations) this.res.add(r.node, r.t0, r.t1, owner);
    return result;
  }

  _search(owner, start, heading, t0, goal) {
    const g = this.g;
    const res = this.res;
    const { vmax, clearance: c } = this.p;
    const dist = this.distTo(goal);
    if (!Number.isFinite(dist[start])) return null;
    const si = res.safeInterval(start, t0, t0, owner);
    if (!si) return null;

    const states = [{ node: start, h: heading, t: t0, iend: si.end, parent: -1, hop: null }];
    const open = new MinHeap();
    open.push(0, t0 + dist[start] / vmax);
    const best = new Map();
    let expansions = 0;

    while (open.size) {
      const [si_, f] = open.pop();
      const st = states[si_];
      if (st.closed) continue;
      st.closed = true;
      if (st.node === goal && st.iend === Infinity) {
        this.stats.expansions += expansions;
        return this._extract(states, si_, t0);
      }
      if (++expansions > this.maxExpansions) break;

      const seenDirs = [];
      for (const first of g.adj[st.node]) {
        const ang = first.ang;
        if (seenDirs.some((a) => Math.abs(angleDelta(a, ang)) < 1e-3)) continue;
        seenDirs.push(ang);
        const tau = this.turnDuration(st.h, ang);
        if (st.t + tau > st.iend) continue;

        // Straight run in this direction.
        const run = [st.node];
        const cum = [0];
        for (let e = first; e && run.length < 64; e = g.straight(e.to, ang)) {
          if (e.to === st.node) break;
          run.push(e.to);
          cum.push(cum[cum.length - 1] + e.len);
        }

        for (let k = 1; k < run.length; k++) {
          const P = this.profile(cum[k]);
          const D = cum[k];
          const b0 = P.tAt(Math.min(D, c));
          const a = new Array(k + 1);
          const b = new Array(k + 1);
          for (let i = 1; i < k; i++) {
            a[i] = P.tAt(cum[i] - c);
            b[i] = P.tAt(cum[i] + c);
          }
          a[k] = P.tAt(D - c);
          b[k] = P.T;

          let td = st.t + tau;
          for (let tries = 0; tries < 32; tries++) {
            // Earliest departure such that all passed nodes are free.
            let feasible = false;
            for (let guard = 0; guard < 64; guard++) {
              if (td + b0 > st.iend) break;
              let pushed = false;
              for (let i = 1; i <= k; i++) {
                const ce = res.conflictEnd(run[i], td + a[i], td + b[i], owner);
                if (ce >= 0) {
                  td = ce - a[i];
                  pushed = true;
                  break;
                }
              }
              if (!pushed) {
                feasible = true;
                break;
              }
              if (!Number.isFinite(td)) break;
            }
            if (!feasible) break;

            const arrival = td + P.T;
            const end = run[k];
            const sie = res.safeInterval(end, td + a[k], arrival, owner);
            if (!sie) break; // should not happen
            const key = `${end}|${headingIndex(ang)}|${Math.round(sie.start * 100)}`;
            const prev = best.get(key);
            if (prev === undefined || arrival < prev - 1e-9) {
              best.set(key, arrival);
              states.push({
                node: end,
                h: ang,
                t: arrival,
                iend: sie.end,
                parent: si_,
                hop: { run: run.slice(0, k + 1), cum: cum.slice(0, k + 1), td, tau, P, a: a.slice(), b0, hFrom: st.h },
              });
              open.push(states.length - 1, arrival + dist[end] / vmax);
            }
            if (sie.end === Infinity) break;
            // Try to reach the next free interval of the end node as well.
            td = sie.end - a[k] + 1e-6;
          }
        }
      }
    }
    this.stats.expansions += expansions;
    return null;
  }

  _extract(states, idx, t0) {
    const chain = [];
    for (let i = idx; i >= 0; i = states[i].parent) chain.push(states[i]);
    chain.reverse();
    const steps = [];
    const reservations = [];
    const nodes = [chain[0].node];
    let occStart = t0;
    let prevT = t0;
    for (let j = 1; j < chain.length; j++) {
      const st = chain[j];
      const { run, cum, td, tau, P, a, b0, hFrom } = st.hop;
      const u = run[0];
      const k = run.length - 1;
      if (td - tau > prevT + 1e-6) steps.push({ kind: "wait", node: u, t0: prevT, t1: td - tau, h: hFrom });
      if (tau > 1e-6) steps.push({ kind: "turn", node: u, t0: td - tau, t1: td, from: hFrom, to: st.h });
      steps.push({ kind: "drive", run, cum, t0: td, t1: td + P.T, P, h: st.h });
      reservations.push({ node: u, t0: occStart, t1: td + b0 });
      for (let i = 1; i < k; i++) {
        const P_ = P;
        reservations.push({ node: run[i], t0: td + a[i], t1: td + P_.tAt(cum[i] + this.p.clearance) });
      }
      for (let i = 1; i <= k; i++) nodes.push(run[i]);
      occStart = td + a[k];
      prevT = st.t;
    }
    const last = chain[chain.length - 1];
    reservations.push({ node: last.node, t0: occStart, t1: Infinity });
    return { steps, reservations, nodes, arrival: last.t, heading: last.h };
  }
}

// ---------------------------------------------------------------------------
// Robot fleet (token passing) - shared by the page and the headless test
// ---------------------------------------------------------------------------

/**
 * Pose of a robot at time t given its plan steps. Returns {x, y, h, v}.
 */
export function poseAt(g, robot, t) {
  const steps = robot.steps;
  // Advance the cursor (steps are sorted by time).
  while (robot.cursor < steps.length && steps[robot.cursor].t1 <= t) robot.cursor++;
  const s = steps[robot.cursor];
  if (!s || t < s.t0) {
    const n = robot.node;
    return { x: g.x[n], y: g.y[n], h: robot.h, v: 0 };
  }
  if (s.kind === "wait") return { x: g.x[s.node], y: g.y[s.node], h: s.h, v: 0 };
  if (s.kind === "turn") {
    const f = (t - s.t0) / (s.t1 - s.t0);
    const e = f * f * (3 - 2 * f); // smoothstep, looks like inertia
    return { x: g.x[s.node], y: g.y[s.node], h: s.from + angleDelta(s.from, s.to) * e, v: 0 };
  }
  const dt = t - s.t0;
  const d = s.P.sAt(dt);
  let i = 1;
  while (i < s.cum.length - 1 && s.cum[i] < d) i++;
  const u = s.run[i - 1];
  const v = s.run[i];
  const f = (d - s.cum[i - 1]) / (s.cum[i] - s.cum[i - 1]);
  return { x: g.x[u] + (g.x[v] - g.x[u]) * f, y: g.y[u] + (g.y[v] - g.y[u]) * f, h: s.h, v: s.P.vAt(dt) };
}

export class Fleet {
  /**
   * @param {Graph} g
   * @param {object} o
   */
  constructor(g, { robots = 10, seed = 1, crateShare = 0.3, physics = {}, dwell = [1.2, 3.5] } = {}) {
    this.g = g;
    this.rng = mulberry32(seed ^ 0x9e3779b9);
    this.planner = new Planner(g, physics);
    this.dwell = dwell;
    this.t = 0;
    this.requests = []; // user requested destinations (endpoint ids)
    this.events = [];

    const eps = [];
    for (let i = 0; i < g.n; i++) if (g.endpoint[i]) eps.push(i);
    shuffle(eps, this.rng);
    this.endpoints = eps.slice().sort((a, b) => a - b);
    const nRobots = Math.max(0, Math.min(robots, Math.floor(eps.length / 3)));
    this.crate = new Uint8Array(g.n);
    this.robots = [];
    for (let i = 0; i < nRobots; i++) {
      const node = eps[i];
      const h = (Math.floor(this.rng() * 4) * Math.PI) / 2;
      const r = { id: i, node, h, goal: node, steps: [], cursor: 0, nodes: [node], loaded: this.rng() < 0.3, idleUntil: this.rng() * 2.5, busy: false, user: false };
      this.robots.push(r);
      this.planner.park(i, node, 0);
    }
    const rest = eps.slice(nRobots);
    const crates = Math.floor(rest.length * crateShare);
    for (let i = 0; i < crates; i++) this.crate[rest[i]] = 1;
  }

  claimed() {
    const s = new Set();
    for (const r of this.robots) s.add(r.goal);
    return s;
  }

  /** Nearest unclaimed endpoint to a point (in grid units). */
  nearestFreeEndpoint(x, y) {
    const claimed = this.claimed();
    for (const q of this.requests) claimed.add(q.node);
    let best = -1;
    let bd = Infinity;
    for (const e of this.endpoints) {
      if (claimed.has(e)) continue;
      const d = Math.hypot(this.g.x[e] - x, this.g.y[e] - y);
      if (d < bd) {
        bd = d;
        best = e;
      }
    }
    return best;
  }

  /** User request: send the nearest idle robot to the endpoint nearest (x, y). */
  request(x, y) {
    const node = this.nearestFreeEndpoint(x, y);
    if (node < 0) return null;
    const req = { node, t: this.t };
    this.requests.push(req);
    if (this.requests.length > 4) this.requests.shift();
    return req;
  }

  _pickGoal(r) {
    const claimed = this.claimed();
    for (const q of this.requests) claimed.add(q.node);
    const dist = this.planner.distTo(r.node);
    const free = this.endpoints.filter((e) => !claimed.has(e) && Number.isFinite(dist[e]));
    const want = r.loaded ? 0 : 1; // loaded robots look for empty spots, empty ones for crates
    const cands = free.filter((e) => this.crate[e] === want);
    const pool = cands.length ? cands : free;
    if (!pool.length) return -1;
    // Prefer medium-length trips: long enough to be interesting, short enough
    // to keep the floor lively.
    let best = -1;
    let bestScore = -Infinity;
    for (let i = 0; i < 8; i++) {
      const e = pool[Math.floor(this.rng() * pool.length)];
      const score = -Math.abs(dist[e] - 11) + this.rng() * 4;
      if (score > bestScore) {
        bestScore = score;
        best = e;
      }
    }
    return best;
  }

  /** Advances the simulation to time t. */
  step(t, maxPlans = 4) {
    this.t = t;
    let plans = 0;
    // Robots that finished their plan become idle.
    for (const r of this.robots) {
      if (r.busy && t >= r.arrival) {
        r.busy = false;
        r.node = r.goal;
        r.h = r.endHeading;
        r.steps = [];
        r.cursor = 0;
        r.nodes = [r.node];
        // Pick up or drop a crate.
        if (r.loaded && !this.crate[r.node]) {
          r.loaded = false;
          this.crate[r.node] = 1;
          this.events.push({ kind: "drop", node: r.node, t });
        } else if (!r.loaded && this.crate[r.node]) {
          r.loaded = true;
          this.crate[r.node] = 0;
          this.events.push({ kind: "pick", node: r.node, t });
        }
        r.user = false;
        r.idleUntil = t + this.dwell[0] + this.rng() * (this.dwell[1] - this.dwell[0]);
      }
    }
    // User requests are served by the nearest idle robot (even if it is still dwelling).
    this.requests = this.requests.filter((q) => t - q.t < 30); // forget stale requests
    for (let qi = 0; qi < this.requests.length && plans < maxPlans; ) {
      const q = this.requests[qi];
      const d = this.planner.distTo(q.node);
      const idle = this.robots.filter((r) => !r.busy && r.node !== q.node && Number.isFinite(d[r.node]));
      if (!idle.length) {
        qi++;
        continue;
      }
      idle.sort((a, b) => d[a.node] - d[b.node]);
      this.requests.splice(qi, 1);
      if (this._go(idle[0], q.node, t)) idle[0].user = true;
      plans++;
    }
    // Everyone else picks a random job after dwelling for a bit.
    for (const r of this.robots) {
      if (plans >= maxPlans) break;
      if (r.busy || t < r.idleUntil) continue;
      const goal = this._pickGoal(r);
      plans++;
      if (goal < 0 || !this._go(r, goal, t)) r.idleUntil = t + 1;
    }
    if (Math.floor(t) % 10 === 0) this.planner.res.prune(t - 1);
  }

  _go(r, goal, t) {
    const res = this.planner.plan(r.id, r.node, r.h, t, goal);
    if (!res) return false;
    r.busy = true;
    r.goal = goal;
    r.steps = res.steps;
    r.cursor = 0;
    r.nodes = res.nodes;
    r.arrival = res.arrival;
    r.endHeading = res.heading;
    return true;
  }
}
