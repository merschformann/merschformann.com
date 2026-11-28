// Headless sanity check for the robot floor: simulates many floors (desktop- and
// phone-shaped) with random clicks, and counts collisions and planning failures.
// Run with: node tools/stress-test.mjs
import { generateFloor, Fleet, poseAt, mulberry32 } from "../js/mapf.js";
let collisions = 0, plans = 0, fails = 0, served = 0, reqs = 0, worst = Infinity, maxMs = 0;
for (let seed = 1; seed <= 16; seed++) {
  const mobile = seed % 2 === 0;
  const cols = mobile ? 13 : 42, rows = mobile ? 60 : 30;
  const blocked = mobile ? (c, r) => r >= 4 && r < 52 : (c, r) => c > 12 && c < 30 && r > 3 && r < 26;
  const g = generateFloor({ cols, rows, seed, blocked });
  const comps = new Set(g.comp).size;
  const f = new Fleet(g, { robots: mobile ? 18 : 36, seed });
  const rng = mulberry32(seed * 7);
  let minD = Infinity;
  for (let t = 0; t <= 240; t += 0.05) {
    if (Math.round(t / 0.05) % 40 === 0) { const q = f.request(rng() * cols, rng() * rows); if (q) reqs++; }
    const before = f.robots.filter(r => r.user).length;
    const t0 = performance.now(); f.step(t, 1); maxMs = Math.max(maxMs, performance.now() - t0);
    served += Math.max(0, f.robots.filter(r => r.user).length - before);
    const P = f.robots.map(r => poseAt(g, r, t));
    for (let i = 0; i < P.length; i++) for (let j = i + 1; j < P.length; j++) {
      const d = Math.hypot(P[i].x - P[j].x, P[i].y - P[j].y);
      minD = Math.min(minD, d); if (d < 0.7) collisions++;
    }
  }
  worst = Math.min(worst, minD); plans += f.planner.stats.plans; fails += f.planner.stats.failures;
  console.log(`seed ${seed} ${mobile ? "mobile" : "desktop"}: nodes ${g.n} comps ${comps} robots ${f.robots.length} moves ${f.events.length} minDist ${minD.toFixed(2)}`);
}
console.log({ collisions, worst, plans, fails, reqs, served, maxStepMs: maxMs });
if (collisions || fails) process.exit(1);
