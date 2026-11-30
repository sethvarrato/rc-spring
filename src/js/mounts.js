// mounts.js — search for better spring-tab locations on the chassis and the bogie.
//
// Stage 1 (kinematics only, fast): sweep the chassis pin C and bogie pin A0 over a grid.
//   Each geometry gets an idealised LINEAR spring sized for the target ride height and sag.
//   That gives the motion ratio, over-centre margin, bump travel, and the bump capacity
//   (peak wheel load ÷ static load), which depends mainly on geometry.
// Stage 2 (spring explorer): the best geometries each get a quick spring search plus the
//   nonlinear check, so the ranking reflects a real, printable spring.
import { makeKinematics, rot } from './geometry.js';
import { axleLoads } from './analysis.js';
import { runExplorer } from './explorer.js';

export const DEFAULT_RANGES = {
  Cx: [40, 85, 5], Cz: [25, 40, 5],
  Ax: [20, 75, 5], Az: [10, 15, 5],
};

function range([a, b, st]) {
  const out = [];
  for (let v = a; v <= b + 1e-9; v += st) out.push(+v.toFixed(3));
  return out;
}

// separating-axis overlap test for two convex polygons [{x,z}]
function overlap(P, Q) {
  for (const poly of [P, Q]) {
    for (let i = 0; i < poly.length; i++) {
      const a = poly[i], b = poly[(i + 1) % poly.length];
      const nx = -(b.z - a.z), nz = b.x - a.x;
      const proj = (pp) => pp.map((p) => p.x * nx + p.z * nz);
      const p1 = proj(P), p2 = proj(Q);
      if (Math.max(...p1) < Math.min(...p2) || Math.max(...p2) < Math.min(...p1)) return false;
    }
  }
  return true;
}

// Evaluate one geometry with an idealised linear spring. Returns null if infeasible.
export function evalGeometry(design, C, A0, opts = {}) {
  const S = { ...design.susp, C, A0 };
  const eyeR = design.spring.eyeOD / 2;
  const minL = opts.minL ?? 24;
  // tabs need material around the pin
  if (C.z > S.deckZ - eyeR - 1.5 || A0.z < S.bogieTopZ + eyeR + 1.0) return null;
  if (A0.x > S.W.x - 8 || A0.x < 5 || C.x < -2) return null;
  const kin = makeKinematics(S);
  const Lcad = kin.L(0);
  if (Lcad < minL || Lcad > 75) return null;
  const W = axleLoads(design.car).design;
  const thT = kin.thetaForWheel(design.car.targetRide ?? 0);
  if (thT == null || kin.dL(thT) >= -1e-3) return null; // spring must shorten on bump
  const thB = kin.thetaBump();
  if (!(thB > thT + 0.01)) return null;
  const zT = kin.zW(thT);
  const B = kin.zW(thB) - zT;
  const s = (design.car.sagTarget ?? 30) / 100;
  const thD = kin.thetaForWheel(zT - (s / (1 - s)) * B);
  if (thD == null) return null;
  const Lc = kin.L(thD), LT = kin.L(thT);
  if (!(Lc > LT)) return null;
  const FT = (W * kin.dzW(thT)) / -kin.dL(thT);
  const k = FT / (Lc - LT);
  // tab-tab interference through the travel
  const chassisTab = [{ x: C.x - 5, z: C.z - 5 }, { x: C.x + 5, z: C.z - 5 }, { x: C.x + 5, z: S.deckZ }, { x: C.x - 5, z: S.deckZ }];
  let cap = 0, zCap = 0, fwEnd = 0;
  const n = 30;
  for (let i = 0; i <= n; i++) {
    const th = thD + ((thB - thD) * i) / n;
    const bogTab = [{ x: A0.x - 5, z: S.bogieTopZ }, { x: A0.x + 5, z: S.bogieTopZ }, { x: A0.x + 5, z: A0.z + 5 }, { x: A0.x - 5, z: A0.z + 5 }].map((p) => rot(p, th));
    if (overlap(chassisTab, bogTab)) return null;
    if (th >= thT) {
      const Fw = (k * (Lc - kin.L(th)) * -kin.dL(th)) / kin.dzW(th);
      if (Fw / W > cap) { cap = Fw / W; zCap = kin.zW(th); }
      fwEnd = Fw;
    }
  }
  const stroke = Lc - kin.L(thB);
  const progressive = fwEnd >= 0.98 * cap * W; // wheel load still rising at the stop
  const res = {
    C, A0, Lcad, mr: -kin.dL(thT) / kin.dzW(thT), mrBump: kin.motionRatio(thB), toggle: kin.zW(kin.thToggle) - zT,
    bump: B, bumpWhat: kin.bumpWhat(), cap, zCap: zCap - zT, progressive, k, FT, Fbump: k * stroke, stroke, LcIdeal: Lc,
  };
  res.score = 40 * Math.min(cap, 4) / 4 + (progressive ? 15 : 0) + 20 * Math.min(Lcad / 45, 1) + 25 * Math.min(B / 15, 1);
  return res;
}

export async function runMounts(design, ranges = DEFAULT_RANGES, { onProgress, top = 8, families = ['v', 'zigzag', 'meander', 'arc', 'diamond'] } = {}) {
  const Cxs = range(ranges.Cx), Czs = range(ranges.Cz), Axs = range(ranges.Ax), Azs = range(ranges.Az);
  const total = Cxs.length * Czs.length * Axs.length * Azs.length;
  const geoms = [];
  let i = 0;
  for (const cx of Cxs) for (const cz of Czs) for (const ax of Axs) for (const az of Azs) {
    const r = evalGeometry(design, { x: cx, z: cz }, { x: ax, z: az });
    if (r) geoms.push(r);
    if (++i % 40 === 0) { onProgress?.((0.3 * i) / total); await new Promise((res) => setTimeout(res, 0)); }
  }
  geoms.sort((a, b) => b.score - a.score);
  // stage 2 on distinct leaders (skip near-duplicates)
  const leaders = [];
  for (const g of geoms) {
    if (leaders.length >= top) break;
    if (leaders.some((l) => Math.abs(l.C.x - g.C.x) + Math.abs(l.C.z - g.C.z) + Math.abs(l.A0.x - g.A0.x) + Math.abs(l.A0.z - g.A0.z) < 8)) continue;
    leaders.push(g);
  }
  for (let j = 0; j < leaders.length; j++) {
    const g = leaders[j];
    const d = structuredClone(design);
    d.susp.C = { ...g.C }; d.susp.A0 = { ...g.A0 };
    const ex = await runExplorer(d, families, { quick: true, verifyTop: 3 });
    const best = ex.results.find((c) => c.nl && !c.nl.error) || ex.results[0];
    g.spring = best ? best.spring : null;
    g.best = best;
    g.nlScore = best?.nlScore ?? -1e9;
    onProgress?.(0.3 + (0.7 * (j + 1)) / leaders.length);
  }
  leaders.sort((a, b) => b.nlScore - a.nlScore);
  // the current geometry, with its own best spring, for reference
  const current = evalGeometry(design, design.susp.C, design.susp.A0);
  if (current) {
    const ex = await runExplorer(structuredClone(design), families, { quick: true, verifyTop: 3 });
    const best = ex.results.find((c) => c.nl && !c.nl.error) || ex.results[0];
    current.spring = best ? best.spring : null;
    current.best = best;
    current.nlScore = best?.nlScore ?? -1e9;
    current.isCurrent = true;
  }
  return { leaders, count: total, feasible: geoms.length, current };
}
