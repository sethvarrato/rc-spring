// explorer.js — sweep shape families, screen with the linear model, rank, then verify
// the leaders with the full nonlinear analysis.
import { SpringModel } from './fem.js';
import { buildSpring } from './shapes.js';
import { makeKinematics, springToAssembly } from './geometry.js';
import { allowables } from './materials.js';
import { axleLoads, analyze } from './analysis.js';

const H_SET = [1.2, 1.6, 2.0, 2.4];

export function candidateList(design, families) {
  const w = Math.min(design.spring.w, design.susp.clevisGap - 0.4);
  const common = { w, eyeOD: design.spring.eyeOD, hole: design.spring.hole, hMin: 1.2 };
  const out = [];
  const push = (type, params, h, taper) => out.push({ ...common, type, params: { Lc: 45, ...params }, h, taper, R: Math.max(1.5 * h, design.spring.R) });
  for (const h of H_SET) for (const taper of [false, true]) {
    if (taper && h <= common.hMin) continue; // taper would be identical to constant thickness
    if (families.includes('v')) for (const d of [10, 15, 20, 25, 30, 35]) for (const a of [0.5, 0.8, 1.05]) push('v', { d, a }, h, taper);
    if (families.includes('zigzag')) for (const n of [2, 3, 4, 5]) for (const d of [6, 9, 12, 15]) push('zigzag', { n, d }, h, taper);
    if (families.includes('meander')) for (const n of [3, 4, 5, 6, 7]) for (const d of [5, 7, 9, 11, 13]) push('meander', { n, d }, h, taper);
    if (!taper && families.includes('arc')) for (const s of [8, 12, 16, 20, 25, 30, 40]) push('arc', { s }, h, false);
    if (families.includes('diamond')) for (const d of [8, 12, 16, 20]) push('diamond', { d, a: 0.5 }, h, taper);
  }
  return out;
}

// Linear screening of one spring. Free length is fitted so the heavier axle sits at the target ride.
export function screen(design, spring, ctx) {
  const { kin, Ft, Lt, thT, allow, rho } = ctx;
  let Lc = Lt + 2;
  let built, lin, model;
  try {
    for (let i = 0; i < 4; i++) {
      spring.params.Lc = Lc;
      built = buildSpring(spring, { maxElem: 2 });
      lin = new SpringModel(built.mesh, design.material.E).linear();
      const nl = Lt + Ft / lin.k;
      if (Math.abs(nl - Lc) < 0.01) { Lc = nl; break; }
      Lc = nl;
    }
    spring.params.Lc = Lc;
    built = buildSpring(spring, { maxElem: 2 });
    model = new SpringModel(built.mesh, design.material.E);
    lin = model.linear();
  } catch (e) {
    return null;
  }
  if (!(Lc > 5 && Lc < 150)) return null;
  const sT = Math.max(lin.sMaxT, 1e-9), sC = Math.max(-lin.sMaxC, 1e-9); // MPa per N
  const sStatT = Ft * sT, sStatC = Ft * sC;
  const Flim = Math.min(allow.peak / sT, allow.peakComp / sC);
  const thBump = kin.thetaBump();
  const zBump = kin.zW(thBump);
  const thLim = kin.thetaForChord(Lc - Flim / lin.k);
  const zLim = thLim == null ? zBump : Math.min(zBump, kin.zW(thLim));
  const thFree = kin.thetaForChord(Lc);
  if (thFree == null) return null; // free length beyond the reachable droop range
  const zFree = kin.zW(thFree);
  const zStatic = kin.zW(thT);
  const usable = zLim - zStatic;
  const sag = (zStatic - zFree) / (zLim - zFree);
  // clearance at the CAD pose (undeformed) and at full bump (linear deformed shape)
  const Fb = lin.k * (Lc - kin.L(thBump));
  const clear = Math.min(
    quickClearance(design, built, kin, 0, built.mesh.nodes, built.mesh.elems),
    quickClearance(design, built, kin, thBump, model.deformed(lin.u.map((v) => v * Fb)), built.mesh.elems),
  );
  const massG = (built.volume / 1000) * rho;
  const sfStatic = Math.min(allow.sustain / sStatT, (1.2 * allow.sustain) / sStatC);
  const fits = clear >= 0.5 && spring.w <= design.susp.clevisGap - 0.3;
  const creepOk = sfStatic >= 1;
  const sagOk = Math.abs(sag * 100 - (design.car.sagTarget ?? 30)) <= 12;
  const feasible = fits && creepOk && usable > 0;
  return {
    spring: structuredClone(spring), Lc, k: lin.k, sStatT, sStatC, sfStatic, usable, zBump: zBump - zStatic, sag, clear, massG, fits, creepOk, sagOk, feasible,
    warnings: built.warnings,
  };
}

function quickClearance(design, built, kin, th, nodes, elems) {
  const S = design.susp;
  const A = kin.A(th);
  const map = springToAssembly(S, A, S.flip);
  const c = Math.cos(-th), sn = Math.sin(-th);
  let g = Infinity;
  for (const e of elems) {
    const p = map(nodes[e.n1]);
    const dA = Math.hypot(p.x - A.x, p.z - A.z), dC = Math.hypot(p.x - S.C.x, p.z - S.C.z);
    if (dA < design.spring.eyeOD * 0.75 || dC < design.spring.eyeOD * 0.75) continue;
    const h2 = e.h / 2;
    g = Math.min(g, S.deckZ - p.z - h2, p.x - h2 + 7.5);
    const pb = { x: p.x * c - p.z * sn, z: p.x * sn + p.z * c }; // into bogie frame
    if (pb.x > -7.5) g = Math.min(g, pb.z - h2 - S.bogieTopZ);
  }
  return g;
}

export function score(c, design) {
  // feasible first, then sag close to target, then usable bump travel, then light
  const tgt = (design.car.sagTarget ?? 30) / 100;
  const v = (c.feasible ? 1000 : 0) + (c.sagOk ? 200 : 0) + Math.min(c.usable, 40) * 5 - Math.abs(c.sag - tgt) * 50
    + Math.min(c.sfStatic, 2) * 20 - c.massG * 0.5;
  return Number.isFinite(v) ? v : -1e9;
}

// Runs asynchronously in chunks; onProgress(fraction) and returns sorted results.
export async function runExplorer(design, families, { onProgress, verifyTop = 8 } = {}) {
  const kin = makeKinematics(design.susp);
  const loads = axleLoads(design.car);
  const thT = kin.thetaForWheel(design.car.targetRide ?? 0) ?? 0;
  const Ft = (loads.design * kin.dzW(thT)) / Math.abs(kin.dL(thT));
  const ctx = { kin, Ft, Lt: kin.L(thT), thT, allow: allowables(design.material, design.orientation), rho: design.material.rho };
  const cands = candidateList(design, families);
  const results = [];
  for (let i = 0; i < cands.length; i++) {
    const r = screen(design, cands[i], ctx);
    if (r) { r.score = score(r, design); results.push(r); }
    if (i % 12 === 0) { onProgress?.((0.8 * i) / cands.length); await new Promise((res) => setTimeout(res, 0)); }
  }
  results.sort((a, b) => b.score - a.score);
  // nonlinear verification of the leaders
  const top = results.slice(0, verifyTop);
  for (let i = 0; i < top.length; i++) {
    const d = structuredClone(design);
    d.spring = { ...d.spring, ...top[i].spring };
    try {
      const a = analyze(d, { nSteps: 24 });
      top[i].nl = {
        sag: a.sag, ride: a.staticDesign?.zW, sStatT: a.staticDesign?.sMaxT, sStatC: a.staticDesign?.sMaxC,
        zLim: a.stressLimit ? a.stressLimit.zW : a.zBump, ok: a.ok, nBad: a.flags.filter((f) => f.level === 'bad').length,
        flags: a.flags.filter((f) => f.level !== 'info').map((f) => f.msg),
      };
      // re-score with the nonlinear numbers
      const tgt = (design.car.sagTarget ?? 30) / 100;
      const nlUsable = (top[i].nl.zLim ?? 0) - (top[i].nl.ride ?? 0);
      top[i].nlScore = (a.ok ? 1000 : 0) - 300 * top[i].nl.nBad + Math.min(nlUsable, 40) * 5 - Math.abs((a.sag ?? 0) - tgt) * 150
        + Math.min(top[i].sfStatic, 2) * 20 - top[i].massG * 0.5;
    } catch (e) { top[i].nl = { error: String(e) }; }
    onProgress?.(0.8 + (0.2 * (i + 1)) / top.length);
    await new Promise((res) => setTimeout(res, 0));
  }
  top.sort((a, b) => (b.nlScore ?? -1e9) - (a.nlScore ?? -1e9));
  results.splice(0, top.length, ...top);
  return { results, count: cands.length, Ft };
}
