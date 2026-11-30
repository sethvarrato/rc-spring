// analysis.js — couples the spring model to the bogie kinematics.
import { SpringModel } from './fem.js';
import { buildSpring, branchChains } from './shapes.js';
import { makeKinematics, springToAssembly, rot } from './geometry.js';
import { allowables } from './materials.js';

export const G = 9.80665;

export function axleLoads(car) {
  const Wtot = (car.mass_g / 1000) * G; // N
  const front = (Wtot * (car.frontPct / 100)) / 2; // per wheel = per spring
  const rear = (Wtot * (1 - car.frontPct / 100)) / 2;
  return { Wtot, front, rear, design: Math.max(front, rear) };
}

function interp(xs, ys, x) {
  if (x <= xs[0]) return ys[0];
  for (let i = 1; i < xs.length; i++) {
    if (x <= xs[i]) {
      const t = (x - xs[i - 1]) / (xs[i] - xs[i - 1] || 1);
      return ys[i - 1] + t * (ys[i] - ys[i - 1]);
    }
  }
  return ys[ys.length - 1];
}

// Full nonlinear analysis of one design.
export function analyze(design, { nSteps = 36 } = {}) {
  const { car, susp, spring, material, orientation } = design;
  const kin = makeKinematics(susp);
  const allow = allowables(material, orientation);
  const loads = axleLoads(car);
  const built = buildSpring(spring);
  const model = new SpringModel(built.mesh, material.E);
  const lin = model.linear();
  const Lc = built.Lc;

  const Lcad = kin.L(0);
  const thBump = kin.thetaBump();
  const thDS = kin.thetaDroopStop();
  const thFree = kin.thetaForChord(Lc); // where spring is unloaded
  const res = {
    built, model, lin, kin, allow, loads, Lc, Lcad,
    mrCad: kin.motionRatio(0), thBump, bumpTravelCad: kin.zW(thBump),
    warnings: [...built.warnings], flags: [],
  };

  const dBump = Lc - kin.L(thBump);
  res.deltaCad = Lc - Lcad;
  if (!(dBump > 0)) {
    res.flags.push({ level: 'bad', msg: 'The spring is never compressed anywhere in the travel range: its free length is shorter than the pin distance even at full bump. It cannot hold the car up.' });
    res.ok = false;
    return res;
  }

  // droop pose: unloaded spring, or the droop stop if that is reached first
  let thDroop = thFree;
  if (thFree == null) thDroop = -1.0;
  if (thDS != null && (thDroop == null || thDS > thDroop)) thDroop = thDS;
  const dMin = Math.max(0, Lc - kin.L(thDroop));

  // nonlinear spring curve along the travel
  const dMax = dBump * 1.02;
  const deltas = [];
  for (let i = 1; i <= nSteps; i++) deltas.push((dMax * i) / nSteps);
  const path = model.path(deltas);
  const pts = [{ delta: 0, F: 0, sMaxT: 0, sMaxC: 0, u: new Float64Array(model.n), gap: model.minSelfGap(new Float64Array(model.n)) }];
  for (const p of path) {
    if (p.failed) { res.flags.push({ level: 'warn', msg: `The solver could not follow the spring past ${p.delta.toFixed(2)} mm of compression (it may snap through or buckle). Results beyond that point are cut off.` }); break; }
    pts.push({ delta: p.delta, F: p.F, sMaxT: p.sMaxT, sMaxC: p.sMaxC, locT: p.locT, locC: p.locC, u: p.u, elems: p.elems, gap: model.minSelfGap(p.u) });
  }
  // attach kinematics to each point
  for (const p of pts) {
    const th = kin.thetaForChord(Lc - p.delta);
    p.theta = th;
    if (th == null) continue;
    p.zW = kin.zW(th);
    p.Fw = (p.F * Math.abs(kin.dL(th))) / kin.dzW(th);
  }
  const curve = pts.filter((p) => p.theta != null && p.delta >= dMin - 1e-9);
  // prepend exact droop point if a droop stop gives preload
  res.curve = curve;
  res.pathAll = pts;
  res.dMin = dMin;
  res.thDroop = thDroop;
  res.zDroop = kin.zW(thDroop);
  res.preloadAtDroop = dMin > 0 ? interp(pts.map((p) => p.delta), pts.map((p) => p.F), dMin) : 0;

  const ds = pts.map((p) => p.delta);
  const at = (delta) => {
    const f = (k) => interp(ds, pts.map((p) => p[k] ?? 0), delta);
    return { delta, F: f('F'), sMaxT: f('sMaxT'), sMaxC: f('sMaxC'), gap: f('gap') };
  };

  // static equilibrium for each axle
  const solveStatic = (W) => {
    const c = curve;
    if (c.length < 2) return null;
    if (c[0].Fw >= W) return { onDroopStop: true, ...poseAt(c[0].delta) };
    for (let i = 1; i < c.length; i++) {
      if (c[i].Fw >= W) {
        const t = (W - c[i - 1].Fw) / (c[i].Fw - c[i - 1].Fw);
        return poseAt(c[i - 1].delta + t * (c[i].delta - c[i - 1].delta));
      }
    }
    return { bottomed: true, ...poseAt(c[c.length - 1].delta) };
  };
  const poseAt = (delta) => {
    const th = kin.thetaForChord(Lc - delta);
    const s = at(delta);
    return { ...s, theta: th, zW: kin.zW(th), Fw: (s.F * Math.abs(kin.dL(th))) / kin.dzW(th) };
  };

  res.poseAt = poseAt;
  res.staticFront = solveStatic(loads.front);
  res.staticRear = solveStatic(loads.rear);
  res.staticDesign = loads.front >= loads.rear ? res.staticFront : res.staticRear;
  res.cad = res.deltaCad > 0 ? poseAt(res.deltaCad) : { delta: res.deltaCad, F: 0, sMaxT: 0, sMaxC: 0, theta: 0, zW: 0 };
  const dReach = Math.min(dBump, pts[pts.length - 1].delta);
  res.bump = poseAt(dReach);
  res.zBump = res.bump.zW;

  // wheel rate at static (finite difference on the curve)
  const sd = res.staticDesign;
  if (sd) {
    const e = Math.max(0.05, dBump * 0.02);
    const a = poseAt(Math.max(dMin, sd.delta - e)), b = poseAt(Math.min(dReach, sd.delta + e));
    res.wheelRate = (b.Fw - a.Fw) / (b.zW - a.zW);
    res.springRate = (b.F - a.F) / (b.delta - a.delta);
    const mCorner = loads.design / G; // kg
    res.natFreq = res.wheelRate > 0 ? Math.sqrt((res.wheelRate * 1000) / mCorner) / (2 * Math.PI) : NaN;
    res.rideOffset = sd.zW; // + means wheel sits higher in the arch than CAD -> chassis lower
  }

  // stress-limited travel and self contact
  res.stressLimit = null;
  res.contactAt = null;
  for (const p of pts) {
    if (res.stressLimit == null && (p.sMaxT >= allow.peak || -p.sMaxC >= allow.peakComp)) res.stressLimit = p;
    if (res.contactAt == null && p.gap < 0 && p.delta > 0) res.contactAt = p;
  }
  if (res.stressLimit) res.stressLimit = { ...res.stressLimit, ...poseAt(res.stressLimit.delta) };
  if (res.contactAt) res.contactAt = { ...res.contactAt, ...poseAt(res.contactAt.delta) };
  // usable bump = geometric limit, or earlier if the stress limit / self-contact comes first.
  // The tool assumes a bump stop is fitted there, so fit/clearance/pin checks use this pose.
  res.dUsable = Math.min(dReach, res.stressLimit?.delta ?? Infinity, res.contactAt?.delta ?? Infinity);
  res.usable = poseAt(res.dUsable);
  res.zUsable = res.usable.zW;
  res.needsStop = res.dUsable < dReach - 1e-6;
  if (sd) res.sag = (sd.zW - res.zDroop) / (res.zUsable - res.zDroop);
  // bump capacity: the most wheel load the springs push back with before the stop
  let pk = null;
  for (const p of curve) if (p.delta <= res.dUsable + 1e-9 && Number.isFinite(p.Fw) && (!pk || p.Fw > pk.Fw)) pk = p;
  if (!pk || res.usable.Fw > pk.Fw) pk = res.usable;
  res.peakWheel = pk;
  res.bumpCapacity = pk ? pk.Fw / loads.design : NaN;

  // clearance to chassis/bogie at static and bump
  res.clearStatic = sd ? clearance(design, res, sd.delta) : null;
  res.clearBump = clearance(design, res, res.dUsable);
  res.clearCad = res.deltaCad > 0 ? clearance(design, res, res.deltaCad) : null;

  // paper-clip pin: simply supported across the clevis, eye load spread over the spring width
  res.pin = pinCheck(design, res);

  // energy hand calc
  res.energy = energyCheck(design, res);

  // checks & flags
  buildFlags(design, res);
  res.ok = !res.flags.some((f) => f.level === 'bad');
  return res;
}

// Deformed spring centreline/outline in assembly coordinates at chord compression delta.
export function assemblyShape(design, res, delta) {
  const { kin, model, built, Lc } = res;
  const th = kin.thetaForChord(Lc - delta);
  if (th == null) return null;
  // find/interpolate displacement field
  const P = res.pathAll;
  let u;
  if (delta <= 0) u = new Float64Array(model.n);
  else {
    let i = P.findIndex((p) => p.delta >= delta);
    if (i < 0) i = P.length - 1;
    if (i === 0) u = P[0].u;
    else {
      const a = P[i - 1], b = P[i];
      const t = Math.min(1, (delta - a.delta) / (b.delta - a.delta || 1));
      u = a.u.map((v, k) => v + t * (b.u[k] - v));
    }
  }
  const def = model.deformed(u);
  const chains = branchChains(built, def);
  const A = kin.A(th);
  const map = springToAssembly(design.susp, A, design.susp.flip);
  return { theta: th, A, chains: chains.map((c) => ({ pts: c.pts.map(map), hs: c.hs, local: c.pts })), map };
}

function clearance(design, res, delta) {
  const S = design.susp;
  const sh = assemblyShape(design, res, delta);
  if (!sh) return null;
  let best = { gap: Infinity, what: '' };
  const consider = (g, what) => { if (g < best.gap) best = { gap: g, what }; };
  for (const c of sh.chains) {
    c.pts.forEach((p, i) => {
      // skip points inside the eyes (they sit between the tabs)
      const h2 = c.hs[i] / 2;
      const dA = Math.hypot(p.x - sh.A.x, p.z - sh.A.z), dC = Math.hypot(p.x - S.C.x, p.z - S.C.z);
      if (dA < design.spring.eyeOD * 0.75 || dC < design.spring.eyeOD * 0.75) return;
      consider(S.deckZ - (p.z + h2), 'chassis deck');
      const pb = rot(p, -sh.theta);
      if (pb.x > -7.5) consider(pb.z - h2 - S.bogieTopZ, 'bogie plate');
      consider(p.x - h2 + 7.5, 'chassis tub wall / hinge');
    });
  }
  return best;
}

export function pinCheck(design, res) {
  const S = design.susp, sp = design.spring;
  const Fmax = Math.max(...res.pathAll.filter((p) => p.delta <= res.dUsable + 1e-9).map((p) => p.F ?? 0), res.usable?.F ?? 0, 0);
  const span = S.clevisGap + S.tabThick; // tab centre to tab centre
  const M = (Fmax / 4) * (span - Math.min(sp.w, S.clevisGap) / 2);
  const d = S.pinDia;
  const sigma = (32 * M) / (Math.PI * d ** 3);
  const Fs = res.staticDesign?.F ?? 0;
  return {
    Fmax, span, M, sigma, sf: S.pinYield / sigma,
    bearingEye: Fmax / (d * sp.w), bearingTab: Fmax / (2 * d * S.tabThick), bearingStatic: Fs / (d * sp.w),
    slopEye: sp.hole - d, slopTab: S.tabHole - d,
  };
}

// Energy needed for the wheel travel vs what the material can store.
export function energyCheck(design, res) {
  const { allow, loads } = res;
  const E = design.material.E;
  const W = loads.design;
  const s = (design.car.sagTarget ?? 30) / 100;
  const B = Math.max(1e-6, res.zBump - (design.car.targetRide ?? 0));
  const T = B / (1 - s);
  const need = (W * T) / (2 * s); // N·mm, linear wheel spring with sag s of total travel T
  const capPerVol = (allow.peak ** 2) / (6 * E); // ideal constant-stress bending, rectangle: (1/3)·σ²/2E
  const minVol = need / capPerVol;
  const beamVol = res.built.mesh.elems.reduce((a, e) => a + e.w * e.h * Math.hypot(res.built.mesh.nodes[e.n2].x - res.built.mesh.nodes[e.n1].x, res.built.mesh.nodes[e.n2].y - res.built.mesh.nodes[e.n1].y), 0);
  // energy actually stored up to stress limit or bump
  const P = res.pathAll;
  const lim = res.stressLimit ? res.stressLimit.delta : P[P.length - 1].delta;
  let stored = 0;
  for (let i = 1; i < P.length && P[i].delta <= lim + 1e-9; i++) stored += 0.5 * (P[i].F + P[i - 1].F) * (P[i].delta - P[i - 1].delta);
  return { W, s, B, T, need, capPerVol, minVol, beamVol, stored, efficiency: stored / (beamVol * capPerVol) };
}

function buildFlags(design, res) {
  const f = res.flags;
  const { allow, kin } = res;
  if (kin.thetaBumpGeom() > kin.thToggle - 0.02) {
    f.push({ level: 'warn', msg: `Over-centre: at ${kin.zW(kin.thToggle).toFixed(1)} mm of wheel travel the spring line passes through the hinge (motion ratio drops to 0), before the first hard contact (${kin.bumpWhat()}, at ${kin.zW(kin.thetaBumpGeom()).toFixed(1)} mm). The suspension gets softer as it compresses (falling rate). Add a bump stop below this point, or move the chassis pin so the spring stays more upright.` });
  }
  const sp = design.spring, S = design.susp;
  const sd = res.staticDesign;
  if (sp.w > S.clevisGap - 0.2) f.push({ level: 'bad', msg: `Spring width ${sp.w.toFixed(2)} mm does not fit the ${S.clevisGap} mm clevis with clearance (use ≤ ${(S.clevisGap - 0.3).toFixed(1)} mm).` });
  if (sp.hole < S.pinDia + 0.1) f.push({ level: 'warn', msg: `Eye hole ${sp.hole} mm is tight on the ${S.pinDia} mm paper-clip pin. Printed holes come out undersize, so allow about +0.2–0.3 mm.` });
  if (sp.hole > S.pinDia + 0.6) f.push({ level: 'warn', msg: `Eye hole ${sp.hole} mm is ${(sp.hole - S.pinDia).toFixed(1)} mm bigger than the ${S.pinDia} mm pin, so the suspension will rattle. About pin + 0.3 mm is enough.` });
  if (S.tabHole > S.pinDia + 0.6) f.push({ level: 'info', msg: `The chassis/bogie tab holes (${S.tabHole} mm in CAD) are loose on a ${S.pinDia} mm paper clip. About ${(S.pinDia + 0.3).toFixed(1)} mm would remove slop. A slightly tight hole also stops the pin walking out.` });
  if (res.pin) {
    const pc = res.pin;
    if (pc.sf < 1) f.push({ level: 'bad', msg: `The paper-clip pin bends permanently at the bump stop: bending stress ${pc.sigma.toFixed(0)} MPa vs about ${S.pinYield} MPa yield (force ${pc.Fmax.toFixed(1)} N across a ${pc.span.toFixed(0)} mm span). Use a jumbo clip, two wires side by side, a thinner clevis span, or a softer spring.` });
    else if (pc.sf < 1.5) f.push({ level: 'warn', msg: `The paper-clip pin is close to yielding at full bump (${pc.sigma.toFixed(0)} MPa vs ${S.pinYield} MPa, safety factor ${pc.sf.toFixed(2)}).` });
  }
  if (sp.eyeOD - sp.hole < 2 * 0.8) f.push({ level: 'warn', msg: 'The eye wall is thinner than 2 perimeters (0.8 mm per side).' });
  const hmin = sp.taper ? Math.min(sp.hMin ?? 1.2, sp.h) : sp.h;
  if (hmin < 0.8) f.push({ level: 'bad', msg: `The thinnest section (${hmin} mm) is below 2 perimeters with a 0.4 mm nozzle.` });
  else if (hmin < 1.2) f.push({ level: 'warn', msg: `The thinnest section (${hmin} mm) is under 3 perimeters, so print quality will strongly affect stiffness.` });
  if (sp.w / sp.h < 3) f.push({ level: 'warn', msg: `Width/thickness = ${(sp.w / sp.h).toFixed(1)}. Below about 3 the spring is not much stiffer out of plane than in plane, so it may twist sideways.` });

  if (res.deltaCad > 0.3) f.push({ level: 'info', msg: `Free pin distance ${res.Lc.toFixed(1)} mm vs ${res.Lcad.toFixed(1)} mm between the pins at the CAD pose: the spring has to be squeezed ${res.deltaCad.toFixed(1)} mm (${res.cad.F.toFixed(1)} N) to fit the CAD pose. Install it with the wheels hanging, or the force goes straight into the bend.` });
  if (res.deltaCad < -0.3) f.push({ level: 'warn', msg: `Free pin distance ${res.Lc.toFixed(1)} mm is SHORTER than the ${res.Lcad.toFixed(1)} mm at the CAD pose, so the car will sit above the CAD pose with the bogie hanging.` });

  if (!sd) f.push({ level: 'bad', msg: 'No static equilibrium was found.' });
  else {
    if (sd.bottomed) f.push({ level: 'bad', msg: 'Too soft: the car bottoms out on the bump stop under its own weight.' });
    if (sd.onDroopStop) f.push({ level: 'warn', msg: 'Preload on the droop stop is higher than the car weight, so the suspension will not move until hit by a bump.' });
    if (sd.sMaxT > allow.sustain) f.push({ level: 'bad', msg: `Stress while parked ${sd.sMaxT.toFixed(1)} MPa is above the creep allowable ${allow.sustain.toFixed(1)} MPa. The spring will slowly sag and take a permanent set.` });
    const sag = res.sag * 100, tgt = design.car.sagTarget ?? 30;
    if (Math.abs(sag - tgt) > 10) f.push({ level: 'warn', msg: `Sag ${sag.toFixed(0)}% is far from the ${tgt}% target.` });
    if (Math.abs(res.rideOffset - (design.car.targetRide ?? 0)) > 3) f.push({ level: 'warn', msg: `The car sits ${Math.abs(res.rideOffset).toFixed(1)} mm ${res.rideOffset > 0 ? 'lower' : 'higher'} than the CAD pose. Use "Fit free length" to correct this.` });
  }
  if (Number.isFinite(res.bumpCapacity) && res.bumpCapacity < 2 && sd && !sd.bottomed) {
    f.push({ level: 'warn', msg: `Low bump capacity: the wheel load peaks at only ${res.bumpCapacity.toFixed(2)}× the static corner weight, at ${res.peakWheel.zW.toFixed(1)} mm of travel. Past that point the falling motion ratio wins, and any hit above about ${res.bumpCapacity.toFixed(1)} g drives the bogie to the stop however strong the spring is. Moving the spring tabs fixes this (see the Mount optimizer tab); a stiffer spring alone does not.` });
  }
  if (res.stressLimit && res.stressLimit.zW < res.zBump - 0.5) f.push({ level: 'warn', msg: `Peak stress reaches the allowable at ${res.stressLimit.zW.toFixed(1)} mm of wheel travel from the CAD pose, before the bump stop (${res.zBump.toFixed(1)} mm). Add a physical bump stop at about that height, or soften the spring.` });
  if (res.contactAt) f.push({ level: 'warn', msg: `Parts of the spring touch each other at ${res.contactAt.zW.toFixed(1)} mm of wheel travel.` });
  for (const [k, c] of [['static', res.clearStatic], [res.needsStop ? 'the bump stop' : 'full bump', res.clearBump]]) {
    if (c && c.gap < 0) f.push({ level: 'bad', msg: `At ${k} the spring hits the ${c.what} (overlap ${(-c.gap).toFixed(1)} mm).` });
    else if (c && c.gap < 1) f.push({ level: 'warn', msg: `At ${k}, clearance to the ${c.what} is only ${c.gap.toFixed(1)} mm.` });
  }
  if (design.material.Tg < 65) f.push({ level: 'info', msg: `${design.material.label} softens above about ${design.material.Tg - 10} °C. Do not leave the car in a hot vehicle or in direct sun.` });
}

// ------------------------------------------------------------------------------
// Fit free length (Lc) so the static pose of the heavier axle hits the target ride.
export function fitFreeLength(design, { iters = 12 } = {}) {
  if (design.spring.type === 'custom') throw new Error('Fit free length works on the parametric shapes. For custom points, edit the points instead.');
  const kin = makeKinematics(design.susp);
  const target = design.car.targetRide ?? 0;
  const err = (Lc) => {
    const d = structuredClone(design);
    d.spring.params.Lc = Lc;
    const r = analyze(d, { nSteps: 24 });
    if (!r.staticDesign) return { e: NaN, r };
    return { e: r.staticDesign.zW - target, r };
  };
  // initial guess from linear model
  let L0 = linearFitLc(design);
  if (!Number.isFinite(L0)) L0 = kin.L(0) + 3;
  let L1 = L0 + 0.5;
  let e0 = err(L0).e, e1 = err(L1).e;
  for (let i = 0; i < iters && Number.isFinite(e0) && Number.isFinite(e1); i++) {
    if (Math.abs(e1) < 0.02) break;
    const L2 = L1 - (e1 * (L1 - L0)) / (e1 - e0 || 1e-9);
    L0 = L1; e0 = e1;
    L1 = Math.max(kin.L(kin.thetaBump()) + 0.2, Math.min(L2, 120));
    e1 = err(L1).e;
  }
  return L1;
}

// Linear estimate of the free length that puts the heavier axle at the target ride.
export function linearFitLc(design, iters = 4) {
  const kin = makeKinematics(design.susp);
  const W = axleLoads(design.car).design;
  const th = kin.thetaForWheel(design.car.targetRide ?? 0) ?? 0;
  const Ft = (W * kin.dzW(th)) / Math.abs(kin.dL(th));
  const Lt = kin.L(th);
  let Lc = design.spring.params.Lc;
  for (let i = 0; i < iters; i++) {
    const d = structuredClone(design);
    d.spring.params.Lc = Lc;
    const b = buildSpring(d.spring, { maxElem: 2 });
    const k = new SpringModel(b.mesh, d.material.E).linear().k;
    Lc = Lt + Ft / k;
  }
  return Lc;
}
