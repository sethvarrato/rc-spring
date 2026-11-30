// calibrate.js — back-calculate the printed material's stiffness (and optionally its
// strength) from a simple weight test on a printed spring.
//
// Test: hang the spring from a paper-clip pin through one eye and hang known masses from
// the other eye ("tension"), or stand it up and stack masses on the top eye
// ("compression"). Record the pin-to-pin distance for each mass.
//
// For a given displacement path every internal force in the beam model is proportional to
// E (both EA and EI scale with E), so F_model(δ; E) = (E/E0)·F_model(δ; E0), even at large
// deflection. A one-parameter least-squares fit for α = E/E0 is therefore exact.
import { SpringModel } from './fem.js';
import { buildSpring } from './shapes.js';
import { G } from './analysis.js';

export function parseRows(text) {
  return String(text || '')
    .split(/\n+/)
    .map((l) => l.trim())
    .filter((l) => l && !l.startsWith('#'))
    .map((l) => l.split(/[\s,;\t]+/).map(Number))
    .filter((a) => a.length >= 2 && Number.isFinite(a[0]) && Number.isFinite(a[1]))
    .map(([g, L]) => ({ g, L }));
}

function interp(xs, ys, x) {
  for (let i = 1; i < xs.length; i++) {
    if (x <= xs[i]) {
      const t = (x - xs[i - 1]) / (xs[i] - xs[i - 1] || 1);
      return ys[i - 1] + t * (ys[i] - ys[i - 1]);
    }
  }
  return NaN;
}

// calib: { mode: 'tension'|'compression', text, breakG, hangerG }
export function calibrate(design, calib) {
  const rows = parseRows(calib.text).sort((a, b) => a.g - b.g);
  if (rows.length < 2) throw new Error('Enter at least two rows: the zero-load reading plus one loaded reading.');
  const hanger = Number(calib.hangerG) || 0; // cup / hook mass that is always on
  const ref = rows[0];
  // extension (tension test) or shortening (compression test) relative to the first reading
  const pts = rows.slice(1).map((r) => {
    const change = r.L - ref.L;
    return { g: r.g, L: r.L, F: ((r.g - ref.g) / 1000) * G, delta: calib.mode === 'compression' ? -change : change };
  });
  if (pts.some((p) => p.delta < -0.05)) {
    throw new Error(calib.mode === 'tension'
      ? 'In a hanging (tension) test the pin distance should GROW with load. Check the test mode and the readings.'
      : 'In a compression test the pin distance should SHRINK with load. Check the test mode and the readings.');
  }
  const deltas = pts.map((p) => p.delta);
  const E0 = design.material.E;
  const built = buildSpring(design.spring);
  const model = new SpringModel(built.mesh, E0);
  // reference reading already carries the hanger load: start the model at that force
  const Fref = ((ref.g + hanger) / 1000) * G;
  const maxD = Math.max(...deltas.map(Math.abs), 0.1);
  const breakF = calib.breakG ? ((Number(calib.breakG) + hanger) / 1000) * G : null;
  // model path (compression +, tension -), extended far enough to reach the break force
  const dir = calib.mode === 'compression' ? 1 : -1;
  const steps = 40;
  let span = maxD * 1.6 + 1;
  let path = model.path(Array.from({ length: steps }, (_, i) => (dir * span * (i + 1)) / steps));
  const ok = path.filter((p) => !p.failed);
  const dAbs = [0, ...ok.map((p) => Math.abs(p.delta))];
  const Fm = [0, ...ok.map((p) => Math.abs(p.F))];
  const sT = [0, ...ok.map((p) => p.sMaxT)];
  // model is at E0; with scale α the force at a given |δ| is α·Fm(|δ|).
  // The reference reading sits at |δ_ref| where α·Fm = Fref; readings are offsets from it.
  // Solve α by least squares with that coupling (1-D search).
  const dOf = (F, a) => {
    // |δ| at which α·Fm(|δ|) = F (Fm monotonic increasing)
    const target = F / a;
    for (let i = 1; i < Fm.length; i++) if (Fm[i] >= target) {
      const t = (target - Fm[i - 1]) / (Fm[i] - Fm[i - 1] || 1);
      return dAbs[i - 1] + t * (dAbs[i] - dAbs[i - 1]);
    }
    return NaN;
  };
  const sse = (a) => {
    const d0 = Fref > 0 ? dOf(Fref, a) : 0;
    let s = 0;
    for (const p of pts) {
      const dm = dOf(Fref + p.F, a) - d0;
      if (!Number.isFinite(dm)) return Infinity;
      s += (Math.abs(p.delta) - dm) ** 2;
    }
    return s;
  };
  // golden-section search on log α
  let lo = Math.log(0.05), hi = Math.log(20);
  const gr = (Math.sqrt(5) - 1) / 2;
  let x1 = hi - gr * (hi - lo), x2 = lo + gr * (hi - lo);
  let f1 = sse(Math.exp(x1)), f2 = sse(Math.exp(x2));
  for (let k = 0; k < 80; k++) {
    if (f1 < f2) { hi = x2; x2 = x1; f2 = f1; x1 = hi - gr * (hi - lo); f1 = sse(Math.exp(x1)); }
    else { lo = x1; x1 = x2; f1 = f2; x2 = lo + gr * (hi - lo); f2 = sse(Math.exp(x2)); }
  }
  const alpha = Math.exp(0.5 * (lo + hi));
  const d0 = Fref > 0 ? dOf(Fref, alpha) : 0;
  const fitted = pts.map((p) => ({ ...p, model: dOf(Fref + p.F, alpha) - d0, model0: dOf(Fref + p.F, 1) - (Fref > 0 ? dOf(Fref, 1) : 0) }));
  const mean = fitted.reduce((a, p) => a + Math.abs(p.delta), 0) / fitted.length;
  const ssTot = fitted.reduce((a, p) => a + (Math.abs(p.delta) - mean) ** 2, 0);
  const ssRes = fitted.reduce((a, p) => a + (Math.abs(p.delta) - p.model) ** 2, 0);
  // simple linear slope of the measurements (through the reference point)
  const kMeas = fitted.reduce((a, p) => a + p.F * Math.abs(p.delta), 0) / fitted.reduce((a, p) => a + p.delta ** 2, 0);

  let strength = null;
  if (breakF) {
    const dB = dOf(breakF, alpha);
    if (Number.isFinite(dB)) {
      // stresses scale with α at a given displacement; max tension at break
      strength = { F: breakF, delta: dB, sigma: alpha * interp(dAbs, sT, dB) };
    } else strength = { F: breakF, error: 'The break load is beyond the modelled range.' };
  }
  return {
    alpha, E: alpha * E0, E0, r2: ssTot > 0 ? 1 - ssRes / ssTot : NaN, rms: Math.sqrt(ssRes / fitted.length),
    points: fitted, kMeas, kModel: alpha * model.linear().k, strength,
    curve: dAbs.map((d, i) => ({ delta: d, F: alpha * Fm[i], F0: Fm[i] })), Fref, d0,
  };
}

// Synthetic readings for the current spring, as if the printed part had E = factor·E_nominal.
// Used for the "Fill example data" button so the example is consistent with the spring.
export function exampleReadings(design, { mode = 'tension', factor = 0.85, hangerG = 8 } = {}) {
  const built = buildSpring(design.spring);
  const model = new SpringModel(built.mesh, design.material.E * factor);
  const dir = mode === 'compression' ? 1 : -1;
  const path = model.path(Array.from({ length: 40 }, (_, i) => (dir * 10 * (i + 1)) / 40)).filter((p) => !p.failed);
  const d = [0, ...path.map((p) => Math.abs(p.delta))], F = [0, ...path.map((p) => Math.abs(p.F))];
  const dAt = (f) => { for (let i = 1; i < F.length; i++) if (F[i] >= f) return d[i - 1] + ((f - F[i - 1]) / (F[i] - F[i - 1])) * (d[i] - d[i - 1]); return NaN; };
  const L0 = built.Lc;
  const lines = [`# synthetic example: this spring with E = ${Math.round(factor * 100)}% of ${design.material.E} MPa, ${hangerG} g cup`, '# added mass (g), pin-to-pin distance (mm)'];
  for (const g of [0, 10, 20, 50, 100, 150, 200]) {
    const dd = dAt(((g + hangerG) / 1000) * G);
    if (!Number.isFinite(dd)) break;
    const noise = g ? (((g * 7919) % 13) - 6) * 0.002 : 0; // ±0.012 mm caliper scatter
    lines.push(`${g}, ${((mode === 'compression' ? L0 - dd : L0 + dd) + noise).toFixed(2)}`);
  }
  return { text: lines.join('\n'), hangerG };
}
