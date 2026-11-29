// Validation tests: node tests/run.mjs
import { SpringModel, curvedBeamFactors, _internals } from '../src/js/fem.js';
import { buildSpring, defaultShapeParams } from '../src/js/shapes.js';

let fails = 0;
function check(name, got, want, tol) {
  const ok = Math.abs(got - want) <= tol * Math.max(1, Math.abs(want));
  console.log(`${ok ? 'PASS' : 'FAIL'}  ${name}: got ${got.toPrecision(5)}, want ${want.toPrecision(5)}`);
  if (!ok) fails++;
}

const E = 3000;
const base = { h: 2, w: 10, R: 0, taper: false, eyeOD: 4.5, hole: 1.7 };

// 1. Sharp symmetric V vs Castigliano: k = 3EI / (d^2 (L1+L2))
{
  const sp = { ...base, type: 'v', params: { Lc: 40, d: 20, a: 0.5 } };
  const b = buildSpring(sp, { maxElem: 0.5 });
  const m = new SpringModel(b.mesh, E);
  const lin = m.linear();
  const EI = (E * 10 * 8) / 12;
  const Ltot = 2 * Math.hypot(20, 20);
  const kHand = (3 * EI) / (400 * Ltot);
  check('V linear stiffness vs Castigliano', lin.k, kHand, 0.01);
  // stress per N at apex: 6 F d / (w h^2) = 3 MPa/N, outer fibre tension
  check('V apex tensile stress per N', lin.sMaxT, 3.0, 0.03);
  check('V apex compressive stress per N', lin.sMaxC, -3.0, 0.03);
  // large-deflection path: small delta reproduces linear stiffness
  const path = m.path([0.01, 0.02]);
  check('nonlinear small-delta stiffness', path[1].F / 0.02, lin.k, 0.01);
  const big = m.path(Array.from({ length: 20 }, (_, i) => (i + 1) * 0.75));
  console.log('      V path to 15 mm:', big.map((p) => (p.failed ? 'X' : p.F.toFixed(2))).join(' '));
  if (big.some((p) => p.failed)) { console.log('FAIL  path failed'); fails++; }
}

// 2. Element tangent vs finite difference
{
  const { corotElement } = _internals;
  const u = [0.1, -0.05, 0.2, 0.3, 0.15, -0.1];
  const r = corotElement(0, 0, 5, 1, u, 3000 * 20, 20000, Math.hypot(5, 1), Math.atan2(1, 5), true);
  let maxErr = 0, maxK = 0;
  for (let j = 0; j < 6; j++) {
    const up = u.slice(); up[j] += 1e-6;
    const um = u.slice(); um[j] -= 1e-6;
    const fp = corotElement(0, 0, 5, 1, up, 3000 * 20, 20000, Math.hypot(5, 1), Math.atan2(1, 5), false).f;
    const fm = corotElement(0, 0, 5, 1, um, 3000 * 20, 20000, Math.hypot(5, 1), Math.atan2(1, 5), false).f;
    for (let i = 0; i < 6; i++) {
      const fd = (fp[i] - fm[i]) / 2e-6;
      maxErr = Math.max(maxErr, Math.abs(fd - r.K[i * 6 + j]));
      maxK = Math.max(maxK, Math.abs(r.K[i * 6 + j]));
    }
  }
  check('co-rotational tangent vs finite difference (rel err)', maxErr / maxK, 0, 1e-5);
}

// 3. Semicircular arc (s = Lc/2) vs closed form: compliance = pi R^3/(2EI) for diametral load
{
  const Rr = 20;
  const sp = { ...base, type: 'arc', params: { Lc: 2 * Rr, s: Rr } };
  const b = buildSpring(sp, { maxElem: 0.5 });
  const m = new SpringModel(b.mesh, E);
  const lin = m.linear();
  const EI = (E * 10 * 8) / 12;
  check('semicircle compliance pi R^3 / (2EI)', lin.compliance, (Math.PI * Rr ** 3) / (2 * EI), 0.01);
}

// 4. Curved beam factor: R/c = 2 (R = h) -> Ki ≈ 1.52 (Shigley table, rectangular)
{
  const f = curvedBeamFactors(2, 2);
  check('Winkler Ki at R/c=2', f.ki, 1.52, 0.02);
}

// 5. Diamond: both branches meet in a solid eye (rigid joint), so by symmetry the pin
//    rotation is zero and each half acts as a V with CLAMPED ends.
//    Castigliano for a clamped-clamped symmetric sharp V (arm length l, apex d, chord load):
//    the redundant end moment M0 = F d / 2 ... compliance = 2 * l d^2 / (12 EI) per half-V
//    -> diamond k = 2 * 12 EI / (2 l d^2) = 12 EI / (l d^2)
{
  const d = buildSpring({ ...base, R: 0, type: 'diamond', params: { Lc: 40, d: 15, a: 0.5 } }, { maxElem: 0.5 });
  const kd = new SpringModel(d.mesh, E).linear().k;
  const EI = (E * 10 * 8) / 12;
  const l = Math.hypot(20, 15);
  check('diamond (rigid eyes) vs clamped-V Castigliano', kd, (12 * EI) / (l * 225), 0.02);
}

// 6. Every shape builds and solves
for (const t of ['v', 'zigzag', 'meander', 'arc', 'diamond', 'custom']) {
  const sp = { ...base, R: 1.6, type: t, params: defaultShapeParams(t) };
  const b = buildSpring(sp);
  const m = new SpringModel(b.mesh, E);
  const lin = m.linear();
  const p = m.path([1, 2, 3, 4, 5]);
  const ok = Number.isFinite(lin.k) && lin.k > 0 && !p.some((q) => q.failed);
  console.log(`${ok ? 'PASS' : 'FAIL'}  shape ${t}: k=${lin.k.toFixed(3)} N/mm, elems=${b.mesh.elems.length}, F(5mm)=${p.at(-1).F?.toFixed(2)} N ${b.warnings.join('; ')}`);
  if (!ok) fails++;
}

console.log(fails ? `\n${fails} FAILED` : '\nall passed');
process.exit(fails ? 1 : 0);
