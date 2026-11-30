// geometry.js — swing-arm (bogie) suspension kinematics.
//
// 2D side view in the plane of a spring. Origin = bogie hinge pin.
//   x : along the car, positive from the hinge toward the wheel (mm)
//   z : up (mm)
//   theta : bogie rotation about the hinge, positive = wheel moves UP relative to chassis (bump)
// theta = 0 is the pose modelled in CAD.

// Defaults measured from RC_Assembly.obj (front bogie; rear is an exact mirror).
export const DEFAULT_SUSPENSION = {
  A0: { x: 42.0, z: 10.0 },      // spring pin on bogie (CAD pose)
  C: { x: 70.0, z: 40.0 },       // spring pin on chassis
  W: { x: 82.0, z: 7.75 },       // steering kingpin / wheel centre (x is what matters)
  deckZ: 45.0,                   // underside of chassis deck
  bogieTopZ: 5.0,                // top face of bogie plate (moves with bogie)
  hingeZoneX: 7.5,               // hinge knuckles occupy x < this (in the spring plane)
  bumpPt: { x: 64.0, z: 20.0 },  // highest bogie feature (steering-motor mount top corner)
  bumpOverride: null,            // optional max bump wheel travel from CAD pose (mm)
  droopStop: null,               // optional max droop wheel travel from CAD pose (mm, positive number)
  clevisGap: 10.0,               // width of the clevis slot the spring sits in (mm)
  pinDia: 0.9,                   // pin = straightened paper clip wire (measure yours; standard ≈0.9, jumbo ≈1.2)
  pinYield: 450,                 // yield strength of paper-clip steel wire (MPa, typical drawn low-carbon steel)
  tabThick: 5.0,                 // thickness of each clevis tab (mm, from CAD)
  tabHole: 1.5,                  // pin hole in the printed tabs (mm, from CAD)
  flip: false,                   // spring bulges toward the wheel instead of toward the hinge
};

export function rot(p, th) {
  const c = Math.cos(th), s = Math.sin(th);
  return { x: p.x * c - p.z * s, z: p.x * s + p.z * c };
}

export function makeKinematics(S) {
  const A = (th) => rot(S.A0, th);
  const L = (th) => { const a = A(th); return Math.hypot(S.C.x - a.x, S.C.z - a.z); };
  const dL = (th) => {
    const a = A(th);
    const l = Math.hypot(S.C.x - a.x, S.C.z - a.z);
    const da = { x: -a.z, z: a.x };
    return -((S.C.x - a.x) * da.x + (S.C.z - a.z) * da.z) / l;
  };
  const W = (th) => rot(S.W, th);
  const zW = (th) => W(th).z - S.W.z;              // wheel travel relative to CAD pose (up +)
  const dzW = (th) => { const w = W(th); return w.x; }; // d(zW)/dθ
  const motionRatio = (th) => Math.abs(dL(th)) / Math.abs(dzW(th));

  // theta at which the bump point reaches the deck
  // Geometric bump limit: first contact of (a) the highest bogie feature or a bogie spring
  // tab with the deck, or (b) a chassis spring tab with the top of the bogie plate.
  const bumpContacts = () => {
    const out = [];
    const rise = (p, what) => {
      const t = solveMonotone((th) => rot(p, th).z - S.deckZ, 0, 1.5, 150);
      if (t != null) out.push({ theta: t, what });
    };
    rise(S.bumpPt, 'steering-motor mount reaches the deck');
    const tabTop = S.A0.z + (S.tabAbovePin ?? 5);
    rise({ x: S.A0.x - 5, z: tabTop }, 'bogie spring tab reaches the deck');
    rise({ x: S.A0.x + 5, z: tabTop }, 'bogie spring tab reaches the deck');
    for (const dx of [-5, 5]) {
      const q = { x: S.C.x + dx, z: S.C.z - (S.tabBelowPin ?? 5) };
      if (q.x < -5 || q.x > 87) continue;
      const t = solveMonotone((th) => rot(q, -th).z - S.bogieTopZ, 0, 1.5, 150);
      if (t != null) out.push({ theta: t, what: 'chassis spring tab hits the bogie plate' });
    }
    out.sort((a, b) => a.theta - b.theta);
    return out;
  };
  const contacts = bumpContacts();
  const thetaBumpGeom = () => (contacts.length ? contacts[0].theta : 1.5);
  const bumpWhat = () => (contacts.length ? contacts[0].what : 'none');
  const thetaForWheel = (dz) => solveMonotone((t) => zW(t) - dz, -1.2, 1.2);
  // Over-centre ("toggle") angle: the spring line passes through the hinge and the
  // pin distance stops shrinking. Beyond it the spring can no longer resist bump.
  const thToggle = solveMonotone((t) => dL(t), -0.2, 1.5) ?? 1.5;
  const thLow = Math.max(-1.2, thToggle - Math.PI + 0.05);
  const thetaForChord = (Lt) => solveMonotone((t) => L(t) - Lt, thLow, thToggle);

  const thetaBump = () => {
    let tb = Math.min(thetaBumpGeom(), thToggle - 0.02);
    if (S.bumpOverride != null && Number.isFinite(S.bumpOverride)) {
      const t2 = thetaForWheel(S.bumpOverride);
      if (t2 != null) tb = Math.min(tb, t2);
    }
    return tb;
  };
  const thetaDroopStop = () => (S.droopStop != null && Number.isFinite(S.droopStop) ? thetaForWheel(-Math.abs(S.droopStop)) : null);

  return { A, L, dL, W, zW, dzW, motionRatio, thetaBump, thetaBumpGeom, bumpWhat, contacts, thetaDroopStop, thetaForWheel, thetaForChord, thToggle, S };
}

// Bisection on [a,b] after a coarse scan (f must cross zero once in the range).
export function solveMonotone(f, a, b, n = 240) {
  let x0 = a, f0 = f(a);
  for (let i = 1; i <= n; i++) {
    const x1 = a + ((b - a) * i) / n;
    const f1 = f(x1);
    if (f0 === 0) return x0;
    if (Math.sign(f0) !== Math.sign(f1)) {
      let lo = x0, hi = x1, flo = f0;
      for (let k = 0; k < 60; k++) {
        const m = 0.5 * (lo + hi);
        const fm = f(m);
        if (Math.sign(fm) === Math.sign(flo)) { lo = m; flo = fm; } else hi = m;
      }
      return 0.5 * (lo + hi);
    }
    x0 = x1; f0 = f1;
  }
  return null;
}

// Map a spring from its chord frame (P1 at 0,0 -> P2 at Lc,0, bulge +y) into the
// assembly frame with P1 = chassis pin C and P2 = bogie pin A(theta).
export function springToAssembly(S, Apos, flip) {
  const C = S.C;
  const dx = Apos.x - C.x, dz = Apos.z - C.z;
  const L = Math.hypot(dx, dz);
  const ux = dx / L, uz = dz / L;
  // two normals; pick the one that points toward the hinge (origin)
  let nx = -uz, nz = ux;
  const mx = 0.5 * (C.x + Apos.x), mz = 0.5 * (C.z + Apos.z);
  if (nx * (0 - mx) + nz * (0 - mz) < 0) { nx = -nx; nz = -nz; }
  if (flip) { nx = -nx; nz = -nz; }
  return (p) => ({ x: C.x + ux * p.x + nx * p.y, z: C.z + uz * p.x + nz * p.y });
}
