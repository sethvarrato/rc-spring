// shapes.js — parametric compliant-spring shapes, fillet path builder and FE mesher.
//
// Every shape is generated in a local "chord frame":
//   P1 (chassis pin) at (0, 0), P2 (bogie pin) at (Lc, 0), main bulge toward +y.
// Units: mm.

export const SHAPES = {
  v: {
    label: 'V (single fold)',
    blurb: 'One bend between the pins. Your V1 spring is this shape. Simple, but all of the bending stress collects at the one bend.',
    params: [
      { key: 'Lc', label: 'Free pin-to-pin distance', unit: 'mm', min: 15, max: 90, step: 0.1, def: 47.2, fit: true },
      { key: 'd', label: 'Apex offset from the pin line', unit: 'mm', min: 3, max: 60, step: 0.5, def: 39.8 },
      { key: 'a', label: 'Apex position along chord (fraction)', unit: '', min: -0.3, max: 1.4, step: 0.01, def: 1.05 },
    ],
  },
  zigzag: {
    label: 'Zig-zag',
    blurb: 'A triangle wave of n folds. Spreads the bending over several bends, so each bend is less stressed for the same stiffness.',
    params: [
      { key: 'Lc', label: 'Free pin-to-pin distance', unit: 'mm', min: 15, max: 90, step: 0.1, def: 45, fit: true },
      { key: 'n', label: 'Folds', unit: '', min: 2, max: 9, step: 1, def: 3, int: true },
      { key: 'd', label: 'Fold amplitude', unit: 'mm', min: 3, max: 40, step: 0.5, def: 12 },
    ],
  },
  meander: {
    label: 'Meander / serpentine',
    blurb: 'Legs run across the pin line, joined by U-turns. Packs a lot of beam length into a small space, so it is usually the softest shape that can still carry the load.',
    params: [
      { key: 'Lc', label: 'Free pin-to-pin distance', unit: 'mm', min: 15, max: 90, step: 0.1, def: 44, fit: true },
      { key: 'n', label: 'Legs', unit: '', min: 2, max: 12, step: 1, def: 5, int: true },
      { key: 'd', label: 'Half leg length (amplitude)', unit: 'mm', min: 3, max: 30, step: 0.5, def: 9 },
    ],
  },
  arc: {
    label: 'C-arc / Ω loop',
    blurb: 'One smooth arc with no sharp bends. With a sagitta larger than half the chord it becomes an Ω loop.',
    params: [
      { key: 'Lc', label: 'Free pin-to-pin distance', unit: 'mm', min: 15, max: 90, step: 0.1, def: 46, fit: true },
      { key: 's', label: 'Sagitta (arc height above the pin line)', unit: 'mm', min: 2, max: 80, step: 0.5, def: 22 },
    ],
  },
  diamond: {
    label: 'Diamond (double V)',
    blurb: 'Two mirrored V\'s that share both pins. Twice the force for the same stress and much better resistance to twisting out of plane, but it takes up room on both sides of the pin line.',
    params: [
      { key: 'Lc', label: 'Free pin-to-pin distance', unit: 'mm', min: 15, max: 90, step: 0.1, def: 46, fit: true },
      { key: 'd', label: 'Apex offset (each side)', unit: 'mm', min: 3, max: 40, step: 0.5, def: 16 },
      { key: 'a', label: 'Apex position along chord (fraction)', unit: '', min: 0.1, max: 0.9, step: 0.01, def: 0.5 },
    ],
  },
  custom: {
    label: 'Custom points',
    blurb: 'Enter the centreline points from your CAD sketch: the first point is the chassis pin, the last is the bogie pin, and the points in between are the corners.',
    params: [],
  },
};

// V1 spring from Spring.pdf (inches converted to mm), sketch frame x right / y up.
// Its R.063 bend is the inner radius (1.6 mm) on a 0.079 in (2 mm) beam.
export const V1_POINTS = '0, 0\n60.5, -21\n25, -40';

export function defaultShapeParams(type) {
  const o = {};
  for (const p of SHAPES[type].params) o[p.key] = p.def;
  return o;
}

// ---------------------------------------------------------------------------------
// Vertex generation in the chord frame. Returns { branches: [[{x,y}...]], Lc }.

export function shapeVertices(spring) {
  const p = spring.params;
  switch (spring.type) {
    case 'v': {
      return { Lc: p.Lc, branches: [[{ x: 0, y: 0 }, { x: p.a * p.Lc, y: p.d }, { x: p.Lc, y: 0 }]] };
    }
    case 'zigzag': {
      const pts = [{ x: 0, y: 0 }];
      for (let i = 1; i <= p.n; i++) pts.push({ x: (p.Lc * i) / (p.n + 1), y: i % 2 ? p.d : -p.d });
      pts.push({ x: p.Lc, y: 0 });
      return { Lc: p.Lc, branches: [pts] };
    }
    case 'meander': {
      const n = Math.max(2, Math.round(p.n));
      const pts = [{ x: 0, y: 0 }];
      const xs = [];
      for (let i = 1; i <= n; i++) xs.push((p.Lc * i) / (n + 1));
      pts.push({ x: xs[0], y: 0 });
      let sgn = 1;
      for (let i = 0; i < n - 1; i++) {
        pts.push({ x: xs[i], y: sgn * p.d });
        pts.push({ x: xs[i + 1], y: sgn * p.d });
        sgn = -sgn;
      }
      pts.push({ x: xs[n - 1], y: 0 });
      pts.push({ x: p.Lc, y: 0 });
      return { Lc: p.Lc, branches: [pts] };
    }
    case 'arc': {
      return { Lc: p.Lc, arc: { s: p.s }, branches: [[{ x: 0, y: 0 }, { x: p.Lc, y: 0 }]] };
    }
    case 'diamond': {
      return {
        Lc: p.Lc,
        branches: [
          [{ x: 0, y: 0 }, { x: p.a * p.Lc, y: p.d }, { x: p.Lc, y: 0 }],
          [{ x: 0, y: 0 }, { x: p.a * p.Lc, y: -p.d }, { x: p.Lc, y: 0 }],
        ],
      };
    }
    case 'custom': {
      const raw = parsePoints(spring.customPoints || V1_POINTS);
      if (raw.length < 2) throw new Error('Custom shape needs at least 2 points');
      const a = raw[0], b = raw[raw.length - 1];
      const Lc = Math.hypot(b.x - a.x, b.y - a.y);
      const c = (b.x - a.x) / Lc, s = (b.y - a.y) / Lc;
      const pts = raw.map((q) => ({ x: c * (q.x - a.x) + s * (q.y - a.y), y: -s * (q.x - a.x) + c * (q.y - a.y) }));
      return { Lc, branches: [pts] };
    }
    default:
      throw new Error('unknown shape ' + spring.type);
  }
}

export function parsePoints(text) {
  return String(text)
    .split(/[\n;]+/)
    .map((l) => l.trim())
    .filter(Boolean)
    .map((l) => l.split(/[\s,]+/).map(Number))
    .filter((a) => a.length >= 2 && a.every(Number.isFinite))
    .map(([x, y]) => ({ x, y }));
}

// ---------------------------------------------------------------------------------
// Fillet path builder: polyline + corner radius -> line/arc primitives.

const sub = (a, b) => ({ x: a.x - b.x, y: a.y - b.y });
const add = (a, b) => ({ x: a.x + b.x, y: a.y + b.y });
const mul = (a, k) => ({ x: a.x * k, y: a.y * k });
const len = (a) => Math.hypot(a.x, a.y);
const norm = (a) => mul(a, 1 / len(a));

export function filletPath(pts, R) {
  const warnings = [];
  const n = pts.length;
  const segLen = [];
  for (let i = 0; i < n - 1; i++) segLen.push(len(sub(pts[i + 1], pts[i])));
  const t = new Array(n).fill(0);
  const turn = new Array(n).fill(0);
  for (let i = 1; i < n - 1; i++) {
    const d1 = norm(sub(pts[i], pts[i - 1]));
    const d2 = norm(sub(pts[i + 1], pts[i]));
    const tr = Math.atan2(d1.x * d2.y - d1.y * d2.x, d1.x * d2.x + d1.y * d2.y);
    turn[i] = tr;
    if (Math.abs(tr) > 1e-6 && R > 0) t[i] = R * Math.tan(Math.abs(tr) / 2);
  }
  // shrink fillets that do not fit on their segments
  for (let i = 0; i < n - 1; i++) {
    const need = t[i] + t[i + 1];
    if (need > segLen[i] && need > 0) {
      const k = segLen[i] / need; // fillets meet exactly: no sliver of straight beam left
      t[i] *= k; t[i + 1] *= k;
    }
  }
  const prims = [];
  let cur = pts[0];
  for (let i = 1; i < n - 1; i++) {
    const d1 = norm(sub(pts[i], pts[i - 1]));
    const d2 = norm(sub(pts[i + 1], pts[i]));
    if (t[i] <= 1e-9) {
      prims.push({ type: 'line', p0: cur, p1: pts[i] });
      cur = pts[i];
      if (Math.abs(turn[i]) > 1e-6) warnings.push('Sharp corner at point ' + (i + 1) + ': this concentrates stress.');
      continue;
    }
    const r = t[i] / Math.tan(Math.abs(turn[i]) / 2);
    if (r < R * 0.995) warnings.push(`Fillet at point ${i + 1} reduced to R${r.toFixed(2)} so it fits`);
    const T1 = sub(pts[i], mul(d1, t[i]));
    const T2 = add(pts[i], mul(d2, t[i]));
    const sgn = Math.sign(turn[i]);
    const nl = { x: -d1.y, y: d1.x };
    const c = add(T1, mul(nl, r * sgn));
    if (len(sub(T1, cur)) > 1e-3) prims.push({ type: 'line', p0: cur, p1: T1 });
    prims.push({ type: 'arc', c, r, a0: Math.atan2(T1.y - c.y, T1.x - c.x), sweep: turn[i], p0: T1, p1: T2 });
    cur = T2;
  }
  if (len(sub(pts[n - 1], cur)) > 1e-3) prims.push({ type: 'line', p0: cur, p1: pts[n - 1] });
  return { prims, warnings };
}

function arcPrims(Lc, s) {
  // circular arc from (0,0) to (Lc,0) with apex (Lc/2, s); s>0 bulges +y (clockwise travel)
  const r = (s * s + (Lc / 2) ** 2) / (2 * s);
  const c = { x: Lc / 2, y: s - r };
  const a0 = Math.atan2(0 - c.y, 0 - c.x);
  const a1 = Math.atan2(0 - c.y, Lc - c.x);
  let sweep = a1 - a0;
  // travel clockwise (negative) passing over the apex
  while (sweep >= 0) sweep -= 2 * Math.PI;
  return [{ type: 'arc', c, r, a0, sweep, p0: { x: 0, y: 0 }, p1: { x: Lc, y: 0 } }];
}

export function centreRadius(spring) {
  const R = Math.max(0, spring.R ?? 0);
  return spring.Rref === 'center' ? R : R + spring.h / 2;
}

export function primLength(p) {
  return p.type === 'line' ? len(sub(p.p1, p.p0)) : Math.abs(p.sweep) * p.r;
}

export function primPoint(p, f) {
  if (p.type === 'line') return add(p.p0, mul(sub(p.p1, p.p0), f));
  const a = p.a0 + p.sweep * f;
  return { x: p.c.x + p.r * Math.cos(a), y: p.c.y + p.r * Math.sin(a) };
}

// ---------------------------------------------------------------------------------
// Build the full spring: primitives per branch, FE mesh, outline, mass.

export function buildSpring(spring, { maxElem = 1.5 } = {}) {
  const sv = shapeVertices(spring);
  // Bend radius: by default the INNER (concave) edge radius, as filleted in CAD.
  // The beam is modelled on its centreline, so convert: R_centre = R_inner + h/2.
  const R = centreRadius(spring);
  const warnings = [];
  const branches = sv.branches.map((pts) => {
    if (sv.arc) return { prims: arcPrims(sv.Lc, sv.arc.s) };
    const fp = filletPath(pts, R);
    warnings.push(...fp.warnings);
    return { prims: fp.prims };
  });

  // max perpendicular distance from chord (for taper)
  let dMax = 1e-9;
  for (const b of branches) for (const p of b.prims) for (let k = 0; k <= 16; k++) dMax = Math.max(dMax, Math.abs(primPoint(p, k / 16).y));

  const hMax = spring.h;
  const hMin = Math.min(spring.hMin ?? 1.2, hMax);
  const thick = (y) => (spring.taper ? Math.max(hMin, hMax * Math.sqrt(Math.abs(y) / dMax)) : hMax);

  // mesh
  const nodes = [{ x: 0, y: 0 }];
  const pinA = 0;
  let pinB = -1;
  const elems = [];
  branches.forEach((b, bi) => {
    let prev = pinA;
    let s = 0;
    const nPrims = b.prims.length;
    b.prims.forEach((p, pi) => {
      const L = primLength(p);
      let ne = Math.max(1, Math.ceil(L / maxElem));
      if (p.type === 'arc') ne = Math.max(ne, Math.ceil(Math.abs(p.sweep) / (Math.PI / 18)), 3);
      for (let k = 1; k <= ne; k++) {
        const isLast = pi === nPrims - 1 && k === ne;
        let id;
        if (isLast && pinB >= 0) id = pinB;
        else {
          nodes.push(primPoint(p, k / ne));
          id = nodes.length - 1;
          if (isLast) pinB = id;
        }
        const pm = primPoint(p, (k - 0.5) / ne);
        const eh = thick(pm.y);
        elems.push({
          n1: prev, n2: id, h: eh, w: spring.w,
          R: p.type === 'arc' ? p.r : Infinity,
          side: p.type === 'arc' ? Math.sign(p.sweep) : 0,
          branch: bi, s: s + (L * (k - 0.5)) / ne, prim: pi,
        });
        prev = id;
      }
      s += L;
    });
  });
  if (pinB >= 0) nodes[pinB] = { x: sv.Lc, y: 0 };

  // geometry warnings
  for (const b of branches) for (const p of b.prims) {
    if (p.type === 'arc') {
      const hh = thick(primPoint(p, 0.5).y);
      const ri = p.r - hh / 2;
      if (ri < 0.05) warnings.push(`A bend has an inner radius of ${ri.toFixed(2)} mm, which is a sharp notch. Increase the bend radius.`);
      else if (ri < hh / 2) warnings.push(`A bend's inner radius R${ri.toFixed(2)} is less than half the thickness (${hh.toFixed(2)} mm), so the inside of the bend has a high stress concentration (Winkler curved-beam theory). Aim for inner R ≥ h.`);
    }
  }

  const volBeam = elems.reduce((acc, e) => acc + e.w * e.h * Math.hypot(nodes[e.n2].x - nodes[e.n1].x, nodes[e.n2].y - nodes[e.n1].y), 0);
  const eyeVol = 2 * (Math.PI / 4) * (spring.eyeOD ** 2 - spring.hole ** 2) * spring.w;
  const pathLen = branches.reduce((a, b) => a + b.prims.reduce((q, p) => q + primLength(p), 0), 0);

  return {
    Lc: sv.Lc, branches, mesh: { nodes, elems, pinA, pinB }, warnings: [...new Set(warnings)],
    dMax, volume: volBeam + eyeVol, pathLen, thick,
  };
}

// Offset outline (closed polygons, one per branch) in the chord frame from a node path.
// pts: centreline points along a branch; hs: thickness at each point.
export function branchOutline(pts, hs) {
  const L = [], Rr = [];
  for (let i = 0; i < pts.length; i++) {
    const a = pts[Math.max(0, i - 1)], b = pts[Math.min(pts.length - 1, i + 1)];
    const t = norm(sub(b, a));
    const nl = { x: -t.y, y: t.x };
    L.push(add(pts[i], mul(nl, hs[i] / 2)));
    Rr.push(sub(pts[i], mul(nl, hs[i] / 2)));
  }
  return [...L, ...Rr.reverse()];
}

// Ordered centreline node chains per branch (from the FE mesh), with node thickness.
export function branchChains(built, positions) {
  const P = positions || built.mesh.nodes;
  const chains = [];
  const byBranch = new Map();
  for (const e of built.mesh.elems) {
    if (!byBranch.has(e.branch)) byBranch.set(e.branch, []);
    byBranch.get(e.branch).push(e);
  }
  for (const [, els] of byBranch) {
    const pts = [P[els[0].n1]];
    const hs = [els[0].h];
    els.forEach((e, i) => {
      pts.push(P[e.n2]);
      hs.push(i + 1 < els.length ? 0.5 * (e.h + els[i + 1].h) : e.h);
    });
    hs[0] = els[0].h;
    chains.push({ pts, hs });
  }
  return chains;
}
