// solid.js — watertight solid of the spring for STL export and the 3D view.
//
// The flat profile is triangulated as
//   * one "ribbon" per branch between its left and right offset curves, trimmed where
//     each offset curve leaves the eye circle, and
//   * one ring per eye between the hole circle and an outer loop made of the eye circle
//     plus the end edges of the ribbons that meet it.
// The ribbons and rings share the exact same vertices along those end edges, so the
// profile is a single manifold sheet. It is then extruded to the spring width.
// No polygon booleans are needed. Units: mm.
import { branchChains } from './shapes.js';

const TAU = 2 * Math.PI;

function offsets(pts, hs) {
  const L = [], R = [];
  for (let i = 0; i < pts.length; i++) {
    const a = pts[Math.max(0, i - 1)], b = pts[Math.min(pts.length - 1, i + 1)];
    const tx = b.x - a.x, ty = b.y - a.y;
    const n = Math.hypot(tx, ty) || 1;
    const nx = -ty / n, ny = tx / n;
    L.push({ x: pts[i].x + (nx * hs[i]) / 2, y: pts[i].y + (ny * hs[i]) / 2 });
    R.push({ x: pts[i].x - (nx * hs[i]) / 2, y: pts[i].y - (ny * hs[i]) / 2 });
  }
  return { L, R };
}

// First point where polyline P (walked forward) leaves the circle (c, r). Returns {pt, i}
// meaning the trimmed polyline is [pt, P[i], P[i+1], ...].
function exitCircle(P, c, r) {
  const d = (p) => Math.hypot(p.x - c.x, p.y - c.y);
  for (let i = 0; i < P.length - 1; i++) {
    const a = P[i], b = P[i + 1];
    if (d(a) < r && d(b) >= r) {
      // solve |a + t(b-a) - c| = r
      const ex = b.x - a.x, ey = b.y - a.y, fx = a.x - c.x, fy = a.y - c.y;
      const A = ex * ex + ey * ey, B = 2 * (fx * ex + fy * ey), C = fx * fx + fy * fy - r * r;
      const t = (-B + Math.sqrt(Math.max(0, B * B - 4 * A * C))) / (2 * A);
      const pt = { x: a.x + t * ex, y: a.y + t * ey };
      // skip the next original vertex if it is (almost) on the circle
      const j = d(b) - r < 1e-6 ? i + 2 : i + 1;
      return { pt, i: j };
    }
  }
  return null;
}

class MeshBuilder {
  constructor() { this.v = []; this.t = []; }
  add(p) { this.v.push({ x: p.x, y: p.y }); return this.v.length - 1; }
  tri(a, b, c) {
    // keep counter-clockwise orientation, skip degenerate triangles
    const A = this.v[a], B = this.v[b], C = this.v[c];
    const cr = (B.x - A.x) * (C.y - A.y) - (B.y - A.y) * (C.x - A.x);
    if (Math.abs(cr) < 1e-12) return;
    this.t.push(cr > 0 ? [a, b, c] : [a, c, b]);
  }
}

// Ribbon triangulation between two polylines given as vertex-index arrays.
function ribbon(mb, Li, Ri) {
  let i = 0, j = 0;
  const P = (k) => mb.v[k];
  const dist = (a, b) => Math.hypot(P(a).x - P(b).x, P(a).y - P(b).y);
  while (i < Li.length - 1 || j < Ri.length - 1) {
    const advL = j >= Ri.length - 1 || (i < Li.length - 1 && dist(Li[i + 1], Ri[j]) <= dist(Li[i], Ri[j + 1]));
    if (advL) { mb.tri(Li[i], Ri[j], Li[i + 1]); i++; } else { mb.tri(Li[i], Ri[j], Ri[j + 1]); j++; }
  }
}

// Ring between an outer loop and an inner loop, both closed and sorted CCW about c.
function ringZip(mb, O, I, c) {
  const ang = (k) => Math.atan2(mb.v[k].y - c.y, mb.v[k].x - c.x);
  // unwrap both loops to monotonically increasing angles starting near the same angle
  const unwrap = (loop) => {
    const a = loop.map(ang);
    for (let k = 1; k < a.length; k++) while (a[k] < a[k - 1]) a[k] += TAU;
    return a;
  };
  const aO = unwrap(O);
  // rotate I so it starts just after O[0]
  let start = 0, best = Infinity;
  I.forEach((k, idx) => {
    let d = ang(k) - aO[0];
    while (d < 0) d += TAU;
    if (d < best) { best = d; start = idx; }
  });
  const Ir = I.slice(start).concat(I.slice(0, start));
  const aI = unwrap(Ir);
  if (aI[0] < aO[0]) for (let k = 0; k < aI.length; k++) aI[k] += TAU;
  const nO = O.length, nI = Ir.length;
  let i = 0, j = 0;
  const angO = (k) => aO[k % nO] + (k >= nO ? TAU : 0);
  const angI = (k) => aI[k % nI] + (k >= nI ? TAU : 0);
  while (i < nO || j < nI) {
    const advO = j >= nI || (i < nO && angO(i + 1) <= angI(j + 1));
    if (advO) { mb.tri(O[i % nO], O[(i + 1) % nO], Ir[j % nI]); i++; } else { mb.tri(Ir[j % nI], O[i % nO], Ir[(j + 1) % nI]); j++; }
  }
}

// Build the 2D profile mesh. positions: optional deformed node positions (chord frame).
export function profileMesh(spring, built, positions) {
  const chains = branchChains(built, positions);
  const P1 = chains[0].pts[0], P2 = chains[0].pts[chains[0].pts.length - 1];
  const re = spring.eyeOD / 2, rh = spring.hole / 2;
  const mb = new MeshBuilder();
  const ends = [[], []]; // per eye: list of {u: idx (CCW-first), v: idx}
  for (const ch of chains) {
    const { L, R } = offsets(ch.pts, ch.hs);
    const sL = exitCircle(L, P1, re), sR = exitCircle(R, P1, re);
    const eL = exitCircle([...L].reverse(), P2, re), eR = exitCircle([...R].reverse(), P2, re);
    if (!sL || !sR || !eL || !eR) throw new Error('The beam does not leave the eye circle. Make the eye smaller or the spring longer.');
    const nL = L.length, nR = R.length;
    const Lmid = L.slice(sL.i, nL - eL.i), Rmid = R.slice(sR.i, nR - eR.i);
    const Li = [mb.add(sL.pt), ...Lmid.map((p) => mb.add(p)), mb.add(eL.pt)];
    const Ri = [mb.add(sR.pt), ...Rmid.map((p) => mb.add(p)), mb.add(eR.pt)];
    ribbon(mb, Li, Ri);
    // start eye: CCW order is right then left; end eye: left then right
    ends[0].push({ u: Ri[0], v: Li[0] });
    ends[1].push({ u: Li[Li.length - 1], v: Ri[Ri.length - 1] });
  }
  const minChord = (c) => Math.sqrt(Math.max(0, re * re - (Math.max(...chains.map((q) => Math.max(...q.hs))) / 2) ** 2));
  [P1, P2].forEach((c, e) => {
    if (rh >= minChord(c) - 0.05) throw new Error('The eye hole is too big for the eye: there is no material around it where the beam joins.');
    const ang = (k) => Math.atan2(mb.v[k].y - c.y, mb.v[k].x - c.x);
    const gaps = ends[e].map((g) => ({ ...g, a: ang(g.u) })).sort((x, y) => x.a - y.a);
    const outer = [];
    const nArc = 48;
    for (let k = 0; k < gaps.length; k++) {
      const g = gaps[k], nx = gaps[(k + 1) % gaps.length];
      outer.push(g.u, g.v);
      let a0 = ang(g.v), a1 = ang(nx.u);
      while (a1 <= a0) a1 += TAU;
      const steps = Math.max(1, Math.ceil(((a1 - a0) / TAU) * nArc));
      for (let s = 1; s < steps; s++) {
        const a = a0 + ((a1 - a0) * s) / steps;
        outer.push(mb.add({ x: c.x + re * Math.cos(a), y: c.y + re * Math.sin(a) }));
      }
    }
    const nh = 24;
    const inner = [];
    for (let s = 0; s < nh; s++) inner.push(mb.add({ x: c.x + rh * Math.cos((TAU * s) / nh), y: c.y + rh * Math.sin((TAU * s) / nh) }));
    ringZip(mb, outer, inner, c);
  });
  return { verts: mb.v, tris: mb.t };
}

// Extrude a 2D profile mesh to thickness w (z from z0 to z0 + w). Returns indexed 3D mesh.
// map: optional (p) => {x, y, z} placing the profile point (x, y) at height z in 3D.
export function extrude(profile, w, map = (p, z) => ({ x: p.x, y: p.y, z })) {
  const n = profile.verts.length;
  const pos = [];
  for (const p of profile.verts) pos.push(map(p, 0));
  for (const p of profile.verts) pos.push(map(p, w));
  const tris = [];
  for (const [a, b, c] of profile.tris) {
    tris.push([n + a, n + b, n + c]); // top
    tris.push([a, c, b]); // bottom
  }
  // boundary edges: directed edges with no opposite partner
  const key = (a, b) => a * 1e6 + b;
  const dir = new Set();
  for (const [a, b, c] of profile.tris) for (const [p, q] of [[a, b], [b, c], [c, a]]) dir.add(key(p, q));
  for (const [a, b, c] of profile.tris) {
    for (const [p, q] of [[a, b], [b, c], [c, a]]) {
      if (!dir.has(key(q, p))) {
        tris.push([p, q, n + q]);
        tris.push([p, n + q, n + p]);
      }
    }
  }
  return { pos, tris };
}

export function meshStats(mesh) {
  const cnt = new Map();
  for (const [a, b, c] of mesh.tris) for (const [p, q] of [[a, b], [b, c], [c, a]]) {
    const k = p < q ? `${p},${q}` : `${q},${p}`;
    cnt.set(k, (cnt.get(k) || 0) + 1);
  }
  let open = 0;
  for (const v of cnt.values()) if (v !== 2) open++;
  let vol = 0;
  for (const [a, b, c] of mesh.tris) {
    const A = mesh.pos[a], B = mesh.pos[b], C = mesh.pos[c];
    vol += (A.x * (B.y * C.z - B.z * C.y) - A.y * (B.x * C.z - B.z * C.x) + A.z * (B.x * C.y - B.y * C.x)) / 6;
  }
  return { nonManifoldEdges: open, volume: vol, triangles: mesh.tris.length };
}

export function profileArea(profile) {
  let a = 0;
  for (const [i, j, k] of profile.tris) {
    const A = profile.verts[i], B = profile.verts[j], C = profile.verts[k];
    a += ((B.x - A.x) * (C.y - A.y) - (B.y - A.y) * (C.x - A.x)) / 2;
  }
  return a;
}

export function springSolid(spring, built, positions) {
  return extrude(profileMesh(spring, built, positions), spring.w);
}

export function toBinarySTL(mesh, name = 'spring') {
  const n = mesh.tris.length;
  const buf = new ArrayBuffer(84 + 50 * n);
  const dv = new DataView(buf);
  const head = `${name} - mm`.slice(0, 79);
  for (let i = 0; i < head.length; i++) dv.setUint8(i, head.charCodeAt(i) & 0x7f);
  dv.setUint32(80, n, true);
  let o = 84;
  for (const [a, b, c] of mesh.tris) {
    const A = mesh.pos[a], B = mesh.pos[b], C = mesh.pos[c];
    const ux = B.x - A.x, uy = B.y - A.y, uz = B.z - A.z, vx = C.x - A.x, vy = C.y - A.y, vz = C.z - A.z;
    let nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
    const l = Math.hypot(nx, ny, nz) || 1;
    nx /= l; ny /= l; nz /= l;
    for (const v of [nx, ny, nz, A.x, A.y, A.z, B.x, B.y, B.z, C.x, C.y, C.z]) { dv.setFloat32(o, v, true); o += 4; }
    dv.setUint16(o, 0, true); o += 2;
  }
  return buf;
}
