// fem.js — 2D co-rotational Euler–Bernoulli beam solver for compliant springs.
//
// Units: mm, N, MPa (N/mm^2).
//
// A mesh is { nodes: [{x, y}], elems: [{n1, n2, h, w, R, side}], pinA, pinB }
//   h    – in-plane beam thickness (mm)
//   w    – out-of-plane width (mm)
//   R    – centreline radius of curvature (mm) or Infinity for straight runs
//   side – +1 if the centre of curvature lies to the LEFT of the n1->n2 direction, -1 if right
//
// The spring is analysed as a two-force member: pinned at pinA, and at pinB a
// pin that is free to rotate but is pushed along the chord (pinA -> pinB).
// Compression of the chord is positive.

const DOF = 3;

function wrapAngle(a) {
  while (a > Math.PI) a -= 2 * Math.PI;
  while (a <= -Math.PI) a += 2 * Math.PI;
  return a;
}

// ---------- banded linear algebra -------------------------------------------------

class BandMatrix {
  constructor(n, hb) {
    this.n = n;
    this.hb = hb; // half bandwidth
    this.w = 2 * hb + 1;
    this.a = new Float64Array(n * this.w);
  }
  idx(i, j) { return i * this.w + (j - i + this.hb); }
  add(i, j, v) {
    const d = j - i;
    if (d > this.hb || d < -this.hb) throw new Error('band overflow');
    this.a[this.idx(i, j)] += v;
  }
  get(i, j) {
    const d = j - i;
    if (d > this.hb || d < -this.hb) return 0;
    return this.a[this.idx(i, j)];
  }
  set(i, j, v) { this.a[this.idx(i, j)] = v; }
}

// In-place banded Gaussian elimination without pivoting (K is symmetric and,
// after boundary conditions, non-singular along a displacement-controlled path).
function bandSolve(K, b) {
  const n = K.n, hb = K.hb, w = K.w, a = K.a;
  const x = Float64Array.from(b);
  for (let k = 0; k < n; k++) {
    const piv = a[k * w + hb];
    if (Math.abs(piv) < 1e-300) throw new Error('singular stiffness matrix');
    const iMax = Math.min(n - 1, k + hb);
    for (let i = k + 1; i <= iMax; i++) {
      const ik = i * w + (k - i + hb);
      const f = a[ik] / piv;
      if (f === 0) continue;
      const jMax = Math.min(n - 1, k + hb);
      for (let j = k; j <= jMax; j++) {
        a[i * w + (j - i + hb)] -= f * a[k * w + (j - k + hb)];
      }
      x[i] -= f * x[k];
    }
  }
  for (let i = n - 1; i >= 0; i--) {
    let s = x[i];
    const jMax = Math.min(n - 1, i + hb);
    for (let j = i + 1; j <= jMax; j++) s -= a[i * w + (j - i + hb)] * x[j];
    x[i] = s / a[i * w + hb];
  }
  return x;
}

// Reverse Cuthill–McKee ordering of nodes to keep the band narrow (matters for
// closed-loop shapes such as the diamond).
function rcmOrder(nNodes, elems, start) {
  const adj = Array.from({ length: nNodes }, () => []);
  for (const e of elems) { adj[e.n1].push(e.n2); adj[e.n2].push(e.n1); }
  const order = [];
  const seen = new Uint8Array(nNodes);
  const queue = [start];
  seen[start] = 1;
  while (order.length < nNodes) {
    if (queue.length === 0) {
      const k = seen.indexOf(0);
      queue.push(k); seen[k] = 1;
    }
    const v = queue.shift();
    order.push(v);
    const nb = adj[v].filter((q) => !seen[q]).sort((p, q) => adj[p].length - adj[q].length);
    for (const q of nb) { seen[q] = 1; queue.push(q); }
  }
  order.reverse();
  const perm = new Int32Array(nNodes);
  order.forEach((node, i) => { perm[node] = i; });
  return perm;
}

// ---------- element ---------------------------------------------------------------

// Returns {f: Float64Array(6), K: Float64Array(36) | null, N, M1, M2, Ln}
function corotElement(X1, Y1, X2, Y2, u, EA, EI, L0, beta0, wantK) {
  const dx = X2 + u[3] - X1 - u[0];
  const dy = Y2 + u[4] - Y1 - u[1];
  const Ln = Math.hypot(dx, dy);
  const c = dx / Ln, s = dy / Ln;
  const alpha = wrapAngle(Math.atan2(dy, dx) - beta0);
  const t1 = wrapAngle(u[2] - alpha);
  const t2 = wrapAngle(u[5] - alpha);
  const ul = (Ln * Ln - L0 * L0) / (Ln + L0);
  const N = (EA * ul) / L0;
  const M1 = (EI / L0) * (4 * t1 + 2 * t2);
  const M2 = (EI / L0) * (2 * t1 + 4 * t2);
  const r = [-c, -s, 0, c, s, 0];
  const z = [s, -c, 0, -s, c, 0];
  const B1 = r;
  const B2 = [-s / Ln, c / Ln, 1, s / Ln, -c / Ln, 0];
  const B3 = [-s / Ln, c / Ln, 0, s / Ln, -c / Ln, 1];
  const f = new Float64Array(6);
  for (let i = 0; i < 6; i++) f[i] = B1[i] * N + B2[i] * M1 + B3[i] * M2;
  let K = null;
  if (wantK) {
    K = new Float64Array(36);
    const k11 = EA / L0, k22 = (4 * EI) / L0, k23 = (2 * EI) / L0;
    const gN = N / Ln, gM = (M1 + M2) / (Ln * Ln);
    for (let i = 0; i < 6; i++) {
      for (let j = 0; j < 6; j++) {
        K[i * 6 + j] =
          k11 * B1[i] * B1[j] +
          k22 * (B2[i] * B2[j] + B3[i] * B3[j]) +
          k23 * (B2[i] * B3[j] + B3[i] * B2[j]) +
          gN * z[i] * z[j] +
          gM * (r[i] * z[j] + z[i] * r[j]);
      }
    }
  }
  return { f, K, N, M1, M2, Ln };
}

// ---------- model -----------------------------------------------------------------

export class SpringModel {
  constructor(mesh, E) {
    this.mesh = mesh;
    this.E = E;
    const nN = mesh.nodes.length;
    this.nN = nN;
    this.n = nN * DOF;
    // Rotate so chord pinA -> pinB lies on +x with pinA at origin.
    const pa = mesh.nodes[mesh.pinA], pb = mesh.nodes[mesh.pinB];
    this.chord0 = Math.hypot(pb.x - pa.x, pb.y - pa.y);
    const ca = (pb.x - pa.x) / this.chord0, sa = (pb.y - pa.y) / this.chord0;
    this.X = new Float64Array(nN);
    this.Y = new Float64Array(nN);
    mesh.nodes.forEach((p, i) => {
      const dx = p.x - pa.x, dy = p.y - pa.y;
      this.X[i] = ca * dx + sa * dy;
      this.Y[i] = -sa * dx + ca * dy;
    });
    this.perm = rcmOrder(nN, mesh.elems, mesh.pinA);
    let hb = 0;
    this.el = mesh.elems.map((e) => {
      const L0 = Math.hypot(this.X[e.n2] - this.X[e.n1], this.Y[e.n2] - this.Y[e.n1]);
      const beta0 = Math.atan2(this.Y[e.n2] - this.Y[e.n1], this.X[e.n2] - this.X[e.n1]);
      const A = e.w * e.h;
      const I = (e.w * e.h ** 3) / 12;
      const p1 = this.perm[e.n1], p2 = this.perm[e.n2];
      hb = Math.max(hb, Math.abs(p1 - p2) * DOF + DOF - 1);
      const dofs = [p1 * 3, p1 * 3 + 1, p1 * 3 + 2, p2 * 3, p2 * 3 + 1, p2 * 3 + 2];
      return { ...e, L0, beta0, A, I, EA: E * A, EI: E * I, dofs };
    });
    this.hb = Math.max(hb, DOF - 1);
    // Constrained dofs (in permuted numbering)
    const ia = this.perm[mesh.pinA] * 3, ib = this.perm[mesh.pinB] * 3;
    this.dofAx = ia; this.dofAy = ia + 1; this.dofBx = ib; this.dofBy = ib + 1;
  }

  nodeDisp(u, node) {
    const p = this.perm[node] * 3;
    return [u[p], u[p + 1], u[p + 2]];
  }

  assemble(u, wantK = true) {
    const K = wantK ? new BandMatrix(this.n, this.hb) : null;
    const F = new Float64Array(this.n);
    const res = [];
    const ue = new Float64Array(6);
    for (const e of this.el) {
      for (let i = 0; i < 6; i++) ue[i] = u[e.dofs[i]];
      const r = corotElement(this.X[e.n1], this.Y[e.n1], this.X[e.n2], this.Y[e.n2], ue, e.EA, e.EI, e.L0, e.beta0, wantK);
      for (let i = 0; i < 6; i++) {
        F[e.dofs[i]] += r.f[i];
        if (wantK) for (let j = 0; j < 6; j++) K.add(e.dofs[i], e.dofs[j], r.K[i * 6 + j]);
      }
      res.push(r);
    }
    return { K, F, res };
  }

  // Solve K du = rhs with prescribed increments on constrained dofs.
  solveConstrained(K, rhs, presc) {
    const b = Float64Array.from(rhs);
    for (const [d, val] of presc) {
      if (val !== 0) {
        for (let i = Math.max(0, d - K.hb); i <= Math.min(K.n - 1, d + K.hb); i++) b[i] -= K.get(i, d) * val;
      }
    }
    for (const [d, val] of presc) {
      for (let i = Math.max(0, d - K.hb); i <= Math.min(K.n - 1, d + K.hb); i++) {
        K.set(i, d, 0);
        K.set(d, i, 0);
      }
      K.set(d, d, 1);
      b[d] = val;
    }
    return bandSolve(K, b);
  }

  // Linear (small deflection) compliance: unit compressive chord load.
  linear() {
    const u0 = new Float64Array(this.n);
    const { K, res } = this.assemble(u0, true);
    const rhs = new Float64Array(this.n);
    rhs[this.dofBx] = -1; // 1 N pushing pinB toward pinA
    const presc = [[this.dofAx, 0], [this.dofAy, 0], [this.dofBy, 0]];
    const u = this.solveConstrained(K, rhs, presc);
    const compliance = -u[this.dofBx]; // mm per N (compression)
    const st = this.state(u);
    return { compliance, k: 1 / compliance, u, ...st };
  }

  // Internal forces & fibre stresses for displacement vector u.
  state(u) {
    const { F, res } = this.assemble(u, false);
    const elems = this.el.map((e, i) => {
      const r = res[i];
      // internal (sagging-positive) bending moment at each end
      const Mi = [-r.M1, r.M2];
      const sig = Mi.map((M) => fibreStress(r.N, M, e));
      return { N: r.N, M: Mi, sig };
    });
    let sMaxT = -Infinity, sMaxC = Infinity, locT = null, locC = null;
    elems.forEach((s, i) => {
      s.sig.forEach((pair, end) => {
        for (const v of pair) {
          if (v > sMaxT) { sMaxT = v; locT = { elem: i, end }; }
          if (v < sMaxC) { sMaxC = v; locC = { elem: i, end }; }
        }
      });
    });
    return { reactionB: F[this.dofBx], elems, sMaxT, sMaxC, locT, locC };
  }

  // Displacement-controlled large-deflection path. deltas are chord compressions (mm),
  // must start near 0 and be monotonic. Returns per-step results.
  path(deltas, { tol = 1e-7, maxIter = 30, sub = 1 } = {}) {
    let u = new Float64Array(this.n);
    let dPrev = 0;
    const out = [];
    for (const dTarget of deltas) {
      const nSub = Math.max(1, sub);
      let ok = true;
      for (let k = 1; k <= nSub; k++) {
        const d = dPrev + ((dTarget - dPrev) * k) / nSub;
        const r = this.newtonStep(u, d, tol, maxIter);
        if (!r) { ok = false; break; }
        u = r;
      }
      if (!ok) {
        // retry with finer substeps
        const r = this.refine(u, dPrev, dTarget, tol, maxIter);
        if (!r) { out.push({ delta: dTarget, failed: true }); break; }
        u = r;
      }
      dPrev = dTarget;
      const st = this.state(u);
      out.push({ delta: dTarget, F: -st.reactionB, u: Float64Array.from(u), ...st });
    }
    return out;
  }

  refine(u, d0, d1, tol, maxIter, depth = 0) {
    if (depth > 6) return null;
    const dm = 0.5 * (d0 + d1);
    let a = this.newtonStep(u, dm, tol, maxIter);
    if (!a) a = this.refine(u, d0, dm, tol, maxIter, depth + 1);
    if (!a) return null;
    let b = this.newtonStep(a, d1, tol, maxIter);
    if (!b) b = this.refine(a, dm, d1, tol, maxIter, depth + 1);
    return b;
  }

  newtonStep(uStart, delta, tol, maxIter) {
    const u = Float64Array.from(uStart);
    // apply prescribed displacement on first iteration
    let first = true;
    for (let it = 0; it < maxIter; it++) {
      const { K, F } = this.assemble(u, true);
      const rhs = new Float64Array(this.n);
      for (let i = 0; i < this.n; i++) rhs[i] = -F[i];
      const presc = [
        [this.dofAx, first ? -u[this.dofAx] : 0],
        [this.dofAy, first ? -u[this.dofAy] : 0],
        [this.dofBy, first ? -u[this.dofBy] : 0],
        [this.dofBx, first ? -delta - u[this.dofBx] : 0],
      ];
      let du;
      try { du = this.solveConstrained(K, rhs, presc); } catch { return null; }
      let nrm = 0, ref = 1e-9;
      for (let i = 0; i < this.n; i++) { u[i] += du[i]; nrm = Math.max(nrm, Math.abs(du[i])); ref = Math.max(ref, Math.abs(u[i])); }
      if (!Number.isFinite(nrm)) return null;
      first = false;
      if (nrm < tol * Math.max(1, ref)) {
        // also check residual on free dofs
        const { F: F2 } = this.assemble(u, false);
        const fixed = new Set([this.dofAx, this.dofAy, this.dofBx, this.dofBy]);
        let rmax = 0, fref = 1e-12;
        for (let i = 0; i < this.n; i++) {
          fref = Math.max(fref, Math.abs(F2[i]));
          if (!fixed.has(i)) rmax = Math.max(rmax, Math.abs(F2[i]));
        }
        if (rmax <= 1e-6 * fref + 1e-9) return u;
      }
    }
    return null;
  }

  // Deformed node positions (in the model's chord frame) for displacement u.
  deformed(u) {
    const pts = [];
    for (let i = 0; i < this.nN; i++) {
      const [dx, dy] = this.nodeDisp(u, i);
      pts.push({ x: this.X[i] + dx, y: this.Y[i] + dy });
    }
    return pts;
  }

  // Minimum surface gap between non-adjacent elements (negative => contact/overlap).
  minSelfGap(u) {
    const p = this.deformed(u);
    let g = Infinity;
    const el = this.el;
    // arc-length positions to skip near neighbours
    for (let i = 0; i < el.length; i++) {
      for (let j = i + 2; j < el.length; j++) {
        const a = el[i], b = el[j];
        if (a.n1 === b.n1 || a.n1 === b.n2 || a.n2 === b.n1 || a.n2 === b.n2) continue;
        if (sharesPathNeighbourhood(a, b, el)) continue;
        const d = segSegDist(p[a.n1], p[a.n2], p[b.n1], p[b.n2]) - 0.5 * (a.h + b.h);
        if (d < g) g = d;
      }
    }
    return g;
  }
}

// Elements belonging to the same branch and within ~2 thicknesses of path length are ignored
function sharesPathNeighbourhood(a, b, el) {
  if (a.branch !== b.branch) return false;
  return Math.abs(a.s - b.s) < 2.5 * Math.max(a.h, b.h) + a.L0 + b.L0;
}

function segSegDist(p1, p2, q1, q2) {
  const d = (a, b, c) => {
    const vx = c.x - b.x, vy = c.y - b.y;
    const L2 = vx * vx + vy * vy;
    let t = L2 > 0 ? ((a.x - b.x) * vx + (a.y - b.y) * vy) / L2 : 0;
    t = Math.max(0, Math.min(1, t));
    return Math.hypot(a.x - b.x - t * vx, a.y - b.y - t * vy);
  };
  if (segIntersect(p1, p2, q1, q2)) return 0;
  return Math.min(d(p1, q1, q2), d(p2, q1, q2), d(q1, p1, p2), d(q2, p1, p2));
}

function segIntersect(a, b, c, d) {
  const o = (p, q, r) => Math.sign((q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x));
  return o(a, b, c) * o(a, b, d) < 0 && o(c, d, a) * o(c, d, b) < 0;
}

// Fibre stresses [left fibre, right fibre] at one element end.
// Straight: sigma = N/A - M*y/I with y = +h/2 (left of element direction) / -h/2.
// Curved (Winkler): uses neutral-axis shift for centreline radius R.
export function fibreStress(N, M, e) {
  const A = e.w * e.h;
  const h = e.h;
  const axial = N / A;
  if (!Number.isFinite(e.R) || e.R > 50 * h) {
    const I = (e.w * h ** 3) / 12;
    return [axial - (M * (h / 2)) / I, axial + (M * (h / 2)) / I];
  }
  const R = e.R;
  const ri = R - h / 2, ro = R + h / 2;
  const rn = h / Math.log(ro / ri);
  const ecc = R - rn;
  const Mp = -M * e.side; // moment in "toward-centre" convention
  const sInner = (Mp * (rn - ri)) / (A * ecc * ri); // fibre toward centre (y_c = +h/2)
  const sOuter = (Mp * (rn - ro)) / (A * ecc * ro); // fibre away from centre
  // map back to [left, right]
  return e.side > 0 ? [axial + sInner, axial + sOuter] : [axial + sOuter, axial + sInner];
}

// Curved-beam stress concentration factors (inner, outer) relative to Mc/I.
export function curvedBeamFactors(R, h) {
  if (!Number.isFinite(R)) return { ki: 1, ko: 1 };
  const ri = R - h / 2, ro = R + h / 2;
  if (ri <= 0) return { ki: Infinity, ko: 1 };
  const rn = h / Math.log(ro / ri);
  const e = R - rn;
  const A = h; // unit width
  const I = h ** 3 / 12;
  const straight = (h / 2) / I;
  return { ki: ((rn - ri) / (A * e * ri)) / straight, ko: ((ro - rn) / (A * e * ro)) / straight };
}

export const _internals = { corotElement, bandSolve, BandMatrix, rcmOrder, wrapAngle };
