// viewer3d.js — tiny dependency-free 3D viewer (canvas 2D, painter's algorithm) and the
// scene builder for the bogie / chassis / spring assembly.
//
// World frame: x along the car from the hinge toward the wheel, y across the car,
// z up (mm). Same side-view plane (x, z) as the rest of the tool.
import { rot, springToAssembly } from './geometry.js';
import { profileMesh, extrude } from './solid.js';
import { assemblyShape } from './analysis.js';

// ------------------------------------------------------------------ primitives
export function box(x0, x1, y0, y1, z0, z1, color, xf = (p) => p) {
  const P = [
    [x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
    [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1],
  ].map(([x, y, z]) => xf({ x, y, z }));
  const q = [[0, 3, 2, 1], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]];
  const tris = [];
  for (const [a, b, c, d] of q) { tris.push([a, b, c], [a, c, d]); }
  return { pos: P, tris, color };
}

// cylinder with its axis along y
export function cylY(cx, cz, r, y0, y1, color, xf = (p) => p, n = 28) {
  const pos = [], tris = [];
  for (let i = 0; i < n; i++) {
    const a = (2 * Math.PI * i) / n;
    pos.push(xf({ x: cx + r * Math.cos(a), y: y0, z: cz + r * Math.sin(a) }));
    pos.push(xf({ x: cx + r * Math.cos(a), y: y1, z: cz + r * Math.sin(a) }));
  }
  const c0 = pos.push(xf({ x: cx, y: y0, z: cz })) - 1;
  const c1 = pos.push(xf({ x: cx, y: y1, z: cz })) - 1;
  for (let i = 0; i < n; i++) {
    const j = (i + 1) % n;
    tris.push([2 * i, 2 * j, 2 * j + 1], [2 * i, 2 * j + 1, 2 * i + 1], [c0, 2 * j, 2 * i], [c1, 2 * i + 1, 2 * j + 1]);
  }
  return { pos, tris, color };
}

// ------------------------------------------------------------------ scene
const SPRING_Y = 30;     // lateral position of each spring plane (CAD: ±29–31 mm)
const WHEEL_Y = 63;      // lateral wheel centre
const WHEEL_W = 24;

export function buildScene(design, res, delta, { mode = 'assembly', stressColor } = {}) {
  const S = design.susp, sp = design.spring;
  const sh = assemblyShape(design, res, delta);
  const th = sh.theta;
  const meshes = [];
  // spring solid (deformed) — same profile for both sides
  const prof = profileMesh(sp, res.built, res.model.deformed(interpU(res, delta)));
  const map = springToAssembly(S, sh.A, S.flip);
  const springColor = stressColor ?? '#2f6fde';
  if (mode === 'spring') {
    const m = extrude(prof, sp.w, (p, z) => { const q = map(p); return { x: q.x, y: z - sp.w / 2, z: q.z }; });
    m.color = springColor;
    meshes.push(m);
    meshes.push(cylY(S.C.x, S.C.z, S.pinDia / 2, -8, 8, '#b0b6bf'));
    meshes.push(cylY(sh.A.x, sh.A.z, S.pinDia / 2, -8, 8, '#b0b6bf'));
    return { meshes, target: { x: 0.5 * (S.C.x + sh.A.x), y: 0, z: 0.5 * (S.C.z + sh.A.z) }, dist: 75 };
  }
  const chassis = '#9aa4b2', bogie = '#6b7c93', tab = '#7d8796';
  const bx = (p) => { const r = rot({ x: p.x, z: p.z }, th); return { x: r.x, y: p.y, z: r.z }; };
  // chassis (fixed)
  meshes.push(box(-14, 98, -50, 50, S.deckZ, S.deckZ + 5, chassis));
  meshes.push(box(-14, -7.5, -50, 50, -12, S.deckZ, chassis));
  for (const s of [-1, 1]) {
    for (const off of [-1, 1]) {
      const y0 = s * SPRING_Y + off * (S.clevisGap / 2), y1 = y0 + off * S.tabThick;
      meshes.push(box(S.C.x - 5, S.C.x + 5, Math.min(y0, y1), Math.max(y0, y1), S.C.z - 5, S.deckZ, tab));
      const yb0 = s * SPRING_Y + off * (S.clevisGap / 2), yb1 = yb0 + off * S.tabThick;
      meshes.push(box(S.A0.x - 5, S.A0.x + 5, Math.min(yb0, yb1), Math.max(yb0, yb1), S.bogieTopZ, S.A0.z + 5, bogie, bx));
    }
  }
  // bogie (rotates about the hinge, the y axis)
  meshes.push(box(-5, 87, -40, 40, -5, S.bogieTopZ, bogie, bx));
  meshes.push(box(44, 64, -14, 16, S.bogieTopZ, S.bumpPt.z, '#8a94a3', bx));
  for (const s of [-1, 1]) {
    meshes.push(box(S.W.x - 3, S.W.x + 3, s * 40, s * (WHEEL_Y - WHEEL_W / 2), S.W.z - 3, S.W.z + 3, bogie, bx));
    meshes.push(cylY(S.W.x, S.W.z, 22.9, s * (WHEEL_Y - WHEEL_W / 2), s * (WHEEL_Y + WHEEL_W / 2), '#3a3f47', bx, 36));
  }
  meshes.push(cylY(0, 0, S.pinDia / 2 + 1, -46, 46, '#b0b6bf'));
  // springs + paper-clip pins
  for (const s of [-1, 1]) {
    const y0 = s * SPRING_Y - sp.w / 2;
    const m = extrude(prof, sp.w, (p, z) => { const q = map(p); return { x: q.x, y: y0 + z, z: q.z }; });
    m.color = springColor;
    meshes.push(m);
    meshes.push(cylY(S.C.x, S.C.z, S.pinDia / 2, s * SPRING_Y - 11, s * SPRING_Y + 11, '#c8cdd4'));
    meshes.push(cylY(sh.A.x, sh.A.z, S.pinDia / 2, s * SPRING_Y - 11, s * SPRING_Y + 11, '#c8cdd4'));
  }
  return { meshes, target: { x: 42, y: 0, z: 18 }, dist: 185 };
}

function interpU(res, delta) {
  const P = res.pathAll;
  if (delta <= 0) return new Float64Array(res.model.n);
  let i = P.findIndex((p) => p.delta >= delta);
  if (i < 0) i = P.length - 1;
  if (i === 0) return P[0].u;
  const a = P[i - 1], b = P[i];
  const t = Math.min(1, (delta - a.delta) / (b.delta - a.delta || 1));
  return a.u.map((v, k) => v + t * (b.u[k] - v));
}

// ------------------------------------------------------------------ viewer
function hexRgb(h) {
  const m = /^#?([0-9a-f]{6})$/i.exec(h);
  if (!m) { const r = /rgb\((\d+),\s*(\d+),\s*(\d+)\)/.exec(h); return r ? [+r[1], +r[2], +r[3]] : [120, 120, 120]; }
  const n = parseInt(m[1], 16);
  return [(n >> 16) & 255, (n >> 8) & 255, n & 255];
}

export function createViewer(canvas) {
  const ctx = canvas.getContext('2d');
  const cam = { yaw: -1.05, pitch: 0.32, dist: 185, target: { x: 42, y: 0, z: 18 } };
  let scene = null;
  let home = null;
  const sub = (a, b) => ({ x: a.x - b.x, y: a.y - b.y, z: a.z - b.z });
  const dot = (a, b) => a.x * b.x + a.y * b.y + a.z * b.z;
  const cross = (a, b) => ({ x: a.y * b.z - a.z * b.y, y: a.z * b.x - a.x * b.z, z: a.x * b.y - a.y * b.x });
  const nrm = (a) => { const l = Math.hypot(a.x, a.y, a.z) || 1; return { x: a.x / l, y: a.y / l, z: a.z / l }; };

  function render() {
    const dpr = window.devicePixelRatio || 1;
    const W = canvas.clientWidth, H = canvas.clientHeight;
    if (canvas.width !== Math.round(W * dpr) || canvas.height !== Math.round(H * dpr)) { canvas.width = Math.round(W * dpr); canvas.height = Math.round(H * dpr); }
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, W, H);
    if (!scene) return;
    const eye = {
      x: cam.target.x + cam.dist * Math.cos(cam.pitch) * Math.cos(cam.yaw),
      y: cam.target.y + cam.dist * Math.cos(cam.pitch) * Math.sin(cam.yaw),
      z: cam.target.z + cam.dist * Math.sin(cam.pitch),
    };
    const f = nrm(sub(cam.target, eye));
    const r = nrm(cross(f, { x: 0, y: 0, z: 1 }));
    const u = cross(r, f);
    const focal = 0.9 * Math.min(W, H);
    const light = nrm({ x: -0.3 * f.x + 0.5 * r.x + 0.8 * u.x, y: -0.3 * f.y + 0.5 * r.y + 0.8 * u.y, z: -0.3 * f.z + 0.5 * r.z + 0.8 * u.z });
    const polys = [];
    for (const m of scene.meshes) {
      const rgb = hexRgb(m.color);
      const proj = m.pos.map((p) => {
        const d = sub(p, eye);
        const zc = dot(d, f);
        return { sx: W / 2 + (focal * dot(d, r)) / zc, sy: H / 2 - (focal * dot(d, u)) / zc, zc };
      });
      for (const [a, b, c] of m.tris) {
        const A = m.pos[a], B = m.pos[b], C = m.pos[c];
        const pa = proj[a], pb = proj[b], pc = proj[c];
        if (pa.zc < 1 || pb.zc < 1 || pc.zc < 1) continue;
        const n = nrm(cross(sub(B, A), sub(C, A)));
        const shade = 0.38 + 0.62 * Math.abs(dot(n, light));
        polys.push({ z: (pa.zc + pb.zc + pc.zc) / 3, pa, pb, pc, col: `rgb(${Math.round(rgb[0] * shade)},${Math.round(rgb[1] * shade)},${Math.round(rgb[2] * shade)})` });
      }
    }
    polys.sort((p, q) => q.z - p.z);
    ctx.lineWidth = 0.6;
    ctx.lineJoin = 'round';
    for (const p of polys) {
      ctx.beginPath();
      ctx.moveTo(p.pa.sx, p.pa.sy); ctx.lineTo(p.pb.sx, p.pb.sy); ctx.lineTo(p.pc.sx, p.pc.sy); ctx.closePath();
      ctx.fillStyle = p.col; ctx.strokeStyle = p.col;
      ctx.fill(); ctx.stroke();
    }
  }

  let drag = null;
  canvas.addEventListener('pointerdown', (e) => { drag = { x: e.clientX, y: e.clientY, pan: e.shiftKey || e.button === 2 }; canvas.setPointerCapture(e.pointerId); });
  canvas.addEventListener('pointermove', (e) => {
    if (!drag) return;
    const dx = e.clientX - drag.x, dy = e.clientY - drag.y;
    drag.x = e.clientX; drag.y = e.clientY;
    if (drag.pan) {
      const k = cam.dist / 600;
      cam.target.x += -Math.sin(cam.yaw) * dx * k; cam.target.y += Math.cos(cam.yaw) * dx * k; cam.target.z += dy * k;
    } else {
      cam.yaw -= dx * 0.008;
      cam.pitch = Math.max(-1.45, Math.min(1.45, cam.pitch + dy * 0.008));
    }
    render();
  });
  canvas.addEventListener('pointerup', () => { drag = null; });
  canvas.addEventListener('contextmenu', (e) => e.preventDefault());
  canvas.addEventListener('wheel', (e) => { e.preventDefault(); cam.dist = Math.max(20, Math.min(1200, cam.dist * Math.exp(e.deltaY * 0.001))); render(); }, { passive: false });
  canvas.addEventListener('dblclick', () => reset());

  function reset() {
    if (home) { cam.target = { ...home.target }; cam.dist = home.dist; }
    cam.yaw = -1.05; cam.pitch = 0.32;
    render();
  }

  return {
    setScene(s, { keepCamera = true } = {}) {
      const changedKind = !home || home.dist !== s.dist;
      scene = s;
      if (!keepCamera || changedKind) { home = { target: { ...s.target }, dist: s.dist }; cam.target = { ...s.target }; cam.dist = s.dist; }
      render();
    },
    render, reset,
    setView(yaw, pitch) { cam.yaw = yaw; cam.pitch = pitch; render(); },
  };
}
