// export.js — DXF (R12 ASCII) and SVG export of the spring profile, plus JSON/CSV.
// Geometry is in the spring's free state, chord frame: chassis pin at (0,0),
// bogie pin at (Lc, 0), units mm. Extrude it to the spring width in CAD.
import { primPoint, branchChains, branchOutline } from './shapes.js';

const deg = (r) => (r * 180) / Math.PI;

function offsetPrim(p, off) {
  // positive offset = left of travel direction
  if (p.type === 'line') {
    const dx = p.p1.x - p.p0.x, dy = p.p1.y - p.p0.y;
    const L = Math.hypot(dx, dy);
    const n = { x: -dy / L, y: dx / L };
    return { type: 'line', p0: { x: p.p0.x + n.x * off, y: p.p0.y + n.y * off }, p1: { x: p.p1.x + n.x * off, y: p.p1.y + n.y * off } };
  }
  // left of travel for a CCW arc (sweep>0) is toward the centre
  const r = p.sweep > 0 ? p.r - off : p.r + off;
  return { ...p, r };
}

function dxfLine(a, b, layer) {
  return `0\nLINE\n8\n${layer}\n10\n${a.x.toFixed(5)}\n20\n${a.y.toFixed(5)}\n30\n0\n11\n${b.x.toFixed(5)}\n21\n${b.y.toFixed(5)}\n31\n0\n`;
}
function dxfArc(p, layer) {
  let s = p.sweep > 0 ? p.a0 : p.a0 + p.sweep;
  let e = p.sweep > 0 ? p.a0 + p.sweep : p.a0;
  return `0\nARC\n8\n${layer}\n10\n${p.c.x.toFixed(5)}\n20\n${p.c.y.toFixed(5)}\n30\n0\n40\n${p.r.toFixed(5)}\n50\n${deg(s).toFixed(5)}\n51\n${deg(e).toFixed(5)}\n`;
}
function dxfCircle(c, r, layer) {
  return `0\nCIRCLE\n8\n${layer}\n10\n${c.x.toFixed(5)}\n20\n${c.y.toFixed(5)}\n30\n0\n40\n${r.toFixed(5)}\n`;
}
function dxfPrim(p, layer) { return p.type === 'line' ? dxfLine(p.p0, p.p1, layer) : dxfArc(p, layer); }

export function toDXF(spring, built) {
  let body = '';
  const h = spring.h;
  for (const b of built.branches) {
    for (const p of b.prims) body += dxfPrim(p, 'CENTERLINE');
    if (!spring.taper) {
      // exact offset profile (lines + arcs) with end caps at the pin centres
      const L = b.prims.map((p) => offsetPrim(p, h / 2));
      const R = b.prims.map((p) => offsetPrim(p, -h / 2));
      for (const p of [...L, ...R]) body += dxfPrim(p, 'PROFILE');
      body += dxfLine(L[0].p0 ?? primPoint(L[0], 0), primPoint(R[0], 0), 'PROFILE');
      body += dxfLine(primPoint(L.at(-1), 1), primPoint(R.at(-1), 1), 'PROFILE');
    }
  }
  if (spring.taper) {
    for (const c of branchChains(built)) {
      const poly = branchOutline(c.pts, c.hs);
      for (let i = 0; i < poly.length; i++) body += dxfLine(poly[i], poly[(i + 1) % poly.length], 'PROFILE');
    }
  }
  const pins = [{ x: 0, y: 0 }, { x: built.Lc, y: 0 }];
  for (const c of pins) {
    body += dxfCircle(c, spring.eyeOD / 2, 'PROFILE');
    body += dxfCircle(c, spring.hole / 2, 'HOLES');
  }
  const layers = ['CENTERLINE', 'PROFILE', 'HOLES'];
  const tables = `0\nSECTION\n2\nTABLES\n0\nTABLE\n2\nLAYER\n70\n${layers.length}\n` +
    layers.map((l, i) => `0\nLAYER\n2\n${l}\n70\n0\n62\n${[8, 7, 1][i]}\n6\nCONTINUOUS\n`).join('') + '0\nENDTAB\n0\nENDSEC\n';
  const header = '0\nSECTION\n2\nHEADER\n9\n$INSUNITS\n70\n4\n9\n$MEASUREMENT\n70\n1\n0\nENDSEC\n';
  return `999\nCompliant spring - chassis pin at origin, bogie pin on +X. Units mm. Width ${spring.w} mm.\n${header}${tables}0\nSECTION\n2\nENTITIES\n${body}0\nENDSEC\n0\nEOF\n`;
}

// Filled SVG profile at 1:1 scale (mm).
export function toSVG(spring, built, { title = 'spring' } = {}) {
  const chains = branchChains(built);
  const polys = chains.map((c) => branchOutline(c.pts, c.hs));
  const all = polys.flat().concat([{ x: -spring.eyeOD / 2, y: -spring.eyeOD / 2 }, { x: built.Lc + spring.eyeOD / 2, y: spring.eyeOD / 2 }]);
  const minX = Math.min(...all.map((p) => p.x)) - 5, maxX = Math.max(...all.map((p) => p.x)) + 5;
  const minY = Math.min(...all.map((p) => p.y)) - 5, maxY = Math.max(...all.map((p) => p.y)) + 12;
  const W = maxX - minX, H = maxY - minY;
  const fy = (y) => -y; // SVG y down
  const path = polys.map((poly) => 'M' + poly.map((p) => `${p.x.toFixed(3)},${fy(p.y).toFixed(3)}`).join('L') + 'Z').join(' ');
  const eyes = [0, built.Lc].map((x) => `<circle cx="${x}" cy="0" r="${spring.eyeOD / 2}"/>`).join('');
  const holes = [0, built.Lc].map((x) => `<circle cx="${x}" cy="0" r="${spring.hole / 2}" fill="#fff" stroke="#000" stroke-width="0.1"/>`).join('');
  return `<?xml version="1.0" encoding="UTF-8"?>
<svg xmlns="http://www.w3.org/2000/svg" width="${W.toFixed(2)}mm" height="${H.toFixed(2)}mm" viewBox="${minX.toFixed(2)} ${(-maxY + 7).toFixed(2)} ${W.toFixed(2)} ${H.toFixed(2)}">
  <title>${title}</title>
  <g fill="#555" stroke="none"><path d="${path}" fill-rule="nonzero"/>${eyes}</g>
  ${holes}
  <text x="${minX + 2}" y="${(-minY + 2).toFixed(2)}" font-size="3" font-family="sans-serif">${title} — free pin distance ${built.Lc.toFixed(2)} mm, h ${spring.h} mm${spring.taper ? ' (tapered)' : ''}, width ${spring.w} mm, 1:1</text>
</svg>`;
}

export function download(name, text, type = 'text/plain') {
  const blob = new Blob([text], { type });
  const a = document.createElement('a');
  a.href = URL.createObjectURL(blob);
  a.download = name;
  document.body.appendChild(a);
  a.click();
  setTimeout(() => { URL.revokeObjectURL(a.href); a.remove(); }, 1000);
}
