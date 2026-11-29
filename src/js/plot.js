// plot.js — minimal dependency-free SVG line charts.

const NS = 'http://www.w3.org/2000/svg';

function niceTicks(lo, hi, n = 5) {
  if (!(hi > lo)) { hi = lo + 1; }
  const span = hi - lo;
  const step0 = span / n;
  const mag = 10 ** Math.floor(Math.log10(step0));
  const step = [1, 2, 2.5, 5, 10].map((m) => m * mag).find((s) => s >= step0) || 10 * mag;
  const t0 = Math.ceil(lo / step - 1e-9) * step;
  const ticks = [];
  for (let t = t0; t <= hi + 1e-9 * step; t += step) ticks.push(+t.toPrecision(12));
  return ticks;
}

function el(tag, attrs = {}, parent) {
  const e = document.createElementNS(NS, tag);
  for (const [k, v] of Object.entries(attrs)) e.setAttribute(k, v);
  if (parent) parent.appendChild(e);
  return e;
}

export function lineChart(container, opts) {
  const W = 460, H = 260, m = { l: 54, r: 14, t: 14, b: 40 };
  container.innerHTML = '';
  const svg = el('svg', { viewBox: `0 0 ${W} ${H}`, class: 'chart', role: 'img', 'aria-label': opts.title || '' }, container);
  const xs = [], ys = [];
  for (const s of opts.series) { s.x.forEach((v, i) => { if (Number.isFinite(v) && Number.isFinite(s.y[i])) { xs.push(v); ys.push(s.y[i]); } }); }
  for (const h of opts.hLines || []) if (Number.isFinite(h.y)) ys.push(h.y);
  for (const v of opts.vLines || []) if (Number.isFinite(v.x)) xs.push(v.x);
  if (!xs.length) { el('text', { x: W / 2, y: H / 2, 'text-anchor': 'middle', class: 'chart-empty' }, svg).textContent = 'no data'; return; }
  let x0 = opts.xMin ?? Math.min(...xs), x1 = opts.xMax ?? Math.max(...xs);
  let y0 = opts.yMin ?? Math.min(0, ...ys), y1 = opts.yMax ?? Math.max(...ys);
  if (x1 - x0 < 1e-9) { x0 -= 1; x1 += 1; }
  if (y1 - y0 < 1e-9) { y1 = y0 + 1; }
  const pad = (y1 - y0) * 0.06; y1 += pad; if (y0 < 0) y0 -= pad;
  const X = (v) => m.l + ((v - x0) / (x1 - x0)) * (W - m.l - m.r);
  const Y = (v) => H - m.b - ((v - y0) / (y1 - y0)) * (H - m.t - m.b);
  const gAx = el('g', { class: 'axes' }, svg);
  for (const t of niceTicks(y0, y1)) {
    el('line', { x1: m.l, x2: W - m.r, y1: Y(t), y2: Y(t), class: 'grid' }, gAx);
    el('text', { x: m.l - 6, y: Y(t) + 4, 'text-anchor': 'end', class: 'tick' }, gAx).textContent = fmtTick(t);
  }
  for (const t of niceTicks(x0, x1, 6)) {
    el('line', { x1: X(t), x2: X(t), y1: m.t, y2: H - m.b, class: 'grid' }, gAx);
    el('text', { x: X(t), y: H - m.b + 16, 'text-anchor': 'middle', class: 'tick' }, gAx).textContent = fmtTick(t);
  }
  if (y0 < 0 && y1 > 0) el('line', { x1: m.l, x2: W - m.r, y1: Y(0), y2: Y(0), class: 'zero' }, gAx);
  el('text', { x: (m.l + W - m.r) / 2, y: H - 6, 'text-anchor': 'middle', class: 'axlabel' }, gAx).textContent = opts.xLabel || '';
  el('text', { x: 12, y: (m.t + H - m.b) / 2, 'text-anchor': 'middle', class: 'axlabel', transform: `rotate(-90 12 ${(m.t + H - m.b) / 2})` }, gAx).textContent = opts.yLabel || '';

  for (const h of opts.hLines || []) {
    if (!Number.isFinite(h.y)) continue;
    el('line', { x1: m.l, x2: W - m.r, y1: Y(h.y), y2: Y(h.y), class: 'refline', style: `stroke:${h.color}` }, svg);
    el('text', { x: W - m.r - 4, y: Y(h.y) - 4, 'text-anchor': 'end', class: 'reflabel', style: `fill:${h.color}` }, svg).textContent = h.label;
  }
  for (const v of opts.vLines || []) {
    if (!Number.isFinite(v.x)) continue;
    el('line', { x1: X(v.x), x2: X(v.x), y1: m.t, y2: H - m.b, class: 'refline', style: `stroke:${v.color}` }, svg);
    el('text', { x: X(v.x) + 4, y: m.t + 10, class: 'reflabel', style: `fill:${v.color}` }, svg).textContent = v.label;
  }
  const clip = `c${Math.random().toString(36).slice(2)}`;
  const cp = el('clipPath', { id: clip }, svg);
  el('rect', { x: m.l, y: m.t, width: W - m.l - m.r, height: H - m.t - m.b }, cp);
  for (const s of opts.series) {
    const d = s.x.map((v, i) => (Number.isFinite(v) && Number.isFinite(s.y[i]) ? `${X(v).toFixed(1)},${Y(s.y[i]).toFixed(1)}` : null)).filter(Boolean);
    if (d.length < 2) continue;
    el('polyline', { points: d.join(' '), class: 'series', 'clip-path': `url(#${clip})`, style: `stroke:${s.color};${s.dash ? 'stroke-dasharray:5 4;' : ''}` }, svg);
  }
  for (const p of opts.markers || []) {
    if (!Number.isFinite(p.x) || !Number.isFinite(p.y)) continue;
    el('circle', { cx: X(p.x), cy: Y(p.y), r: 4, class: 'marker', style: `fill:${p.color}` }, svg);
    if (p.label) el('text', { x: X(p.x) + 6, y: Y(p.y) - 6, class: 'reflabel', style: `fill:${p.color}` }, svg).textContent = p.label;
  }
  // legend
  const leg = opts.series.filter((s) => s.label);
  if (leg.length) {
    const div = document.createElement('div');
    div.className = 'legend';
    div.innerHTML = leg.map((s) => `<span><i style="background:${s.color}${s.dash ? ';opacity:.6' : ''}"></i>${s.label}</span>`).join('');
    container.appendChild(div);
  }
}

function fmtTick(t) {
  const a = Math.abs(t);
  if (a === 0) return '0';
  if (a >= 1000) return t.toFixed(0);
  if (a >= 10) return t.toFixed(0);
  if (a >= 1) return t.toFixed(1).replace(/\.0$/, '');
  return t.toPrecision(2);
}
