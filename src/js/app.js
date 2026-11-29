// app.js — UI for the compliant spring designer.
import { SHAPES, V1_POINTS, defaultShapeParams, buildSpring, branchChains, branchOutline } from './shapes.js';
import { DEFAULT_SUSPENSION, rot } from './geometry.js';
import { MATERIALS } from './materials.js';
import { analyze, assemblyShape, fitFreeLength, G } from './analysis.js';
import { curvedBeamFactors } from './fem.js';
import { runExplorer } from './explorer.js';
import { lineChart } from './plot.js';
import { toDXF, toSVG, download } from './export.js';

// ------------------------------------------------------------------ units
const UNITS = {
  len: { mm: [1, 'mm', 2], in: [1 / 25.4, 'in', 3] },
  force: { mm: [1, 'N', 2], in: [1 / 4.44822, 'lbf', 3] },
  stress: { mm: [1, 'MPa', 1], in: [145.038, 'psi', 0] },
  mod: { mm: [1, 'MPa', 0], in: [145.038, 'psi', 0] },
  mass: { mm: [1, 'g', 0], in: [1 / 28.3495, 'oz', 2] },
  k: { mm: [1, 'N/mm', 3], in: [5.71015, 'lbf/in', 2] },
  energy: { mm: [1, 'N·mm', 0], in: [1 / 112.985, 'lbf·in', 3] },
  vol: { mm: [1, 'mm³', 0], in: [1 / 16387.06, 'in³', 3] },
  none: { mm: [1, '', 2], in: [1, '', 2] },
  pct: { mm: [1, '%', 0], in: [1, '%', 0] },
  frac: { mm: [100, '%', 0], in: [100, '%', 0] },
  deg: { mm: [180 / Math.PI, '°', 1], in: [180 / Math.PI, '°', 1] },
  hz: { mm: [1, 'Hz', 1], in: [1, 'Hz', 1] },
  dens: { mm: [1, 'g/cm³', 2], in: [1, 'g/cm³', 2] },
  temp: { mm: [1, '°C', 0], in: [1, '°C', 0] },
};
let units = 'mm';
const toD = (v, c) => v * UNITS[c][units][0];
const fromD = (v, c) => v / UNITS[c][units][0];
const uL = (c) => UNITS[c][units][1];
function fmt(v, c, dig) {
  if (v == null || !Number.isFinite(v)) return '—';
  const d = dig ?? UNITS[c][units][2];
  return `${toD(v, c).toFixed(d)}${uL(c) ? ' ' + uL(c) : ''}`;
}
const num = (v, c, dig) => (v == null || !Number.isFinite(v) ? '—' : toD(v, c).toFixed(dig ?? UNITS[c][units][2]));

// ------------------------------------------------------------------ state
const PRESETS = {
  v1: { type: 'custom', customPoints: V1_POINTS, params: {}, R: 1.6, h: 2.0, hMin: 1.2, w: 10, taper: false, eyeOD: 4.5, hole: 1.6 },
  v2start: { type: 'v', params: { Lc: 43.0, d: 30, a: 1.05 }, R: 3.6, h: 2.4, hMin: 1.2, w: 9.6, taper: false, eyeOD: 5, hole: 1.8 },
  meander: { type: 'meander', params: { Lc: 41.74, n: 6, d: 7 }, R: 2.4, h: 1.6, hMin: 1.2, w: 9.6, taper: false, eyeOD: 5, hole: 1.8 },
};

function defaultDesign() {
  return {
    car: { mass_g: 400, frontPct: 50, targetRide: 0, sagTarget: 30 },
    susp: structuredClone(DEFAULT_SUSPENSION),
    spring: { ...structuredClone(PRESETS.v2start), customPoints: V1_POINTS },
    materialName: 'PLA',
    material: { ...MATERIALS.PLA },
    orientation: 'flat',
  };
}

let design = loadInitial();
let res = null;
let pose = { mode: 'static', frac: 0 };
let exResults = null;

function loadInitial() {
  try {
    const m = location.hash.match(/#d=([^&]+)/);
    if (m) return mergeDesign(JSON.parse(decodeURIComponent(escape(atob(m[1].replace(/-/g, '+').replace(/_/g, '/'))))));
  } catch (e) { console.warn('bad share link', e); }
  try {
    const s = localStorage.getItem('rcspring.design');
    if (s) return mergeDesign(JSON.parse(s));
  } catch (e) { /* storage unavailable */ }
  return defaultDesign();
}

function mergeDesign(d) {
  const base = defaultDesign();
  const o = d.design ?? d;
  return {
    ...base, ...o,
    car: { ...base.car, ...o.car },
    susp: { ...base.susp, ...o.susp, A0: { ...base.susp.A0, ...o.susp?.A0 }, C: { ...base.susp.C, ...o.susp?.C }, W: { ...base.susp.W, ...o.susp?.W }, bumpPt: { ...base.susp.bumpPt, ...o.susp?.bumpPt } },
    spring: { ...base.spring, ...o.spring, params: { ...(o.spring?.params ?? base.spring.params) } },
    material: { ...base.material, ...o.material },
  };
}

function save() {
  try { localStorage.setItem('rcspring.design', JSON.stringify(design)); } catch (e) { /* ignore */ }
}

// ------------------------------------------------------------------ sidebar
const $ = (s, r = document) => r.querySelector(s);
const sidebar = $('#sidebar');

function h(tag, attrs = {}, ...kids) {
  const e = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) {
    if (k === 'class') e.className = v;
    else if (k.startsWith('on')) e.addEventListener(k.slice(2), v);
    else if (v === true) e.setAttribute(k, '');
    else if (v !== false && v != null) e.setAttribute(k, v);
  }
  for (const k of kids.flat()) if (k != null) e.append(k.nodeType ? k : document.createTextNode(k));
  return e;
}

function numField({ label, get, set, cat = 'none', min, max, step, slider = false, blank = false, title, onChange }) {
  const id = 'f' + Math.random().toString(36).slice(2, 8);
  const disp = () => { const v = get(); return v == null || !Number.isFinite(v) ? '' : +toD(v, cat).toFixed(6); };
  const dmin = min != null ? toD(min, cat) : undefined, dmax = max != null ? toD(max, cat) : undefined;
  const dstep = step != null ? (UNITS[cat][units][0] === 1 ? step : +(step * UNITS[cat][units][0]).toPrecision(2)) : 'any';
  const inp = h('input', { type: 'number', id, value: disp(), min: dmin, max: dmax, step: dstep, placeholder: blank ? 'none' : '' });
  let rng = null;
  const commit = (raw, from) => {
    if (raw === '' && blank) set(null);
    else {
      const v = parseFloat(raw);
      if (!Number.isFinite(v)) return;
      set(fromD(v, cat));
    }
    if (from !== inp) inp.value = disp();
    if (rng && from !== rng) rng.value = disp();
    onChange?.();
    schedule();
  };
  inp.addEventListener('input', () => commit(inp.value, inp));
  const f = h('div', { class: 'field', title: title || null }, h('label', { for: id }, label), h('div', { class: 'ctl' }, inp, h('span', { class: 'u' }, uL(cat))));
  if (slider) {
    rng = h('input', { type: 'range', min: dmin, max: dmax, step: dstep, value: disp(), 'aria-label': label });
    rng.addEventListener('input', () => commit(rng.value, rng));
    f.append(rng);
  }
  return f;
}

function selField(label, options, get, set) {
  const s = h('select', {}, ...options.map(([v, t]) => h('option', { value: v, selected: v === get() }, t)));
  s.addEventListener('change', () => { set(s.value); });
  return h('div', { class: 'field' }, h('label', {}, label), s);
}

function chk(label, get, set) {
  const c = h('input', { type: 'checkbox', checked: !!get() });
  c.addEventListener('change', () => { set(c.checked); schedule(); });
  return h('label', { class: 'chk' }, c, label);
}

function section(title, open, ...kids) {
  return h('details', { class: 'sec', open }, h('summary', {}, title), h('div', { class: 'body' }, ...kids));
}

const openState = { car: true, spring: true, mat: true, geo: false };

function buildSidebar() {
  const D = design, sp = D.spring, S = D.susp;
  sidebar.innerHTML = '';
  const remember = (key) => (e) => { openState[key] = e.target.open; };

  // car
  const car = section('Car & targets', openState.car,
    numField({ label: 'Total car mass (weigh it)', cat: 'mass', get: () => D.car.mass_g, set: (v) => (D.car.mass_g = v), min: 50, max: 2000, step: 5 }),
    numField({ label: 'Weight on front axle', cat: 'pct', get: () => D.car.frontPct, set: (v) => (D.car.frontPct = v), min: 20, max: 80, step: 1, slider: true }),
    numField({ label: 'Target sag', cat: 'pct', get: () => D.car.sagTarget, set: (v) => (D.car.sagTarget = v), min: 5, max: 70, step: 1 }),
    numField({ label: 'Target ride vs CAD pose (+ = lower)', cat: 'len', get: () => D.car.targetRide, set: (v) => (D.car.targetRide = v), min: -15, max: 15, step: 0.5, title: 'How far the wheel should sit up into the arch at static, compared with the CAD model. 0 means the car sits exactly as modelled.' }),
    h('p', { class: 'note' }, 'One spring per wheel, the same design at all 4 corners. The heavier axle is used for sizing.'),
  );
  car.addEventListener('toggle', remember('car'));

  // spring
  const shapeSel = selField('Shape', Object.entries(SHAPES).map(([k, v]) => [k, v.label]), () => sp.type, (v) => {
    sp.type = v;
    if (v !== 'custom') sp.params = { ...defaultShapeParams(v) };
    buildSidebar(); schedule();
  });
  const params = SHAPES[sp.type].params.map((p) => numField({
    label: p.label, cat: p.unit === 'mm' ? 'len' : 'none', min: p.min, max: p.max, step: p.step, slider: true,
    get: () => sp.params[p.key], set: (v) => (sp.params[p.key] = p.int ? Math.round(v) : v),
  }));
  let custom = null;
  if (sp.type === 'custom') {
    const ta = h('textarea', { spellcheck: 'false', 'aria-label': 'Custom points' }, sp.customPoints || V1_POINTS);
    ta.addEventListener('input', () => { sp.customPoints = ta.value; schedule(); });
    custom = h('div', {}, h('div', { class: 'note' }, 'One "x, y" per line in mm, in your sketch\'s frame. First line: chassis pin; last line: bogie pin; in between: corners (filleted at the bend radius).'), ta);
  }
  const fitBtn = h('button', { type: 'button', onclick: doFit, disabled: sp.type === 'custom' }, 'Fit free length to ride height');
  const springSec = section('Spring shape', openState.spring,
    shapeSel,
    h('p', { class: 'blurb' }, SHAPES[sp.type].blurb),
    ...params, custom,
    numField({ label: 'Beam thickness h (in plane)', cat: 'len', get: () => sp.h, set: (v) => (sp.h = v), min: 0.6, max: 5, step: 0.1, slider: true }),
    chk('Taper toward the pins for even stress (h ∝ √offset)', () => sp.taper, (v) => { sp.taper = v; buildSidebar(); }),
    sp.taper ? numField({ label: 'Minimum thickness', cat: 'len', get: () => sp.hMin, set: (v) => (sp.hMin = v), min: 0.6, max: 4, step: 0.1 }) : null,
    numField({ label: 'Bend radius (centreline)', cat: 'len', get: () => sp.R, set: (v) => (sp.R = v), min: 0, max: 15, step: 0.1, slider: true }),
    numField({ label: 'Width (out of plane, = print height)', cat: 'len', get: () => sp.w, set: (v) => (sp.w = v), min: 2, max: 20, step: 0.1 }),
    numField({ label: 'Eye outer diameter', cat: 'len', get: () => sp.eyeOD, set: (v) => (sp.eyeOD = v), min: 2, max: 10, step: 0.1 }),
    numField({ label: 'Eye hole diameter', cat: 'len', get: () => sp.hole, set: (v) => (sp.hole = v), min: 0.5, max: 6, step: 0.05 }),
    chk('Flip: bulge toward the wheel instead of the hinge', () => S.flip, (v) => (S.flip = v)),
    h('div', { class: 'btnrow' }, fitBtn),
  );
  springSec.addEventListener('toggle', remember('spring'));

  // material
  const M = D.material;
  const matSel = selField('Material', Object.entries(MATERIALS).map(([k, v]) => [k, v.label]), () => D.materialName, (v) => {
    D.materialName = v; D.material = { ...MATERIALS[v] }; buildSidebar(); schedule();
  });
  const matSec = section('Material & printing', openState.mat,
    matSel,
    h('p', { class: 'blurb' }, M.notes),
    numField({ label: 'Elastic modulus E (printed)', cat: 'mod', get: () => M.E, set: (v) => (M.E = v), min: 100, max: 10000, step: 50 }),
    numField({ label: 'Strength along the extrusion lines', cat: 'stress', get: () => M.sUlt, set: (v) => (M.sUlt = v), min: 1, max: 200, step: 1 }),
    numField({ label: 'Strength across layers', cat: 'stress', get: () => M.sUltZ, set: (v) => (M.sUltZ = v), min: 1, max: 200, step: 1 }),
    numField({ label: 'Allowable while parked (creep)', cat: 'frac', get: () => M.fSustain, set: (v) => (M.fSustain = v), min: 0.05, max: 0.8, step: 0.01, title: 'Fraction of strength allowed under the constant static load' }),
    numField({ label: 'Allowable at full bump', cat: 'frac', get: () => M.fPeak, set: (v) => (M.fPeak = v), min: 0.1, max: 1, step: 0.01 }),
    numField({ label: 'Density', cat: 'dens', get: () => M.rho, set: (v) => (M.rho = v), min: 0.5, max: 3, step: 0.01 }),
    selField('Print orientation', [['flat', 'Flat on the bed (recommended)'], ['edge', 'On edge (layers cross the bend)']], () => D.orientation, (v) => { D.orientation = v; schedule(); }),
    h('p', { class: 'note' }, 'Print flat: the spring profile lies on the bed and the width is the print height. The bending stress then runs along the perimeters, never across a layer line. Use 100% infill or enough walls to fill the beam.'),
  );
  matSec.addEventListener('toggle', remember('mat'));

  // geometry
  const geo = section('Mounting geometry (from CAD)', openState.geo,
    h('p', { class: 'note' }, 'Side view in the spring plane. Origin is the bogie hinge pin, x points toward the wheel, z points up. Defaults are measured from RC_Assembly.obj; the rear bogie is an exact mirror.'),
    numField({ label: 'Bogie spring pin x', cat: 'len', get: () => S.A0.x, set: (v) => (S.A0.x = v) }),
    numField({ label: 'Bogie spring pin z', cat: 'len', get: () => S.A0.z, set: (v) => (S.A0.z = v) }),
    numField({ label: 'Chassis spring pin x', cat: 'len', get: () => S.C.x, set: (v) => (S.C.x = v) }),
    numField({ label: 'Chassis spring pin z', cat: 'len', get: () => S.C.z, set: (v) => (S.C.z = v) }),
    numField({ label: 'Wheel / kingpin x', cat: 'len', get: () => S.W.x, set: (v) => (S.W.x = v) }),
    numField({ label: 'Deck underside z', cat: 'len', get: () => S.deckZ, set: (v) => (S.deckZ = v) }),
    numField({ label: 'Bogie top face z', cat: 'len', get: () => S.bogieTopZ, set: (v) => (S.bogieTopZ = v) }),
    numField({ label: 'Bump contact point on bogie x', cat: 'len', get: () => S.bumpPt.x, set: (v) => (S.bumpPt.x = v) }),
    numField({ label: 'Bump contact point on bogie z', cat: 'len', get: () => S.bumpPt.z, set: (v) => (S.bumpPt.z = v) }),
    numField({ label: 'Bump stop: max wheel travel up (optional)', cat: 'len', get: () => S.bumpOverride, set: (v) => (S.bumpOverride = v), blank: true, min: 0 }),
    numField({ label: 'Droop stop: max wheel travel down (optional)', cat: 'len', get: () => S.droopStop, set: (v) => (S.droopStop = v), blank: true, min: 0 }),
    numField({ label: 'Clevis slot width', cat: 'len', get: () => S.clevisGap, set: (v) => (S.clevisGap = v), step: 0.1 }),
    numField({ label: 'Pin diameter', cat: 'len', get: () => S.pinDia, set: (v) => (S.pinDia = v), step: 0.05 }),
  );
  geo.addEventListener('toggle', remember('geo'));

  sidebar.append(car, springSec, matSec, geo);
}

function doFit() {
  try {
    const L = fitFreeLength(design);
    design.spring.params.Lc = +L.toFixed(2);
    buildSidebar(); schedule(0);
    toast(`Free pin distance set to ${fmt(L, 'len')}`);
  } catch (e) { toast(e.message); }
}

// ------------------------------------------------------------------ analysis loop
let timer = null;
function schedule(ms = 140) {
  clearTimeout(timer);
  timer = setTimeout(run, ms);
}

function run() {
  save();
  try {
    res = analyze(design);
    res.error = null;
  } catch (e) {
    console.error(e);
    res = { error: e.message || String(e) };
  }
  renderAll();
}

// ------------------------------------------------------------------ rendering
const COLORS = () => {
  const cs = getComputedStyle(document.documentElement);
  const g = (n) => cs.getPropertyValue(n).trim();
  return { s1: g('--s1'), s2: g('--s2'), s3: g('--s3'), s4: g('--s4'), good: g('--good'), warn: g('--warn'), bad: g('--bad'), muted: g('--muted'), info: g('--info') };
};

function renderAll() {
  if (!res || res.error) {
    $('#verdict').innerHTML = `<span class="chip bad"><b>Error</b> ${escapeHtml(res?.error ?? 'no result')}</span>`;
    return;
  }
  renderVerdict();
  renderResults();
  renderFlags();
  renderPose();
  renderCharts();
  renderCalc();
}

function escapeHtml(s) { return String(s).replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c])); }

function cls(ok, warn) { return ok ? 'good' : warn ? 'warn' : 'bad'; }

function renderVerdict() {
  const r = res, a = r.allow, sd = r.staticDesign;
  const chips = [];
  const nBad = r.flags.filter((f) => f.level === 'bad').length, nWarn = r.flags.filter((f) => f.level === 'warn').length;
  chips.push(`<span class="chip ${nBad ? 'bad' : nWarn ? 'warn' : 'good'}"><b>${nBad ? 'Not OK' : nWarn ? 'Check warnings' : 'Looks good'}</b> ${nBad} problem${nBad === 1 ? '' : 's'} · ${nWarn} warning${nWarn === 1 ? '' : 's'}</span>`);
  if (sd) {
    const sf = Math.min(a.sustain / Math.max(sd.sMaxT, 1e-9), (1.2 * a.sustain) / Math.max(-sd.sMaxC, 1e-9));
    chips.push(`<span class="chip ${cls(sf >= 1.2, sf >= 1)}">Creep safety factor <b>${sf.toFixed(2)}</b></span>`);
    chips.push(`<span class="chip ${cls(Math.abs(r.sag * 100 - design.car.sagTarget) <= 5, Math.abs(r.sag * 100 - design.car.sagTarget) <= 10)}">Sag <b>${(r.sag * 100).toFixed(0)}%</b></span>`);
    chips.push(`<span class="chip ${cls(Math.abs(r.rideOffset - design.car.targetRide) <= 1, Math.abs(r.rideOffset - design.car.targetRide) <= 3)}">Ride vs CAD <b>${fmt(r.rideOffset, 'len', 1)}</b></span>`);
  }
  const usable = r.zUsable - (sd?.zW ?? 0);
  chips.push(`<span class="chip ${cls(usable >= 8, usable >= 4)}">Usable bump <b>${fmt(usable, 'len', 1)}</b></span>`);
  if (Number.isFinite(r.bumpCapacity)) chips.push(`<span class="chip ${cls(r.bumpCapacity >= 3, r.bumpCapacity >= 2)}">Bump capacity <b>${r.bumpCapacity.toFixed(1)} g</b></span>`);
  $('#verdict').innerHTML = chips.join('');
}

function renderResults() {
  const r = res, a = r.allow, L = r.loads, sd = r.staticDesign, sf = r.staticFront, sr = r.staticRear;
  const rows = [];
  const row = (k, v, c = '') => rows.push(`<div class="k">${k}</div><div class="v ${c}">${v}</div>`);
  const hdr = (t) => rows.push(`<div class="hdr">${t}</div>`);
  hdr('Ride');
  row('Load per spring (front / rear)', `${num(L.front, 'force')} / ${num(L.rear, 'force')} ${uL('force')}`);
  row('Static wheel position vs CAD (front / rear)', `${num(sf?.zW, 'len', 1)} / ${num(sr?.zW, 'len', 1)} ${uL('len')}`);
  row('Sag (heavier axle)', sd ? `${(r.sag * 100).toFixed(0)} %` : '—', sd ? cls(Math.abs(r.sag * 100 - design.car.sagTarget) <= 5, Math.abs(r.sag * 100 - design.car.sagTarget) <= 10) : 'bad');
  row('Droop travel (static → droop)', fmt(sd ? sd.zW - r.zDroop : NaN, 'len', 1));
  row('Usable bump (static → limit)', fmt(sd ? r.zUsable - sd.zW : NaN, 'len', 1));
  row('Geometric bump limit (from CAD pose)', fmt(r.zBump, 'len', 1));
  row('Wheel rate at static', fmt(r.wheelRate, 'k'));
  row('Natural frequency (one corner)', fmt(r.natFreq, 'hz'));
  row('Motion ratio at CAD pose', r.mrCad.toFixed(3));
  row('Bump capacity (peak wheel load ÷ static)', Number.isFinite(r.bumpCapacity) ? `${r.bumpCapacity.toFixed(2)}× at ${fmt(r.peakWheel.zW, 'len', 1)}` : '—', cls(r.bumpCapacity >= 3, r.bumpCapacity >= 2));
  hdr('Spring');
  row('Free pin distance Lc', fmt(r.Lc, 'len'));
  row('Pin distance at CAD pose', fmt(r.Lcad, 'len'));
  row('Squeeze to install at CAD pose', r.deltaCad > 0 ? `${fmt(r.deltaCad, 'len', 1)} · ${fmt(r.cad.F, 'force', 1)}` : fmt(r.deltaCad, 'len', 1));
  row('Spring rate: linear / at static', `${num(r.lin.k, 'k')} / ${num(r.springRate, 'k')} ${uL('k')}`);
  row('Spring force at static', fmt(sd?.F, 'force'));
  hdr(`Stress (${design.material.label}, ${design.orientation === 'flat' ? 'flat' : 'on edge'})`);
  if (sd) {
    row(`Static: tension / compression (creep limit ${num(a.sustain, 'stress')})`, `${num(sd.sMaxT, 'stress')} / ${num(sd.sMaxC, 'stress')} ${uL('stress')}`, cls(sd.sMaxT <= a.sustain && -sd.sMaxC <= 1.2 * a.sustain, sd.sMaxT <= 1.2 * a.sustain));
  }
  row(`Full bump: tension / compression (limit ${num(a.peak, 'stress')})`, `${num(r.bump.sMaxT, 'stress')} / ${num(r.bump.sMaxC, 'stress')} ${uL('stress')}`, cls(r.bump.sMaxT <= a.peak && -r.bump.sMaxC <= a.peakComp, r.bump.sMaxT <= 1.2 * a.peak));
  row('Wheel travel (from CAD) where stress hits the limit', r.stressLimit ? fmt(r.stressLimit.zW, 'len', 1) : 'not reached', r.stressLimit ? 'warn' : 'good');
  row('Highest-stress location at bump', locText(r.bump));
  hdr('Print & fit');
  const massG = (r.built.volume / 1000) * design.material.rho;
  row('Mass per spring / set of 4', `${fmt(massG, 'mass', units === 'mm' ? 2 : 3)} / ${fmt(4 * massG, 'mass', units === 'mm' ? 1 : 2)}`);
  row('Beam path length', fmt(r.built.pathLen, 'len', 1));
  row('Width / thickness', (design.spring.w / design.spring.h).toFixed(1), cls(design.spring.w / design.spring.h >= 3, design.spring.w / design.spring.h >= 2));
  row('Clearance at static / bump', `${num(r.clearStatic?.gap, 'len', 1)} / ${num(r.clearBump?.gap, 'len', 1)} ${uL('len')}`, cls((r.clearBump?.gap ?? 0) >= 1, (r.clearBump?.gap ?? 0) >= 0));
  $('#results').innerHTML = rows.join('');
}

function locText(p) {
  // which element is the max-tension location at bump
  const P = res.pathAll;
  let best = P[P.length - 1];
  for (const q of P) if (q.delta <= p.delta + 1e-9) best = q;
  if (!best.locT) return '—';
  const e = res.built.mesh.elems[best.locT.elem];
  return Number.isFinite(e.R) ? `bend R${e.R.toFixed(1)}` : `straight run (offset ${Math.abs(res.built.mesh.nodes[e.n1].y).toFixed(0)} mm)`;
}

function renderFlags() {
  const order = { bad: 0, warn: 1, info: 2 };
  const fl = [...res.flags].sort((a, b) => order[a.level] - order[b.level]);
  if (!fl.some((f) => f.level !== 'info')) fl.unshift({ level: 'good', msg: 'No problems found for the current inputs.' });
  $('#flags').innerHTML = fl.map((f) => `<li class="${f.level}">${escapeHtml(f.msg)}</li>`).join('');
}

// ---------- pose / side view
function poseDelta() {
  const r = res;
  const dReach = r.bump.delta;
  switch (pose.mode) {
    case 'droop': return r.dMin;
    case 'static': return r.staticDesign?.delta ?? r.dMin;
    case 'cad': return Math.max(r.dMin, Math.min(dReach, r.deltaCad));
    case 'limit': return r.stressLimit?.delta ?? dReach;
    case 'bump': return dReach;
    default: return r.dMin + pose.frac * (dReach - r.dMin);
  }
}

function renderPose() {
  const r = res;
  const delta = poseDelta();
  const span = r.bump.delta - r.dMin || 1;
  $('#poseSlider').value = String(Math.round(((delta - r.dMin) / span) * 1000));
  document.querySelectorAll('#posebtns button').forEach((b) => b.classList.toggle('on', b.dataset.pose === pose.mode));
  drawSideView(delta);
}

function stressRatioAt(delta) {
  const P = res.pathAll;
  let q = P[0];
  for (const p of P) { if (Math.abs(p.delta - delta) < Math.abs(q.delta - delta)) q = p; }
  const a = res.allow;
  if (!q.elems) return { q, ratio: res.built.mesh.elems.map(() => 0) };
  return {
    q,
    ratio: q.elems.map((s) => {
      let m = 0;
      for (const pair of s.sig) for (const v of pair) m = Math.max(m, v > 0 ? v / a.peak : -v / a.peakComp);
      return m;
    }),
  };
}

function stressColor(t) {
  t = Math.max(0, Math.min(1, t));
  const lerp = (a, b, u) => Math.round(a + (b - a) * u);
  const c1 = [43, 138, 62], c2 = [224, 180, 0], c3 = [224, 49, 49];
  const [a, b, u] = t < 0.5 ? [c1, c2, t / 0.5] : [c2, c3, (t - 0.5) / 0.5];
  return `rgb(${lerp(a[0], b[0], u)},${lerp(a[1], b[1], u)},${lerp(a[2], b[2], u)})`;
}

function drawSideView(delta) {
  const r = res, S = design.susp, sp = design.spring;
  const sh = assemblyShape(design, r, delta);
  if (!sh) { $('#sideview').innerHTML = ''; return; }
  const th = sh.theta;
  const X = (p) => (-p.x).toFixed(2), Y = (p) => (-p.z).toFixed(2);
  const pts = (arr) => arr.map((p) => `${X(p)},${Y(p)}`).join(' ');
  const rect = (x0, x1, z0, z1, t = 0) => [{ x: x0, z: z0 }, { x: x1, z: z0 }, { x: x1, z: z1 }, { x: x0, z: z1 }].map((p) => rot(p, t));
  const parts = [];
  // chassis
  parts.push(`<polygon class="sv-chassis" points="${pts(rect(-14, 98, S.deckZ, S.deckZ + 5))}"/>`);
  parts.push(`<polygon class="sv-chassis" points="${pts(rect(-14, -7.5, -12, S.deckZ))}"/>`);
  parts.push(`<polygon class="sv-chassis" points="${pts(rect(S.C.x - 5, S.C.x + 5, S.C.z - 5, S.deckZ))}"/>`);
  // ghost bogie at CAD pose
  parts.push(`<polygon class="sv-ghost" points="${pts(rect(-5, 87, -5, 5, 0))}"/>`);
  // bogie
  const bog = (x0, x1, z0, z1) => `<polygon class="sv-bogie" points="${pts(rect(x0, x1, z0, z1, th))}"/>`;
  parts.push(bog(-5, 87, -5, 5));
  parts.push(bog(S.A0.x - 5, S.A0.x + 5, 5, S.A0.z + 5));
  parts.push(bog(44, 64, 5, S.bumpPt.z));
  parts.push(bog(S.W.x - 3, S.W.x + 3, -5, S.W.z + 5));
  const Wp = rot(S.W, th);
  parts.push(`<circle class="sv-wheel" cx="${X(Wp)}" cy="${Y(Wp)}" r="22.9"/>`);
  // spring, coloured by stress
  const { ratio } = stressRatioAt(delta);
  const elems = r.built.mesh.elems;
  const byBranch = new Map();
  elems.forEach((e, i) => { if (!byBranch.has(e.branch)) byBranch.set(e.branch, []); byBranch.get(e.branch).push(i); });
  let bi = 0;
  for (const [, idx] of byBranch) {
    const chain = sh.chains[bi++];
    idx.forEach((ei, j) => {
      const a = chain.pts[j], b = chain.pts[j + 1];
      parts.push(`<line x1="${X(a)}" y1="${Y(a)}" x2="${X(b)}" y2="${Y(b)}" stroke="${stressColor(ratio[ei])}" stroke-width="${elems[ei].h.toFixed(2)}" stroke-linecap="round"/>`);
    });
  }
  for (const p of [S.C, sh.A]) {
    parts.push(`<circle class="sv-eye" cx="${X(p)}" cy="${Y(p)}" r="${sp.eyeOD / 2}"/>`);
    parts.push(`<circle class="sv-pin" cx="${X(p)}" cy="${Y(p)}" r="${S.pinDia / 2}"/>`);
  }
  parts.push(`<circle class="sv-pin" cx="0" cy="0" r="${S.pinDia / 2 + 0.4}"/>`);
  parts.push(`<text class="sv-label" x="1.5" y="9">hinge</text>`);
  parts.push(`<text class="sv-label" x="${-S.C.x + 6}" y="${-S.deckZ - 6.5}">chassis deck</text>`);
  parts.push(`<text class="sv-label" x="${X(Wp) - 4}" y="${-Wp.z - 24.5}">wheel</text>`);
  const vb = '-112 -58 128 90';
  $('#sideview').innerHTML = `<svg viewBox="${vb}" role="img" aria-label="Side view of bogie, chassis and spring">${parts.join('')}</svg>`;
  // pose info
  const p = r.poseAt(delta);
  const kin = r.kin;
  $('#poseInfo').textContent = `Wheel ${fmt(p.zW, 'len', 1)} from CAD · bogie ${(th * 180 / Math.PI).toFixed(1)}° · compression ${fmt(delta, 'len', 1)} · spring ${fmt(p.F, 'force')} · wheel load ${fmt(p.Fw, 'force')} · σ ${num(p.sMaxT, 'stress')}/${num(p.sMaxC, 'stress')} ${uL('stress')} · MR ${kin.motionRatio(th).toFixed(3)}`;
}

// ---------- charts
function renderCharts() {
  const r = res, C = COLORS(), a = r.allow;
  const P = r.pathAll;
  const sd = r.staticDesign;
  const fx = (arr, c) => arr.map((v) => toD(v, c));
  lineChart($('#ch1'), {
    xLabel: `Pin distance compression (${uL('len')})`, yLabel: `Spring force (${uL('force')})`,
    series: [
      { x: fx(P.map((p) => p.delta), 'len'), y: fx(P.map((p) => p.F), 'force'), color: C.s1, label: 'Large deflection (FE)' },
      { x: fx(P.map((p) => p.delta), 'len'), y: fx(P.map((p) => p.delta * r.lin.k), 'force'), color: C.muted, dash: true, label: 'Linear' },
    ],
    markers: [
      sd && { x: toD(sd.delta, 'len'), y: toD(sd.F, 'force'), color: C.s2, label: 'static' },
      r.deltaCad > 0 && { x: toD(r.deltaCad, 'len'), y: toD(r.cad.F, 'force'), color: C.s4, label: 'CAD' },
    ].filter(Boolean),
    vLines: [{ x: toD(r.bump.delta, 'len'), label: 'bump', color: C.bad }],
  });
  const c = r.curve;
  lineChart($('#ch2'), {
    xLabel: `Wheel travel from CAD pose (${uL('len')}, + = up)`, yLabel: `Wheel load (${uL('force')})`,
    series: [{ x: fx(c.map((p) => p.zW), 'len'), y: fx(c.map((p) => p.Fw), 'force'), color: C.s1, label: 'Wheel load from springs' }],
    hLines: [
      { y: toD(r.loads.front, 'force'), label: 'front corner weight', color: C.s2 },
      ...(Math.abs(r.loads.front - r.loads.rear) > 1e-3 ? [{ y: toD(r.loads.rear, 'force'), label: 'rear corner weight', color: C.s3 }] : []),
    ],
    vLines: [
      r.stressLimit && { x: toD(r.stressLimit.zW, 'len'), label: 'stress limit', color: C.warn },
    ].filter(Boolean),
    markers: [
      sd && { x: toD(sd.zW, 'len'), y: toD(sd.Fw, 'force'), color: C.s2, label: 'static' },
      r.peakWheel && { x: toD(r.peakWheel.zW, 'len'), y: toD(r.peakWheel.Fw, 'force'), color: C.s4, label: `peak ${r.bumpCapacity.toFixed(1)}×` },
    ].filter(Boolean),
  });
  lineChart($('#ch3'), {
    xLabel: `Wheel travel from CAD pose (${uL('len')})`, yLabel: `Peak stress (${uL('stress')})`,
    series: [
      { x: fx(c.map((p) => p.zW), 'len'), y: fx(c.map((p) => p.sMaxT), 'stress'), color: C.s2, label: 'Max tension' },
      { x: fx(c.map((p) => p.zW), 'len'), y: fx(c.map((p) => -p.sMaxC), 'stress'), color: C.s1, label: 'Max compression' },
    ],
    hLines: [
      { y: toD(a.sustain, 'stress'), label: 'creep limit (static)', color: C.warn },
      { y: toD(a.peak, 'stress'), label: 'peak limit (tension)', color: C.bad },
    ],
    vLines: sd ? [{ x: toD(sd.zW, 'len'), label: 'static', color: C.muted }] : [],
  });
  const kin = r.kin;
  const ths = [];
  const t0 = r.thDroop, t1 = kin.thToggle;
  for (let i = 0; i <= 60; i++) ths.push(t0 + ((t1 - t0) * i) / 60);
  lineChart($('#ch4'), {
    xLabel: `Wheel travel from CAD pose (${uL('len')})`, yLabel: 'Spring travel / wheel travel',
    series: [{ x: fx(ths.map((t) => kin.zW(t)), 'len'), y: ths.map((t) => kin.motionRatio(t)), color: C.s4, label: 'Motion ratio (drops to 0 at over-centre)' }],
    vLines: [
      sd && { x: toD(sd.zW, 'len'), label: 'static', color: C.muted },
      { x: toD(kin.zW(kin.thetaBumpGeom()), 'len'), label: 'deck contact', color: C.bad },
    ].filter(Boolean),
    yMin: 0,
  });
}

// ---------- hand calcs
function renderCalc() {
  const r = res, D = design, sp = D.spring, M = D.material, a = r.allow, L = r.loads, kin = r.kin;
  const E = M.E;
  const thT = kin.thetaForWheel(D.car.targetRide) ?? 0;
  const dLdt = Math.abs(kin.dL(thT)), dzdt = kin.dzW(thT);
  const MR = dLdt / dzdt;
  const Fs = L.design / MR;
  // Castigliano from the mesh
  let cB = 0, cA = 0, yMax = 0, eMax = null;
  const N = r.built.mesh.nodes;
  for (const e of r.built.mesh.elems) {
    const p1 = N[e.n1], p2 = N[e.n2];
    const ds = Math.hypot(p2.x - p1.x, p2.y - p1.y);
    const y = 0.5 * (p1.y + p2.y);
    const I = (e.w * e.h ** 3) / 12, A = e.w * e.h;
    const cosf = (p2.x - p1.x) / ds;
    cB += (y * y * ds) / (E * I);
    cA += (cosf * cosf * ds) / (E * A);
    if (Math.abs(y) > yMax) { yMax = Math.abs(y); eMax = e; }
  }
  const kCast = 1 / (cB + cA);
  const branches = r.built.branches.length;
  const kCastAll = kCast * branches;
  const hAt = eMax?.h ?? sp.h;
  const Z = (sp.w * hAt ** 2) / 6;
  const sigPerN = yMax / Z;
  const minR = Math.min(...r.built.mesh.elems.filter((e) => Number.isFinite(e.R)).map((e) => e.R), Infinity);
  const kf = curvedBeamFactors(minR, sp.h);
  const LcLin = kin.L(thT) + Fs / r.lin.k;
  const en = r.energy;
  const kw = r.lin.k * MR * MR;
  const fn = Math.sqrt((kw * 1000) / (L.design / G)) / (2 * Math.PI);
  const u = (v, c, d) => fmt(v, c, d);
  let vBlock = '';
  if (sp.type === 'v') {
    const p = sp.params;
    const L1 = Math.hypot(p.a * p.Lc, p.d), L2 = Math.hypot(p.Lc - p.a * p.Lc, p.d);
    const I = (sp.w * sp.h ** 3) / 12;
    const kV = (3 * E * I) / (p.d ** 2 * (L1 + L2));
    vBlock = `<div class="step"><h2>5b · Closed form for a V (sharp corner)</h2>
<div class="eq">k = 3·E·I / (d²·(L₁+L₂))
  = 3 × ${E.toFixed(0)} × ${I.toFixed(2)} / (${p.d.toFixed(1)}² × (${L1.toFixed(1)} + ${L2.toFixed(1)}))
  = ${kV.toFixed(3)} N/mm   (I = w·h³/12 = ${I.toFixed(2)} mm⁴)</div>
<p>The bend fillet shortens the arms a little, so the FE value (${r.lin.k.toFixed(3)} N/mm) is slightly stiffer.</p></div>`;
  }
  $('#calc').innerHTML = `
<h2>Hand calculations for the current design</h2>
<p class="muted">These are small-deflection checks you can reproduce by hand for reports. The Designer tab uses the large-deflection solver, so its numbers differ a little once the spring moves a lot. Everything here is in mm, N and MPa.</p>
<div class="step"><h2>1 · Load per spring</h2>
<div class="eq">W_total = m·g = ${(D.car.mass_g / 1000).toFixed(3)} kg × 9.81 = ${L.Wtot.toFixed(2)} N
W_front = W_total × ${D.car.frontPct}% / 2 = ${L.front.toFixed(3)} N   W_rear = ${L.rear.toFixed(3)} N
Design load W = max = ${L.design.toFixed(3)} N</div></div>
<div class="step"><h2>2 · Motion ratio (virtual work)</h2>
<div class="eq">Bogie pin A = (${D.susp.A0.x}, ${D.susp.A0.z}), chassis pin C = (${D.susp.C.x}, ${D.susp.C.z}), wheel x = ${D.susp.W.x}  [hinge = origin]
Pin distance L = |C − A| = ${kin.L(thT).toFixed(2)} mm
dL/dθ = ${(-dLdt).toFixed(2)} mm/rad     dz_wheel/dθ = ${dzdt.toFixed(2)} mm/rad
MR = |dL/dθ| / (dz/dθ) = ${MR.toFixed(3)}  → the spring moves ${MR.toFixed(2)} mm for every 1 mm of wheel travel</div>
<p>A small motion ratio means the spring sees large forces but small motions. The motion ratio falls to 0 at ${u(kin.zW(kin.thToggle), 'len', 1)} of wheel travel, where the spring line passes through the hinge (over-centre).</p></div>
<div class="step"><h2>3 · Required spring force at the target ride</h2>
<div class="eq">F_s = W / MR = ${L.design.toFixed(3)} / ${MR.toFixed(3)} = ${Fs.toFixed(2)} N</div></div>
<div class="step"><h2>4 · Energy (size) check: can any spring of this volume do the job?</h2>
<div class="eq">Bump travel B (static → limit) = ${en.B.toFixed(1)} mm, target sag s = ${(en.s * 100).toFixed(0)}%  →  total travel T = B/(1−s) = ${en.T.toFixed(1)} mm
Energy needed (linear wheel spring)  U = W·T / (2s) = ${en.need.toFixed(1)} N·mm
Best case energy per volume (constant-stress beam) = σ_allow² / (6E) = ${a.peak.toFixed(1)}² / (6 × ${E}) = ${en.capPerVol.toFixed(4)} N·mm/mm³
Minimum beam volume = ${en.minVol.toFixed(0)} mm³    This design: ${en.beamVol.toFixed(0)} mm³  (stores ${en.stored.toFixed(1)} N·mm at its limit, ${(en.efficiency * 100).toFixed(0)}% material efficiency)</div>
<p>If the minimum volume is more than the design can fit, no shape will reach the target sag over the full travel at this stress. In that case, reduce the travel (add a bump stop), accept less sag, or use a tougher material. A plain V only reaches about 1/9 of this best-case figure, because its moment rises linearly from zero at the pins. Tapered beams and meanders do better.</p></div>
<div class="step"><h2>5 · Spring stiffness (Castigliano, pinned–pinned two-force member)</h2>
<div class="eq">The moment anywhere along the beam is M(s) = F·y(s), where y is the perpendicular distance from the pin line.
c = ∫ y²/(E·I) ds + ∫ cos²φ/(E·A) ds = ${cB.toExponential(3)} + ${cA.toExponential(3)} mm/N
k = 1/c = ${kCast.toFixed(3)} N/mm${branches > 1 ? `   ×${branches} branches = ${kCastAll.toFixed(3)} N/mm (if the pins were free to rotate)` : ''}
FE linear k = ${r.lin.k.toFixed(3)} N/mm${branches > 1 ? '  (a closed loop is much stiffer because the solid eyes stop the pins rotating)' : ''}</div></div>
${vBlock}
<div class="step"><h2>6 · Free pin distance for the target ride (linear)</h2>
<div class="eq">Lc = L_target + F_s/k = ${kin.L(thT).toFixed(2)} + ${Fs.toFixed(2)}/${r.lin.k.toFixed(3)} = ${LcLin.toFixed(2)} mm     (current Lc = ${r.Lc.toFixed(2)} mm)</div></div>
<div class="step"><h2>7 · Bending stress at the largest offset</h2>
<div class="eq">M_max = F·y_max,  y_max = ${yMax.toFixed(2)} mm, section modulus Z = w·h²/6 = ${Z.toFixed(2)} mm³
σ per newton = y_max/Z = ${sigPerN.toFixed(3)} MPa/N   (FE: +${r.lin.sMaxT.toFixed(3)} / ${r.lin.sMaxC.toFixed(3)} MPa/N)
At static: σ ≈ ${Fs.toFixed(2)} × ${sigPerN.toFixed(3)} = ${(Fs * sigPerN).toFixed(1)} MPa   vs creep allowable ${a.sustain.toFixed(1)} MPa
Tightest bend R = ${Number.isFinite(minR) ? minR.toFixed(2) : '—'} mm, h = ${sp.h} mm → R/c = ${Number.isFinite(minR) ? (minR / (sp.h / 2)).toFixed(2) : '—'}
Winkler curved-beam factors: inside Kᵢ = ${Number.isFinite(kf.ki) ? kf.ki.toFixed(2) : '∞ (R < h/2)'}, outside Kₒ = ${kf.ko.toFixed(2)}</div>
<p>When the spring is compressed (pins pushed together), every bend closes: the outside of the bend is in tension and the inside in compression, and the inside stress is raised by Kᵢ. This is why a bend radius smaller than the thickness cracks: V1 had R≈1.6 mm on a 2 mm beam. In PLA, cracks start on the tension (outside) face.</p></div>
<div class="step"><h2>8 · Wheel rate and ride frequency</h2>
<div class="eq">k_wheel = k·MR² = ${r.lin.k.toFixed(3)} × ${MR.toFixed(3)}² = ${kw.toFixed(4)} N/mm
f = (1/2π)·√(k_wheel / m_corner) = (1/2π)·√(${(kw * 1000).toFixed(1)} N/m / ${(L.design / G).toFixed(4)} kg) = ${fn.toFixed(1)} Hz</div>
<p>Static sag at the wheel ≈ W/k_wheel = ${(L.design / kw).toFixed(1)} mm (linear). Most RC cars ride at about 2–5 Hz. A higher number means a stiffer ride.</p></div>
<div class="step"><h2>9 · Allowable stresses used</h2>
<div class="eq">${M.label}, printed ${D.orientation === 'flat' ? 'flat (stress runs along the perimeters)' : 'on edge (stress crosses layer lines)'}: σ_ref = ${a.sRef} MPa
creep / static = ${(M.fSustain * 100).toFixed(0)}% → ${a.sustain.toFixed(1)} MPa     peak / bump = ${(M.fPeak * 100).toFixed(0)}% → ${a.peak.toFixed(1)} MPa (compression ×1.2)</div></div>`;
}

// ------------------------------------------------------------------ explorer
async function doExplore() {
  const fams = [...document.querySelectorAll('#families input:checked')].map((i) => i.value);
  if (!fams.length) { toast('Pick at least one shape family'); return; }
  const btn = $('#runExplore'), pr = $('#exProgress');
  btn.disabled = true; pr.hidden = false; pr.value = 0;
  try {
    const out = await runExplorer(structuredClone(design), fams, { onProgress: (f) => { pr.value = f; } });
    exResults = out;
    renderExplorer();
  } catch (e) { console.error(e); toast('Explorer failed: ' + e.message); }
  btn.disabled = false; pr.hidden = true;
}

function thumb(spring) {
  try {
    const built = buildSpringCached(spring);
    const polys = branchChains(built).map((c) => branchOutline(c.pts, c.hs));
    const all = polys.flat();
    const minX = Math.min(...all.map((p) => p.x)) - 3, maxX = Math.max(...all.map((p) => p.x)) + 3;
    const minY = Math.min(...all.map((p) => p.y)) - 3, maxY = Math.max(...all.map((p) => p.y)) + 3;
    const d = polys.map((poly) => 'M' + poly.map((p) => `${p.x.toFixed(2)},${(-p.y).toFixed(2)}`).join('L') + 'Z').join('');
    return `<svg viewBox="${minX} ${-maxY} ${maxX - minX} ${maxY - minY}" aria-hidden="true"><path d="${d}"/></svg>`;
  } catch { return ''; }
}
const buildSpringCached = (s) => buildSpring(s, { maxElem: 2 });

function describe(s) {
  const p = s.params;
  switch (s.type) {
    case 'v': return `V · offset ${num(p.d, 'len', 0)} · apex at ${p.a.toFixed(2)}`;
    case 'zigzag': return `Zig-zag · ${p.n} folds · amplitude ${num(p.d, 'len', 0)}`;
    case 'meander': return `Meander · ${p.n} legs · half-leg ${num(p.d, 'len', 0)}`;
    case 'arc': return `C-arc · sagitta ${num(p.s, 'len', 0)}`;
    case 'diamond': return `Diamond · offset ${num(p.d, 'len', 0)}`;
    default: return s.type;
  }
}

function renderExplorer() {
  const out = exResults;
  if (!out) return;
  const R = out.results;
  const nF = R.filter((c) => c.feasible).length;
  $('#exSummary').textContent = `${out.count} candidates screened, ${nF} pass the creep, clearance and fit checks. Each spring must push ${fmt(out.Ft, 'force')} at the target ride. The top ${R.filter((c) => c.nl).length} were re-checked with the large-deflection solver (NL columns).`;
  const head = `<tr><th class="l">#</th><th class="l">Shape</th><th class="l"></th><th>h</th><th>Taper</th><th>Lc</th><th>k</th><th>Creep SF</th><th>Sag (lin)</th><th>Usable bump</th><th>Clearance</th><th>Mass</th><th>NL sag</th><th>NL usable</th><th class="l">NL issues</th><th></th></tr>`;
  const rows = R.slice(0, 60).map((c, i) => {
    const nl = c.nl;
    const nlUse = nl && Number.isFinite(nl.zLim) ? nl.zLim - (nl.ride ?? 0) : NaN;
    return `<tr class="${c.feasible ? '' : 'infeasible'}">
<td class="l">${i + 1}</td><td class="l">${thumb(c.spring)}</td><td class="l">${describe(c.spring)}</td>
<td>${num(c.spring.h, 'len', units === 'mm' ? 1 : 3)}</td><td>${c.spring.taper ? 'yes' : ''}</td><td>${num(c.Lc, 'len', units === 'mm' ? 1 : 3)}</td><td>${num(c.k, 'k')}</td>
<td class="${cls(c.sfStatic >= 1.2, c.sfStatic >= 1)}">${c.sfStatic.toFixed(2)}</td>
<td class="${cls(Math.abs(c.sag * 100 - design.car.sagTarget) <= 5, c.sagOk)}">${(c.sag * 100).toFixed(0)}%</td>
<td>${num(c.usable, 'len', 1)}</td><td class="${cls(c.clear >= 1, c.clear >= 0.5)}">${num(c.clear, 'len', 1)}</td><td>${num(c.massG, 'mass', units === 'mm' ? 2 : 3)}</td>
<td>${nl?.sag != null ? (nl.sag * 100).toFixed(0) + '%' : ''}</td><td>${nl ? num(nlUse, 'len', 1) : ''}</td>
<td class="l ${nl ? (nl.nBad ? 'bad' : nl.flags?.length ? 'warn' : 'good') : ''}" title="${nl?.flags ? escapeHtml(nl.flags.join('\n')) : ''}">${nl ? (nl.nBad ? nl.nBad + ' problem(s)' : nl.flags?.length ? nl.flags.length + ' warning(s)' : 'ok') : ''}</td>
<td><button type="button" data-load="${i}">Load</button></td></tr>`;
  }).join('');
  $('#exTable').innerHTML = `<thead>${head}</thead><tbody>${rows}</tbody>`;
}

function loadCandidate(i) {
  const c = exResults.results[i];
  design.spring = { ...design.spring, ...structuredClone(c.spring) };
  buildSidebar();
  setTab('design');
  pose.mode = 'static';
  schedule(0);
  toast('Loaded candidate #' + (i + 1));
}

// ------------------------------------------------------------------ help
function renderHelp() {
  $('#help').innerHTML = `
<h2>Workflow</h2>
<ol>
<li><b>Weigh the car</b> with the battery, motors, board and shell, and enter the mass. Set the front/rear split if the car is not balanced.</li>
<li><b>Pick a shape</b> or run the <b>Explorer</b>. It tries several hundred shapes, keeps the ones that fit and won't creep, ranks them, and re-checks the leaders with the full large-deflection solver.</li>
<li>Press <b>Fit free length to ride height</b>. This sets the free (unloaded) pin distance so the car sits at the CAD ride height under its own weight.</li>
<li>Look at the side view at <b>Static</b> and <b>Bump</b>. The spring is coloured by stress divided by the allowable. Read the checks list.</li>
<li><b>Export the DXF</b> (Export menu) and import it into an Onshape or SolidWorks sketch. Extrude the <code>PROFILE</code> layer to the spring width (default 9.6 mm, for a 10 mm clevis).</li>
<li>Print it <b>flat</b>, test it with known weights, and compare with the force curve. In a later version you will be able to enter test data to calibrate E.</li>
</ol>
<h2>What the model does</h2>
<p>The spring is a planar beam pinned at both eyes, so it can only carry force along the line between its pins (a two-force member). It is solved with a 2D co-rotational Euler–Bernoulli beam finite-element model under displacement control, so large deflections, stiffening and snap-through are captured. Stresses in the bends use Winkler curved-beam theory, which is what makes a tight bend radius dangerous. The bogie is a rigid swing arm about its hinge. Wheel load comes from virtual work: F_spring·dL = F_wheel·dz.</p>
<p>The test suite checks the solver against closed-form results: a V-spring (Castigliano), a semicircular ring, a clamped diamond, Winkler factors from Shigley, and a finite-difference check of the stiffness matrix.</p>
<h2>Assumptions & limits</h2>
<ul>
<li>Material values are typical numbers for printed PLA/PETG, not measured values for your filament or printer. Calibrate them with a hanging-weight test before trusting absolute numbers.</li>
<li>Creep and fatigue are handled with simple allowable fractions of strength. They are not modelled over time.</li>
<li>The model is in-plane only. Out-of-plane twisting is flagged by the width/thickness ratio but not computed.</li>
<li>The eyes are treated as rigid points at the pin centres. Pin friction and slop are ignored.</li>
<li>Clearance checks use simplified keep-out planes (deck underside, bogie top, tub wall), not the full CAD model.</li>
<li>The wheel load is vertical at the kingpin x position. Driving and braking forces are ignored.</li>
</ul>
<h2>Why V1 cracked</h2>
<p>Load the <b>V1 spring (as printed)</b> preset. It is a 2 mm beam with a centreline bend radius of about 1.6 mm, so the inside of the bend is almost a sharp notch (Kᵢ ≈ 1.4–1.5). Its free pin distance is 47.2 mm, but the pins are only 41.0 mm apart at the CAD pose, so installing it at that pose squeezes it about 6 mm before the car's weight is even on it. With the car's weight on top, the bend sits above the PLA creep and peak allowables. It is also soft enough that the car sinks most of the way to the over-centre point.</p>`;
}

// ------------------------------------------------------------------ misc UI
function setTab(t) {
  document.querySelectorAll('.tabs button').forEach((b) => b.classList.toggle('on', b.dataset.tab === t));
  document.querySelectorAll('.tab').forEach((s) => s.classList.toggle('on', s.id === 'tab-' + t));
}

function toast(msg) {
  const t = $('#toast');
  t.textContent = msg; t.classList.add('show');
  clearTimeout(t._h); t._h = setTimeout(() => t.classList.remove('show'), 2600);
}

function shareLink() {
  const s = btoa(unescape(encodeURIComponent(JSON.stringify(design)))).replace(/\+/g, '-').replace(/\//g, '_').replace(/=+$/, '');
  const url = `${location.origin}${location.pathname}#d=${s}`;
  history.replaceState(null, '', url);
  navigator.clipboard?.writeText(url).then(() => toast('Share link copied'), () => toast('Link is in the address bar'));
}

function fileBase() {
  const sp = design.spring;
  return `spring_${sp.type}_Lc${(res?.Lc ?? 0).toFixed(1)}_h${sp.h}${sp.taper ? 't' : ''}`;
}

function doExport(kind) {
  $('#exportMenu').hidden = true;
  if (kind === 'load') { $('#loadFile').click(); return; }
  if (kind === 'link') { shareLink(); return; }
  if (kind === 'json') { download(fileBase() + '.json', JSON.stringify({ version: 1, design }, null, 2), 'application/json'); return; }
  if (!res || res.error) { toast('Fix the design errors first'); return; }
  if (kind === 'dxf') download(fileBase() + '.dxf', toDXF(design.spring, res.built), 'application/dxf');
  if (kind === 'svg') download(fileBase() + '.svg', toSVG(design.spring, res.built, { title: fileBase() }), 'image/svg+xml');
}

function wire() {
  document.querySelectorAll('[data-units]').forEach((b) => b.addEventListener('click', () => {
    units = b.dataset.units;
    document.querySelectorAll('[data-units]').forEach((x) => x.classList.toggle('on', x === b));
    try { localStorage.setItem('rcspring.units', units); } catch { /* ignore */ }
    buildSidebar(); renderAll(); renderExplorer();
  }));
  $('#preset').addEventListener('change', (e) => {
    const v = e.target.value;
    e.target.value = '';
    if (!v) return;
    if (v === 'cad') design.susp = structuredClone(DEFAULT_SUSPENSION);
    else design.spring = { ...design.spring, ...structuredClone(PRESETS[v]) };
    buildSidebar(); schedule(0);
    toast(e.target.querySelector(`option[value="${v}"]`).textContent + ' loaded');
  });
  $('#exportBtn').addEventListener('click', (e) => { e.stopPropagation(); $('#exportMenu').hidden = !$('#exportMenu').hidden; });
  document.addEventListener('click', () => { $('#exportMenu').hidden = true; });
  document.querySelectorAll('[data-export]').forEach((b) => b.addEventListener('click', (e) => { e.stopPropagation(); doExport(b.dataset.export); }));
  $('#loadFile').addEventListener('change', async (e) => {
    const f = e.target.files[0];
    if (!f) return;
    try { design = mergeDesign(JSON.parse(await f.text())); buildSidebar(); schedule(0); toast('Design loaded'); } catch (err) { toast('Could not read file: ' + err.message); }
    e.target.value = '';
  });
  document.querySelectorAll('.tabs button').forEach((b) => b.addEventListener('click', () => setTab(b.dataset.tab)));
  document.querySelectorAll('#posebtns button').forEach((b) => b.addEventListener('click', () => { pose.mode = b.dataset.pose; renderPose(); }));
  $('#poseSlider').addEventListener('input', (e) => {
    if (!res || res.error) return;
    pose.mode = 'custom'; pose.frac = +e.target.value / 1000;
    document.querySelectorAll('#posebtns button').forEach((b) => b.classList.remove('on'));
    drawSideView(poseDelta());
  });
  $('#runExplore').addEventListener('click', doExplore);
  $('#exTable').addEventListener('click', (e) => { const b = e.target.closest('[data-load]'); if (b) loadCandidate(+b.dataset.load); });
  matchMedia('(prefers-color-scheme: dark)').addEventListener?.('change', () => res && !res.error && renderCharts());
}

try { const u = localStorage.getItem('rcspring.units'); if (u === 'in' || u === 'mm') units = u; } catch { /* ignore */ }
document.querySelectorAll('[data-units]').forEach((x) => x.classList.toggle('on', x.dataset.units === units));
wire();
buildSidebar();
renderHelp();
run();
