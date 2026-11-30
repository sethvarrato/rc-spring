// app.js — UI for the compliant spring designer.
import { SHAPES, V1_POINTS, defaultShapeParams, buildSpring, branchChains, branchOutline } from './shapes.js';
import { DEFAULT_SUSPENSION, rot } from './geometry.js';
import { MATERIALS } from './materials.js';
import { analyze, assemblyShape, fitFreeLength, G } from './analysis.js';
import { curvedBeamFactors } from './fem.js';
import { runExplorer } from './explorer.js';
import { lineChart } from './plot.js';
import { toDXF, toSVG, download } from './export.js';
import { springSolid, meshStats, toBinarySTL } from './solid.js';
import { calibrate, exampleReadings } from './calibrate.js';
import { runMounts, DEFAULT_RANGES } from './mounts.js';
import { createViewer, buildScene } from './viewer3d.js';
import { toCSV, reportHTML } from './report.js';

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
  // bend radii are INNER-edge radii (as filleted in CAD)
  v1: { type: 'custom', customPoints: V1_POINTS, params: {}, Rref: 'inner', R: 1.6, h: 2.0, hMin: 1.2, w: 10, taper: false, eyeOD: 4.5, hole: 1.6 },
  v2start: { type: 'v', params: { Lc: 43.0, d: 30, a: 1.05 }, Rref: 'inner', R: 2.4, h: 2.4, hMin: 1.2, w: 9.6, taper: false, eyeOD: 5, hole: 1.2 },
  meander: { type: 'meander', params: { Lc: 41.74, n: 6, d: 7 }, Rref: 'inner', R: 1.6, h: 1.6, hMin: 1.2, w: 9.6, taper: false, eyeOD: 5, hole: 1.2 },
};

function defaultDesign() {
  return {
    car: { mass_g: 400, frontPct: 50, targetRide: 0, sagTarget: 30 },
    susp: structuredClone(DEFAULT_SUSPENSION),
    spring: { ...structuredClone(PRESETS.v2start), customPoints: V1_POINTS },
    materialName: 'PLA',
    material: { ...MATERIALS.PLA },
    orientation: 'flat',
    calib: { mode: 'tension', text: '', hangerG: 0, breakG: null },
    mountRanges: structuredClone(DEFAULT_RANGES),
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
    spring: {
      ...base.spring, ...o.spring, params: { ...(o.spring?.params ?? base.spring.params) },
      // designs saved before the inner-radius convention stored the centreline radius
      Rref: o.spring?.Rref ?? (o.spring ? 'center' : base.spring.Rref),
    },
    material: { ...base.material, ...o.material },
    calib: { ...base.calib, ...o.calib },
    mountRanges: { ...base.mountRanges, ...o.mountRanges },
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
  const disp = () => { const v = get(); return v == null || !Number.isFinite(v) ? '' : +toD(v, cat).toFixed(Math.max(2, UNITS[cat][units][2] + 1)); };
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

const openState = { car: true, spring: true, mat: false, geo: false, pins: false };

function buildSidebar() {
  const D = design, sp = D.spring, S = D.susp;
  sidebar.innerHTML = '';
  const remember = (key) => (e) => { openState[key] = e.target.open; };

  // car
  const car = section('Car & targets', openState.car,
    numField({ label: 'Total car mass (set it once weighed)', cat: 'mass', get: () => D.car.mass_g, set: (v) => (D.car.mass_g = v), min: 100, max: 1500, step: 5, slider: true, title: 'Weigh the complete car: battery, motors, board, chassis, bogies, wheels and shell.' }),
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
    numField({ label: `Bend radius (${sp.Rref === 'center' ? 'centreline' : 'inner edge'})`, cat: 'len', get: () => sp.R, set: (v) => (sp.R = v), min: 0, max: 15, step: 0.1, slider: true }),
    selField('Bend radius is measured at', [['inner', 'Inner edge (as filleted in CAD)'], ['center', 'Centreline of the beam']], () => sp.Rref ?? 'inner', (v) => {
      if (v === sp.Rref) return;
      sp.R = +(v === 'center' ? sp.R + sp.h / 2 : Math.max(0, sp.R - sp.h / 2)).toFixed(2); // keep the same geometry
      sp.Rref = v; buildSidebar(); schedule();
    }),
    numField({ label: 'Width (out of plane, = print height)', cat: 'len', get: () => sp.w, set: (v) => (sp.w = v), min: 2, max: 20, step: 0.1 }),
    numField({ label: 'Eye outer diameter', cat: 'len', get: () => sp.eyeOD, set: (v) => (sp.eyeOD = v), min: 2, max: 10, step: 0.1 }),
    numField({ label: 'Eye hole diameter (pin + ~0.3)', cat: 'len', get: () => sp.hole, set: (v) => (sp.hole = v), min: 0.5, max: 6, step: 0.05 }),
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
  const geo = section('Mounting geometry & tabs', openState.geo,
    h('p', { class: 'note' }, 'Side view in the spring plane. Origin is the bogie hinge pin, x points toward the wheel, z points up. Defaults are measured from RC_Assembly.obj; the rear bogie is an exact mirror. Tip: drag the pins in the side view to move the tabs, or use the Mount optimizer tab.'),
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
    h('div', { class: 'btnrow' }, h('button', { type: 'button', class: 'ghost', onclick: () => {
      S.A0 = { ...DEFAULT_SUSPENSION.A0 }; S.C = { ...DEFAULT_SUSPENSION.C }; buildSidebar(); schedule(0);
    } }, 'Reset tabs to CAD')),
  );
  geo.addEventListener('toggle', remember('geo'));

  // pins
  const pins = section('Pins (paper clips)', openState.pins,
    numField({ label: 'Paper-clip wire diameter (measure it)', cat: 'len', get: () => S.pinDia, set: (v) => (S.pinDia = v), min: 0.5, max: 3, step: 0.05, title: 'Standard clips ≈ 0.8–0.9 mm, jumbo ≈ 1.2 mm' }),
    numField({ label: 'Wire yield strength', cat: 'stress', get: () => S.pinYield, set: (v) => (S.pinYield = v), min: 100, max: 2000, step: 10 }),
    numField({ label: 'Clevis tab thickness', cat: 'len', get: () => S.tabThick, set: (v) => (S.tabThick = v), min: 1, max: 15, step: 0.5 }),
    numField({ label: 'Hole in the printed tabs', cat: 'len', get: () => S.tabHole, set: (v) => (S.tabHole = v), min: 0.5, max: 4, step: 0.05 }),
    h('p', { class: 'note' }, 'The pin is checked as a simply supported beam across the clevis, with the spring eye load spread over the spring width.'),
  );
  pins.addEventListener('toggle', remember('pins'));

  sidebar.append(car, springSec, matSec, geo, pins);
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
  const u = r.usable;
  row(`At ${r.needsStop ? 'bump stop' : 'full bump'}: tension / compression (limit ${num(a.peak, 'stress')})`, `${num(u.sMaxT, 'stress')} / ${num(u.sMaxC, 'stress')} ${uL('stress')}`, cls(u.sMaxT <= a.peak * 1.001 && -u.sMaxC <= a.peakComp * 1.001, u.sMaxT <= 1.2 * a.peak));
  row('Bump stop needed', r.needsStop ? `yes, wheel ${fmt(r.zUsable, 'len', 1)} above CAD pose` : 'no (geometry limits travel)', r.needsStop ? 'warn' : 'good');
  row('Highest-stress location', locText(u));
  hdr(`Pins (paper clip ⌀${num(design.susp.pinDia, 'len')} ${uL('len')})`);
  if (r.pin) {
    row('Max spring force on the pin', fmt(r.pin.Fmax, 'force'));
    row(`Pin bending stress (yield ${num(design.susp.pinYield, 'stress')})`, `${fmt(r.pin.sigma, 'stress', units === 'mm' ? 0 : 0)} · SF ${r.pin.sf.toFixed(2)}`, cls(r.pin.sf >= 1.5, r.pin.sf >= 1));
    row('Bearing on the spring eye / tabs', `${num(r.pin.bearingEye, 'stress')} / ${num(r.pin.bearingTab, 'stress')} ${uL('stress')}`);
    row('Clearance: eye hole / tab hole', `${num(r.pin.slopEye, 'len')} / ${num(r.pin.slopTab, 'len')} ${uL('len')}`, cls(r.pin.slopEye >= 0.1 && r.pin.slopEye <= 0.6 && r.pin.slopTab <= 0.6, r.pin.slopEye >= 0.1));
  }
  hdr('Print & fit');
  const massG = (r.built.volume / 1000) * design.material.rho;
  row('Mass per spring / set of 4', `${fmt(massG, 'mass', units === 'mm' ? 2 : 3)} / ${fmt(4 * massG, 'mass', units === 'mm' ? 1 : 2)}`);
  row('Beam path length', fmt(r.built.pathLen, 'len', 1));
  row('Width / thickness', (design.spring.w / design.spring.h).toFixed(1), cls(design.spring.w / design.spring.h >= 3, design.spring.w / design.spring.h >= 2));
  row(`Clearance at static / ${r.needsStop ? 'bump stop' : 'full bump'}`, `${num(r.clearStatic?.gap, 'len', 1)} / ${num(r.clearBump?.gap, 'len', 1)} ${uL('len')}`, cls((r.clearBump?.gap ?? 0) >= 1, (r.clearBump?.gap ?? 0) >= 0));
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
    case 'stop': return r.dUsable;
    case 'bump': return dReach;
    default: return r.dMin + pose.frac * (dReach - r.dMin);
  }
}

function renderPose() {
  const r = res;
  const delta = poseDelta();
  const span = r.bump.delta - r.dMin || 1;
  $('#poseSlider').value = String(Math.round(((delta - r.dMin) / span) * 1000));
  document.querySelectorAll('[data-pose]').forEach((b) => b.classList.toggle('on', b.dataset.pose === pose.mode));
  drawSideView(delta);
  if (view3d.active) render3D();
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

function sideViewSVG(delta, { forPrint = false } = {}) {
  const r = res, S = design.susp, sp = design.spring;
  const sh = assemblyShape(design, r, delta);
  if (!sh) return '';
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
  // original CAD pin positions, for reference when tabs are moved
  const D0 = DEFAULT_SUSPENSION;
  for (const p of [D0.C, rot(D0.A0, th)]) {
    parts.push(`<path class="sv-cadpin" d="M${(-p.x - 1.4).toFixed(2)},${(-p.z).toFixed(2)}h2.8M${(-p.x).toFixed(2)},${(-p.z - 1.4).toFixed(2)}v2.8"/>`);
  }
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
  for (const [p, which] of [[S.C, 'C'], [sh.A, 'A']]) {
    parts.push(`<circle class="sv-eye" cx="${X(p)}" cy="${Y(p)}" r="${sp.eyeOD / 2}"/>`);
    parts.push(`<circle class="sv-pin" cx="${X(p)}" cy="${Y(p)}" r="${S.pinDia / 2}"/>`);
    if (!forPrint) parts.push(`<circle class="sv-drag" data-pin="${which}" cx="${X(p)}" cy="${Y(p)}" r="${sp.eyeOD / 2 + 2}"><title>Drag to move the ${which === 'C' ? 'chassis' : 'bogie'} tab</title></circle>`);
  }
  parts.push(`<circle class="sv-pin" cx="0" cy="0" r="${S.pinDia / 2 + 0.4}"/>`);
  parts.push(`<text class="sv-label" x="1.5" y="9">hinge</text>`);
  parts.push(`<text class="sv-label" x="${-S.C.x + 6}" y="${-S.deckZ - 6.5}">chassis deck</text>`);
  parts.push(`<text class="sv-label" x="${X(Wp) - 4}" y="${-Wp.z - 24.5}">wheel</text>`);
  const vb = '-112 -58 128 90';
  return `<svg viewBox="${vb}" role="img" aria-label="Side view of bogie, chassis and spring">${parts.join('')}</svg>`;
}

function drawSideView(delta) {
  const r = res;
  $('#sideview').innerHTML = sideViewSVG(delta);
  const sh = assemblyShape(design, r, delta);
  if (!sh) return;
  sideTheta = sh.theta;
  const p = r.poseAt(delta);
  $('#poseInfo').textContent = `Wheel ${fmt(p.zW, 'len', 1)} from CAD · bogie ${(sh.theta * 180 / Math.PI).toFixed(1)}° · compression ${fmt(delta, 'len', 1)} · spring ${fmt(p.F, 'force')} · wheel load ${fmt(p.Fw, 'force')} · σ ${num(p.sMaxT, 'stress')}/${num(p.sMaxC, 'stress')} ${uL('stress')} · MR ${r.kin.motionRatio(sh.theta).toFixed(3)}`;
}

// drag the spring pins (= move the tabs) in the side view
let sideTheta = 0;
let pinDrag = null;
function wirePinDrag() {
  const host = $('#sideview');
  const toWorld = (e) => {
    const svg = host.querySelector('svg');
    const pt = svg.createSVGPoint();
    pt.x = e.clientX; pt.y = e.clientY;
    const q = pt.matrixTransform(svg.getScreenCTM().inverse());
    return { x: -q.x, z: -q.y };
  };
  host.addEventListener('pointerdown', (e) => {
    const t = e.target.closest('[data-pin]');
    if (!t || !res || res.error) return;
    e.preventDefault();
    pinDrag = { which: t.dataset.pin, theta: sideTheta };
    host.classList.add('dragging');
  });
  window.addEventListener('pointermove', (e) => {
    if (!pinDrag) return;
    const w = toWorld(e);
    const snap = (v) => Math.round(v * 2) / 2;
    if (pinDrag.which === 'C') design.susp.C = { x: snap(w.x), z: snap(Math.min(w.z, design.susp.deckZ - 3)) };
    else { const b = rot(w, -pinDrag.theta); design.susp.A0 = { x: snap(b.x), z: snap(Math.max(b.z, design.susp.bogieTopZ + 3)) }; }
    const S = design.susp;
    $('#poseInfo').textContent = `Chassis pin (${S.C.x}, ${S.C.z}) · bogie pin (${S.A0.x}, ${S.A0.z}) mm — release to keep`;
    schedule(90);
  });
  window.addEventListener('pointerup', () => {
    if (!pinDrag) return;
    pinDrag = null;
    host.classList.remove('dragging');
    buildSidebar();
    schedule(0);
  });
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
Tightest bend: centreline R = ${Number.isFinite(minR) ? minR.toFixed(2) : '—'} mm (inner edge R = ${Number.isFinite(minR) ? (minR - sp.h / 2).toFixed(2) : '—'} mm), h = ${sp.h} mm → R/c = ${Number.isFinite(minR) ? (minR / (sp.h / 2)).toFixed(2) : '—'}
Winkler curved-beam factors: inside Kᵢ = ${Number.isFinite(kf.ki) ? kf.ki.toFixed(2) : '∞ (R < h/2)'}, outside Kₒ = ${kf.ko.toFixed(2)}</div>
<p>When the spring is compressed (pins pushed together), every bend closes: the outside of the bend is in tension and the inside in compression, and the inside stress is raised by Kᵢ. This is why V1 cracked: its R.063 (1.6 mm) inner radius on a 2 mm beam gives Kᵢ ≈ 1.3, on top of a bend that was already overstressed. In PLA, cracks start on the tension (outside) face. Aim for an inner radius of at least the thickness.</p></div>
<div class="step"><h2>8 · Wheel rate and ride frequency</h2>
<div class="eq">k_wheel = k·MR² = ${r.lin.k.toFixed(3)} × ${MR.toFixed(3)}² = ${kw.toFixed(4)} N/mm
f = (1/2π)·√(k_wheel / m_corner) = (1/2π)·√(${(kw * 1000).toFixed(1)} N/m / ${(L.design / G).toFixed(4)} kg) = ${fn.toFixed(1)} Hz</div>
<p>Static sag at the wheel ≈ W/k_wheel = ${(L.design / kw).toFixed(1)} mm (linear). Most RC cars ride at about 2–5 Hz. A higher number means a stiffer ride.</p></div>
<div class="step"><h2>9 · Allowable stresses used</h2>
<div class="eq">${M.label}, printed ${D.orientation === 'flat' ? 'flat (stress runs along the perimeters)' : 'on edge (stress crosses layer lines)'}: σ_ref = ${a.sRef} MPa
creep / static = ${(M.fSustain * 100).toFixed(0)}% → ${a.sustain.toFixed(1)} MPa     peak / bump = ${(M.fPeak * 100).toFixed(0)}% → ${a.peak.toFixed(1)} MPa (compression ×1.2)</div></div>
${r.pin ? `<div class="step"><h2>10 · Paper-clip pin bending</h2>
<div class="eq">Span between tab centres  L = clevis gap + tab thickness = ${D.susp.clevisGap} + ${D.susp.tabThick} = ${r.pin.span.toFixed(1)} mm
Load F = ${r.pin.Fmax.toFixed(2)} N (largest spring force up to the bump stop), spread over the eye width b = ${Math.min(sp.w, D.susp.clevisGap)} mm
M = F/4 · (L − b/2) = ${r.pin.M.toFixed(2)} N·mm
σ = 32·M / (π·d³) = 32 × ${r.pin.M.toFixed(2)} / (π × ${D.susp.pinDia}³) = ${r.pin.sigma.toFixed(0)} MPa   vs yield ≈ ${D.susp.pinYield} MPa → SF ${r.pin.sf.toFixed(2)}
Bearing on the spring eye  F/(d·w) = ${r.pin.bearingEye.toFixed(2)} MPa    on the two tabs  F/(2·d·t) = ${r.pin.bearingTab.toFixed(2)} MPa</div>
<p>A thin wire pin is weak in bending: the stress goes with 1/d³, so a 1.2 mm jumbo clip is about 2.4× stronger than a 0.9 mm one. Two wires side by side double the strength. A bent pin is not dangerous, but the spring then sits crooked in the clevis.</p></div>` : ''}`;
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


// ------------------------------------------------------------------ mount optimizer
let mountResults = null;
function renderMountsForm() {
  const R = design.mountRanges;
  const rows = [['Cx', 'Chassis pin x'], ['Cz', 'Chassis pin z'], ['Ax', 'Bogie pin x'], ['Az', 'Bogie pin z']];
  $('#mountForm').innerHTML = `<table class="rangetable"><thead><tr><th class="l">Search range (${uL('len')})</th><th>from</th><th>to</th><th>step</th></tr></thead><tbody>${rows.map(([k, l]) =>
    `<tr><td class="l">${l}</td>${[0, 1, 2].map((i) => `<td><input type="number" step="any" data-range="${k}" data-i="${i}" value="${+toD(R[k][i], 'len').toFixed(3)}"></td>`).join('')}</tr>`).join('')}</tbody></table>`;
}

function mountSketch(g) {
  const S = design.susp, D0 = DEFAULT_SUSPENSION;
  const X = (x) => (-x).toFixed(1), Y = (z) => (-z).toFixed(1);
  return `<svg class="msk" viewBox="-95 -50 106 62" aria-hidden="true">
<line x1="${X(-5)}" y1="${Y(0)}" x2="${X(87)}" y2="${Y(0)}" class="msk-b"/><line x1="${X(-8)}" y1="${Y(S.deckZ)}" x2="${X(90)}" y2="${Y(S.deckZ)}" class="msk-c"/>
<circle cx="0" cy="0" r="1.6" class="msk-h"/>
<path d="M${X(D0.C.x) - 2},${Y(D0.C.z)}h4M${X(D0.C.x)},${Y(D0.C.z) - 2}v4M${X(D0.A0.x) - 2},${Y(D0.A0.z)}h4M${X(D0.A0.x)},${Y(D0.A0.z) - 2}v4" class="msk-o"/>
<line x1="${X(g.C.x)}" y1="${Y(g.C.z)}" x2="${X(g.A0.x)}" y2="${Y(g.A0.z)}" class="msk-s"/>
<circle cx="${X(g.C.x)}" cy="${Y(g.C.z)}" r="2.2" class="msk-p"/><circle cx="${X(g.A0.x)}" cy="${Y(g.A0.z)}" r="2.2" class="msk-p"/></svg>`;
}

async function doMounts() {
  const btn = $('#runMounts'), pr = $('#mProgress');
  btn.disabled = true; pr.hidden = false; pr.value = 0;
  try {
    mountResults = await runMounts(structuredClone(design), design.mountRanges, { onProgress: (f) => { pr.value = f; } });
    renderMounts();
  } catch (e) { console.error(e); toast('Mount search failed: ' + e.message); }
  btn.disabled = false; pr.hidden = true;
}

function renderMounts() {
  const out = mountResults;
  if (!out) return;
  const rows = [...(out.current ? [out.current] : []), ...out.leaders];
  $('#mSummary').textContent = `${out.count} tab positions tried, ${out.feasible} feasible (room for a spring, tabs clear each other through the travel, spring compresses on bump). The ${out.leaders.length} best were each given a spring from a quick explorer run and re-checked with the full solver.`;
  const head = `<tr><th class="l">#</th><th class="l">Layout</th><th>Chassis pin</th><th>Bogie pin</th><th>Pin dist.</th><th>MR</th><th>Over-centre</th><th>Capacity (ideal)</th><th class="l">Best spring</th><th>Sag</th><th>Usable bump</th><th>Capacity</th><th class="l">Issues</th><th></th></tr>`;
  const body = rows.map((g, i) => {
    const nl = g.best?.nl;
    const use = nl && Number.isFinite(nl.zLim) ? nl.zLim - (nl.ride ?? 0) : NaN;
    return `<tr class="${g.isCurrent ? 'current' : ''}"><td class="l">${g.isCurrent ? 'now' : i + (out.current ? 0 : 1)}</td><td class="l">${mountSketch(g)}</td>
<td>${num(g.C.x, 'len', 1)}, ${num(g.C.z, 'len', 1)}</td><td>${num(g.A0.x, 'len', 1)}, ${num(g.A0.z, 'len', 1)}</td><td>${num(g.Lcad, 'len', 1)}</td>
<td>${g.mr.toFixed(2)}</td><td>${num(g.toggle, 'len', 1)}</td><td class="${cls(g.cap >= 3, g.cap >= 2)}">${g.cap.toFixed(1)}×</td>
<td class="l">${g.spring ? `<span class="spr">${thumb(g.spring)}<span>${describe(g.spring)} · h ${num(g.spring.h, 'len', 1)}</span></span>` : '—'}</td>
<td>${nl?.sag != null ? (nl.sag * 100).toFixed(0) + '%' : ''}</td><td>${num(use, 'len', 1)}</td>
<td class="${cls((nl?.capacity ?? 0) >= 3, (nl?.capacity ?? 0) >= 2)}">${nl?.capacity ? nl.capacity.toFixed(1) + '×' : ''}</td>
<td class="l ${nl ? (nl.nBad ? 'bad' : nl.flags?.length ? 'warn' : 'good') : ''}" title="${nl?.flags ? escapeHtml(nl.flags.join('\n')) : ''}">${nl ? (nl.nBad ? nl.nBad + ' problem(s)' : nl.flags?.length ? nl.flags.length + ' warning(s)' : 'ok') : ''}</td>
<td>${g.isCurrent ? '' : `<button type="button" data-apply="${i - (out.current ? 1 : 0)}">Apply</button>`}</td></tr>`;
  }).join('');
  $('#mTable').innerHTML = `<thead>${head}</thead><tbody>${body}</tbody>`;
}

function applyMount(i) {
  const g = mountResults.leaders[i];
  design.susp.C = { ...g.C }; design.susp.A0 = { ...g.A0 };
  if (g.spring) design.spring = { ...design.spring, ...structuredClone(g.spring) };
  buildSidebar(); setTab('design'); pose.mode = 'static'; schedule(0);
  toast(`Tabs moved: chassis pin (${g.C.x}, ${g.C.z}), bogie pin (${g.A0.x}, ${g.A0.z}) mm`);
}

// ------------------------------------------------------------------ calibration
let calibResult = null;
function renderCalibForm() {
  const c = design.calib;
  $('#calMode').value = c.mode;
  $('#calHanger').value = c.hangerG ?? 0;
  $('#calBreak').value = c.breakG ?? '';
  if ($('#calRows').value !== c.text) $('#calRows').value = c.text || '';
}

function doCalibrate() {
  const c = design.calib;
  try {
    calibResult = calibrate(design, c);
    renderCalib();
  } catch (e) { calibResult = null; $('#calOut').innerHTML = `<p class="bad">${escapeHtml(e.message)}</p>`; $('#calChart').innerHTML = ''; }
}

function renderCalib() {
  const r = calibResult;
  if (!r) return;
  const C = COLORS();
  const st = r.strength;
  $('#calOut').innerHTML = `<div class="results">
<div class="k">Fitted elastic modulus E</div><div class="v">${fmt(r.E, 'mod')} <span class="muted">(was ${fmt(r.E0, 'mod')}, ×${r.alpha.toFixed(2)})</span></div>
<div class="k">Fit quality R² / RMS error</div><div class="v ${cls(r.r2 >= 0.97, r.r2 >= 0.9)}">${r.r2.toFixed(3)} / ${fmt(r.rms, 'len', 3)}</div>
<div class="k">Measured stiffness (secant)</div><div class="v">${fmt(r.kMeas, 'k')}</div>
<div class="k">Model stiffness after fit (linear)</div><div class="v">${fmt(r.kModel, 'k')}</div>
${st ? (st.error ? `<div class="k">Strength from the break load</div><div class="v warn">${escapeHtml(st.error)}</div>` : `<div class="k">Peak tensile stress at the break load (${fmt(st.F, 'force')})</div><div class="v">${fmt(st.sigma, 'stress')}</div>`) : ''}
</div>
<p class="note">${r.r2 < 0.9 ? 'The fit is poor: check that the spring in the Designer matches the printed one (shape, free length, thickness, bend radius), and that the readings are consistent. ' : ''}A ratio far from 1 is normal for printed parts: under-extrusion, wall count and layer bonding all change the effective modulus.</p>
<div class="btnrow"><button type="button" id="calApply">Use these values (Custom material)</button></div>`;
  // chart: load above the first reading vs displacement from it
  const d0 = r.d0;
  const curveCal = r.curve.filter((p) => p.F >= r.Fref).map((p) => ({ x: p.delta - d0, y: p.F - r.Fref }));
  const d0o = (() => { const c = r.curve; for (let i = 1; i < c.length; i++) if (c[i].F0 >= r.Fref) { const t = (r.Fref - c[i - 1].F0) / (c[i].F0 - c[i - 1].F0 || 1); return c[i - 1].delta + t * (c[i].delta - c[i - 1].delta); } return 0; })();
  const curveOrig = r.curve.filter((p) => p.F0 >= r.Fref).map((p) => ({ x: p.delta - d0o, y: p.F0 - r.Fref }));
  const xMax = Math.max(...r.points.map((p) => p.delta)) * 1.3;
  const clip = (arr) => arr.filter((p) => p.x <= xMax);
  lineChart($('#calChart'), {
    xLabel: `${design.calib.mode === 'tension' ? 'Extension' : 'Compression'} from first reading (${uL('len')})`, yLabel: `Added load (${uL('force')})`,
    series: [
      { x: clip(curveCal).map((p) => toD(p.x, 'len')), y: clip(curveCal).map((p) => toD(p.y, 'force')), color: C.s1, label: `Model, fitted E = ${fmt(r.E, 'mod')}` },
      { x: clip(curveOrig).map((p) => toD(p.x, 'len')), y: clip(curveOrig).map((p) => toD(p.y, 'force')), color: C.muted, dash: true, label: `Model, E = ${fmt(r.E0, 'mod')}` },
    ],
    markers: r.points.map((p) => ({ x: toD(p.delta, 'len'), y: toD(p.F, 'force'), color: C.s2 })),
    xMin: 0,
  });
}

function applyCalib() {
  const r = calibResult;
  if (!r) return;
  const base = design.material;
  const m = { ...base, label: `${base.label.replace(/^Calibrated /, '')} (calibrated)`, E: Math.round(r.E) };
  if (r.strength && !r.strength.error) {
    const k = r.strength.sigma / base.sUlt;
    m.sUlt = +r.strength.sigma.toFixed(1); m.sUltZ = +(base.sUltZ * k).toFixed(1);
  }
  m.notes = `Calibrated from a ${design.calib.mode} test on ${new Date().toLocaleDateString()} (E ×${r.alpha.toFixed(2)}${r.strength && !r.strength.error ? ', strength from the break load' : ''}). ${MATERIALS[design.materialName]?.notes ?? ''}`;
  design.materialName = 'Custom';
  design.material = m;
  buildSidebar(); schedule(0);
  toast('Material updated from the test');
}

// ------------------------------------------------------------------ 3D view
const view3d = { active: false, viewer: null, mode: 'assembly' };
function render3D() {
  if (!res || res.error) return;
  const cv = $('#canvas3d');
  if (!view3d.viewer) view3d.viewer = createViewer(cv);
  try {
    const { ratio } = stressRatioAt(poseDelta());
    const col = stressColor(Math.max(...ratio, 0));
    const scene = buildScene(design, res, poseDelta(), { mode: view3d.mode, stressColor: col });
    view3d.viewer.setScene(scene);
    $('#v3dMsg').textContent = `Pose: ${pose.mode === 'custom' ? 'slider' : pose.mode} · wheel ${fmt(res.poseAt(poseDelta()).zW, 'len', 1)} from CAD. Spring colour = highest stress ÷ allowable. Drag to orbit, shift-drag to pan, scroll to zoom, double-click to reset.`;
  } catch (e) { $('#v3dMsg').textContent = '3D view unavailable: ' + e.message; }
}

// ------------------------------------------------------------------ report / data exports
function doReport() {
  if (!res || res.error) { toast('Fix the design errors first'); return; }
  const sd = res.staticDesign;
  let view = null;
  try {
    if (!view3d.viewer) { view3d.viewer = createViewer($('#canvas3d')); }
    const prevMode = view3d.mode;
    view3d.mode = 'assembly';
    setTab('3d'); render3D();
    view = $('#canvas3d').toDataURL('image/png');
    view3d.mode = prevMode;
  } catch { view = null; }
  setTab('design');
  const charts = [['Spring force vs compression', '#ch1'], ['Wheel load vs wheel travel', '#ch2'], ['Peak stress vs wheel travel', '#ch3'], ['Motion ratio vs wheel travel', '#ch4']].map(([title, id]) => ({ title, html: $(id).innerHTML }));
  $('#report').innerHTML = reportHTML(design, res, {
    sideStatic: sideViewSVG(sd?.delta ?? res.dMin, { forPrint: true }),
    sideBump: sideViewSVG(res.dUsable, { forPrint: true }),
    charts, calcHtml: $('#calc').innerHTML, view3d: view,
  });
  setTimeout(() => window.print(), 100);
}

// ------------------------------------------------------------------ help
function renderHelp() {
  $('#help').innerHTML = `
<h2>Workflow</h2>
<ol>
<li><b>Set the car mass</b> with the slider once you have weighed the complete car (battery, motors, board, chassis, bogies, wheels, shell). Set the front/rear split if it is not balanced.</li>
<li><b>Place the tabs.</b> Run the <b>Mount optimizer</b> to search for better chassis and bogie tab positions, or drag the pins in the side view. Tab position sets the motion ratio and the <i>bump capacity</i>, which matter more than the spring itself.</li>
<li><b>Pick a spring</b> or run the <b>Explorer</b>, then press <b>Fit free length to ride height</b> so the car sits at the CAD ride height under its own weight.</li>
<li>Check the side view at <b>Static</b> and <b>Bump stop</b>, and the 3D view. The spring is coloured by stress divided by the allowable. Read the checks list. If a bump stop is needed, add a printed block that stops the bogie at the height shown.</li>
<li><b>Export</b> the DXF (to edit in CAD) or the STL (to print directly), and use the PDF report or CSV for your biweekly reports. Model bend radii as the <b>inner edge</b> fillet, the same convention the tool uses.</li>
<li><b>Calibrate:</b> print the spring flat, run a hanging-weight test, and enter the readings on the Calibrate tab. That replaces the textbook PLA stiffness (and, with a break load, the strength) with your printer's real values.</li>
</ol>
<h2>Paper-clip pins</h2>
<p>Each pin is a straightened paper clip, checked as a beam spanning the clevis from tab centre to tab centre, with the spring eye load spread over the spring width. Measure your clip wire with calipers: standard clips are about 0.8–0.9 mm, jumbo clips about 1.2 mm. Bending strength goes with d³, so a jumbo clip is about 2.4× stronger. Size holes at wire + 0.3 mm. The CAD tab holes are 1.5 mm, which is loose on a 0.9 mm clip.</p>
<h2>What the model does</h2>
<p>The spring is a planar beam pinned at both eyes, so it can only carry force along the line between its pins (a two-force member). It is solved with a 2D co-rotational Euler–Bernoulli beam finite-element model under displacement control, so large deflections, stiffening and snap-through are captured. Stresses in the bends use Winkler curved-beam theory. The bogie is a rigid swing arm about its hinge. Wheel load comes from virtual work: F_spring·dL = F_wheel·dz. Bump travel ends at the first hard contact (motor mount or a tab against the deck, a chassis tab against the bogie), at the over-centre point, or where the spring reaches its stress limit (the tool assumes you fit a bump stop there).</p>
<p>The mount optimizer sweeps both pins over a grid. It sizes an ideal linear spring for each layout to compare motion ratio, over-centre margin and bump capacity, then designs a real spring for the best layouts. Calibration fits E exactly, because every force in the model scales with E at a fixed displacement, even at large deflection. The STL is built from the same beam model as a watertight solid.</p>
<p>The test suite checks the solver against closed-form results (Castigliano V-spring, semicircular ring, clamped diamond, Shigley's Winkler factors, a finite-difference tangent check), checks that the STL solids are watertight, and checks that calibration recovers a known E.</p>
<h2>Assumptions & limits</h2>
<ul>
<li>Material values are typical numbers for printed PLA/PETG until you calibrate them.</li>
<li>Creep and fatigue are handled with simple allowable fractions of strength. They are not modelled over time.</li>
<li>The model is in-plane only. Out-of-plane twisting is flagged by the width/thickness ratio.</li>
<li>The eyes are treated as rigid points at the pin centres. Pin friction and slop are ignored.</li>
<li>Clearance checks use simplified keep-out planes (deck underside, bogie top, tub wall). Tab-to-tab clashes are checked in the mount optimizer.</li>
<li>The wheel load is vertical at the kingpin x position. Driving and braking forces are ignored.</li>
</ul>
<h2>Why V1 cracked</h2>
<p>Load the <b>V1 spring (as printed)</b> preset. It is a 2 mm beam with an R.063 (1.6 mm) inner bend radius, so the stress inside the bend is raised by about 1.3× (Winkler). Its free pin distance is 47.2 mm, but the pins are only 41.0 mm apart at the CAD pose, so installing it at that pose squeezes it about 6 mm before the car's weight is even on it. With the weight on top, the bend is above both the PLA creep and peak allowables. It is also soft enough that the car sinks most of the way to the over-centre point.</p>`;
}

// ------------------------------------------------------------------ misc UI
function setTab(t) {
  document.querySelectorAll('.tabs button').forEach((b) => b.classList.toggle('on', b.dataset.tab === t));
  document.querySelectorAll('.tab').forEach((s) => s.classList.toggle('on', s.id === 'tab-' + t));
  view3d.active = t === '3d';
  if (view3d.active) requestAnimationFrame(render3D);
  if (t === 'mounts') renderMountsForm();
  if (t === 'calib') renderCalibForm();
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
  if (kind === 'csv') download(fileBase() + '.csv', toCSV(design, res), 'text/csv');
  if (kind === 'report') doReport();
  if (kind === 'stl') {
    try {
      const m = springSolid(design.spring, res.built);
      const st = meshStats(m);
      download(fileBase() + '.stl', toBinarySTL(m, fileBase()), 'model/stl');
      toast(st.nonManifoldEdges ? `STL saved, but it has ${st.nonManifoldEdges} open edges` : `STL saved: watertight, ${(st.volume / 1000).toFixed(2)} cm³`);
    } catch (e) { toast('STL export failed: ' + e.message); }
  }
}

function wire() {
  document.querySelectorAll('[data-units]').forEach((b) => b.addEventListener('click', () => {
    units = b.dataset.units;
    document.querySelectorAll('[data-units]').forEach((x) => x.classList.toggle('on', x === b));
    try { localStorage.setItem('rcspring.units', units); } catch { /* ignore */ }
    buildSidebar(); renderAll(); renderExplorer(); renderMounts(); renderMountsForm(); renderCalib();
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
  document.querySelectorAll('[data-pose]').forEach((b) => b.addEventListener('click', () => { pose.mode = b.dataset.pose; if (res && !res.error) renderPose(); }));
  $('#poseSlider').addEventListener('input', (e) => {
    if (!res || res.error) return;
    pose.mode = 'custom'; pose.frac = +e.target.value / 1000;
    document.querySelectorAll('[data-pose]').forEach((b) => b.classList.remove('on'));
    drawSideView(poseDelta());
    if (view3d.active) render3D();
  });
  $('#runExplore').addEventListener('click', doExplore);
  $('#runMounts').addEventListener('click', doMounts);
  $('#mTable').addEventListener('click', (e) => { const b = e.target.closest('[data-apply]'); if (b) applyMount(+b.dataset.apply); });
  $('#mountForm').addEventListener('input', (e) => {
    const t = e.target.closest('[data-range]');
    if (!t) return;
    const v = parseFloat(t.value);
    if (Number.isFinite(v)) { design.mountRanges[t.dataset.range][+t.dataset.i] = fromD(v, 'len'); save(); }
  });
  for (const [id, key, numeric] of [['#calMode', 'mode', false], ['#calHanger', 'hangerG', true], ['#calBreak', 'breakG', true], ['#calRows', 'text', false]]) {
    $(id).addEventListener('input', (e) => { design.calib[key] = numeric ? (e.target.value === '' ? null : +e.target.value) : e.target.value; save(); });
  }
  $('#calRun').addEventListener('click', doCalibrate);
  $('#calOut').addEventListener('click', (e) => { if (e.target.id === 'calApply') applyCalib(); });
  $('#calExample').addEventListener('click', () => {
    try {
      const ex = exampleReadings(design, { mode: design.calib.mode });
      design.calib.text = ex.text; design.calib.hangerG = ex.hangerG;
      renderCalibForm(); save();
      toast('Example readings generated for this spring with E at 85% of nominal');
    } catch (e) { toast(e.message); }
  });
  document.querySelectorAll('[data-v3d]').forEach((b) => b.addEventListener('click', () => {
    if (b.dataset.v3d === 'reset') { view3d.viewer?.reset(); return; }
    if (b.dataset.v3d === 'stl') { doExport('stl'); return; }
    view3d.mode = b.dataset.v3d;
    document.querySelectorAll('[data-v3d=assembly],[data-v3d=spring]').forEach((x) => x.classList.toggle('on', x === b));
    render3D();
  }));
  window.addEventListener('resize', () => { if (view3d.active) view3d.viewer?.render(); });
  window.addEventListener('afterprint', () => { $('#report').innerHTML = ''; });
  wirePinDrag();
  $('#exTable').addEventListener('click', (e) => { const b = e.target.closest('[data-load]'); if (b) loadCandidate(+b.dataset.load); });
  matchMedia('(prefers-color-scheme: dark)').addEventListener?.('change', () => res && !res.error && renderCharts());
}

try { const u = localStorage.getItem('rcspring.units'); if (u === 'in' || u === 'mm') units = u; } catch { /* ignore */ }
document.querySelectorAll('[data-units]').forEach((x) => x.classList.toggle('on', x.dataset.units === units));
wire();
buildSidebar();
renderHelp();
run();
