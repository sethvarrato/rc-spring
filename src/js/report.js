// report.js — CSV export and a printable (Save as PDF) design report.
import { SHAPES } from './shapes.js';

const csvCell = (v) => {
  const s = v == null ? '' : typeof v === 'number' ? (Number.isFinite(v) ? String(+v.toPrecision(6)) : '') : String(v);
  return /[",\n]/.test(s) ? `"${s.replace(/"/g, '""')}"` : s;
};
const row = (...c) => c.map(csvCell).join(',');

export function summaryRows(design, res) {
  const sp = design.spring, S = design.susp, M = design.material, sd = res.staticDesign, a = res.allow;
  const R = [];
  const add = (sec, k, v, u = '') => R.push([sec, k, v, u]);
  add('Car', 'Mass', design.car.mass_g, 'g');
  add('Car', 'Front axle share', design.car.frontPct, '%');
  add('Car', 'Target sag', design.car.sagTarget, '%');
  add('Car', 'Target ride vs CAD (+ lower)', design.car.targetRide, 'mm');
  add('Geometry', 'Bogie spring pin (x, z)', `${S.A0.x}, ${S.A0.z}`, 'mm');
  add('Geometry', 'Chassis spring pin (x, z)', `${S.C.x}, ${S.C.z}`, 'mm');
  add('Geometry', 'Wheel x', S.W.x, 'mm');
  add('Geometry', 'Pin (paper clip) diameter', S.pinDia, 'mm');
  add('Spring', 'Shape', SHAPES[sp.type].label);
  for (const p of SHAPES[sp.type].params) add('Spring', p.label, sp.params[p.key], p.unit);
  if (sp.type === 'custom') add('Spring', 'Points', sp.customPoints.replace(/\n/g, '; '));
  add('Spring', 'Thickness h', sp.h, 'mm');
  add('Spring', 'Taper', sp.taper ? `yes (min ${sp.hMin} mm)` : 'no');
  add('Spring', `Bend radius (${sp.Rref === 'center' ? 'centreline' : 'inner edge'})`, sp.R, 'mm');
  add('Spring', 'Width', sp.w, 'mm');
  add('Spring', 'Eye OD / hole', `${sp.eyeOD} / ${sp.hole}`, 'mm');
  add('Material', 'Material', M.label);
  add('Material', 'E', M.E, 'MPa');
  add('Material', 'Strength (orientation)', a.sRef, 'MPa');
  add('Material', 'Creep / peak allowable', `${a.sustain.toFixed(1)} / ${a.peak.toFixed(1)}`, 'MPa');
  add('Results', 'Free pin distance Lc', res.Lc, 'mm');
  add('Results', 'Pin distance at CAD pose', res.Lcad, 'mm');
  add('Results', 'Linear spring rate', res.lin.k, 'N/mm');
  add('Results', 'Load per spring front / rear', `${res.loads.front.toFixed(3)} / ${res.loads.rear.toFixed(3)}`, 'N');
  add('Results', 'Static wheel position vs CAD', sd?.zW, 'mm');
  add('Results', 'Sag', sd ? res.sag * 100 : null, '%');
  add('Results', 'Droop travel', sd ? sd.zW - res.zDroop : null, 'mm');
  add('Results', 'Usable bump travel', sd ? res.zUsable - sd.zW : null, 'mm');
  add('Results', 'Bump stop needed', res.needsStop ? `yes, at ${res.zUsable.toFixed(1)} mm from CAD pose` : 'no');
  add('Results', 'Bump capacity', res.bumpCapacity, '× static');
  add('Results', 'Wheel rate at static', res.wheelRate, 'N/mm');
  add('Results', 'Natural frequency', res.natFreq, 'Hz');
  add('Results', 'Motion ratio at CAD', res.mrCad);
  add('Results', 'Static stress tension / compression', sd ? `${sd.sMaxT.toFixed(1)} / ${sd.sMaxC.toFixed(1)}` : '', 'MPa');
  add('Results', 'Stress at bump stop tension / compression', `${res.usable.sMaxT.toFixed(1)} / ${res.usable.sMaxC.toFixed(1)}`, 'MPa');
  add('Results', 'Pin bending stress at bump stop', res.pin?.sigma, 'MPa');
  add('Results', 'Mass per spring', (res.built.volume / 1000) * M.rho, 'g');
  return R;
}

export function toCSV(design, res) {
  const lines = [row('Compliant spring design', new Date().toISOString().slice(0, 10))];
  lines.push('', row('Section', 'Item', 'Value', 'Unit'));
  for (const r of summaryRows(design, res)) lines.push(row(...r));
  lines.push('', row('Check', 'Message'));
  for (const f of res.flags) lines.push(row(f.level, f.msg));
  lines.push('', row('Spring curve'));
  lines.push(row('chord_compression_mm', 'spring_force_N', 'wheel_travel_from_CAD_mm', 'wheel_load_N', 'max_tension_MPa', 'max_compression_MPa', 'bogie_angle_deg'));
  for (const p of res.pathAll) {
    const q = res.poseAt(p.delta);
    lines.push(row(p.delta, p.F, q.zW, q.Fw, p.sMaxT, p.sMaxC, (q.theta * 180) / Math.PI));
  }
  return lines.join('\r\n') + '\r\n';
}

const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));

// parts: { sideStatic, sideBump, charts: [{title, html}], calcHtml, view3d (dataURL|null) }
export function reportHTML(design, res, parts) {
  const rows = summaryRows(design, res);
  const fmt = (v) => (typeof v === 'number' ? (Number.isFinite(v) ? (+v.toPrecision(4)).toString() : '—') : esc(v ?? '—'));
  const sections = [...new Set(rows.map((r) => r[0]))];
  const tables = sections.map((s) => `<h3>${s}</h3><table>${rows.filter((r) => r[0] === s).map((r) => `<tr><td>${esc(r[1])}</td><td>${fmt(r[2])} ${esc(r[3])}</td></tr>`).join('')}</table>`).join('');
  const flags = res.flags.map((f) => `<li class="${f.level}"><b>${f.level.toUpperCase()}</b> ${esc(f.msg)}</li>`).join('');
  return `
<header class="rp-head"><h1>Compliant suspension spring — design report</h1>
<p>Team 23 RC car · ${new Date().toLocaleDateString()} · ${esc(SHAPES[design.spring.type].label)}, ${esc(design.material.label)}</p></header>
<section class="rp-grid">
  <div><h2>Side view — static</h2>${parts.sideStatic}</div>
  <div><h2>Side view — at bump stop</h2>${parts.sideBump}</div>
</section>
${parts.view3d ? `<section><h2>3D view</h2><img class="rp-3d" src="${parts.view3d}" alt="3D view"></section>` : ''}
<section class="rp-cols">${tables}</section>
<section><h2>Checks</h2><ul class="rp-flags">${flags}</ul></section>
<section class="rp-charts">${parts.charts.map((c) => `<div><h3>${esc(c.title)}</h3>${c.html}</div>`).join('')}</section>
<section class="rp-calc">${parts.calcHtml}</section>
<p class="rp-foot">Generated by the Compliant Spring Designer. Material properties are typical values unless calibrated; validate with test prints.</p>`;
}
