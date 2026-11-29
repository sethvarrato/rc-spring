// materials.js — FDM material data (rough initial values; edit them in the UI, or
// replace them with calibrated values from your own test prints).
//
// E            flexural/tensile modulus of the printed part, along the extrusion lines (MPa)
// sUlt         ultimate tensile strength along the extrusion lines (MPa)
// sUltZ        strength across layer lines (MPa) — used when printed on edge
// fSustain     fraction of strength allowed for a constant load held for a long time (creep)
// fPeak        fraction of strength allowed at full bump (a stress hit occasionally)
// fFatigue     fraction of strength allowed for repeated cycling (~1e5 cycles)
// rho          density (g/cm^3)
// Tg           glass transition temperature (°C)

export const MATERIALS = {
  PLA: {
    label: 'PLA',
    E: 3000, sUlt: 50, sUltZ: 30, fSustain: 0.25, fPeak: 0.5, fFatigue: 0.3, rho: 1.24, Tg: 58,
    notes: 'Stiff and easy to print, but brittle and notch-sensitive. Creeps under a constant load and softens fast above about 45 °C (a hot car or direct sun). Keep the stress from the parked car low, and generously round the inside of every bend.',
  },
  PETG: {
    label: 'PETG',
    E: 2000, sUlt: 48, sUltZ: 32, fSustain: 0.25, fPeak: 0.6, fFatigue: 0.35, rho: 1.27, Tg: 80,
    notes: 'Less stiff than PLA, but much tougher, more tolerant of fatigue and notches, and better with heat. Bends rather than snapping. Needs a thicker section than PLA for the same stiffness.',
  },
  Custom: {
    label: 'Custom / calibrated',
    E: 2500, sUlt: 45, sUltZ: 28, fSustain: 0.25, fPeak: 0.5, fFatigue: 0.3, rho: 1.24, Tg: 60,
    notes: 'Enter values from your own test coupons, or use the values back-calculated from a hanging-weight test.',
  },
};

export function allowables(mat, orientation) {
  const s = orientation === 'edge' ? mat.sUltZ : mat.sUlt;
  return {
    sRef: s,
    sustain: s * mat.fSustain,
    peak: s * mat.fPeak,
    fatigue: s * mat.fFatigue,
    // compression in polymers is typically ~1.2–1.5x tension; use a conservative 1.2x
    peakComp: s * mat.fPeak * 1.2,
  };
}
