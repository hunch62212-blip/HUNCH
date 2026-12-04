// Strength checks for the belly carry and the load path. Rule (docs/changes/BELLY_CARRY.md): capacity >= 2 x the
// static load (SF >= 2). tests/fast/params.test.ts fails the build if any check is below its required factor.
import { assumed, cited, derived } from './types.ts';
import { CARGO_TYPES } from './cargo.ts';
import { D, G, L } from './vehicle.ts';
import { MASS_BASE } from './mass.ts';

export const MATERIALS = {
  al7075Yield: cited(503e6, 'Pa', 'MMPDS 7075-T6 plate, A-basis'),
  al7075E: cited(71.7e9, 'Pa', 'MMPDS 7075-T6'),
  ph17Yield: cited(1000e6, 'Pa', 'ASTM A564 17-4PH H1025'),
  tyreRating: assumed(12000, 'N', 'hoop tyre rated radial load'),
  protoDetentN: cited(60, 'N', 'V1 BELLY_CARRY protoMm.detentN (per pin)'),
  protoModuleKg: cited(2.0, 'kg', 'docs/changes/BELLY_CARRY.md hand calculation'),
  protoScrewN: assumed(200, 'N', 'T8x2 lead screw working axial load'),
  crossbeamSpan: assumed(4.7, 'm', 'deck crossbeam span between side frames'),
  crossbeamBox: assumed([0.3, 0.3, 0.008] as const, 'm', 'crossbeam box b, h, wall (7075-T6)'),
  rockerBox: assumed([0.2, 0.25, 0.006] as const, 'm', 'rocker beam box b, h, wall (7075-T6)'),
  columnBox: assumed([0.15, 0.15, 0.006] as const, 'm', 'side-frame post box (7075-T6)'),
  columnLength: assumed(2.5, 'm', 'side-frame post length (cantilever, K = 2)'),
  holdSlope: assumed(20, 'deg', 'parking-brake hold case slope'),
} as const;

export interface StrengthCheck {
  readonly id: string; readonly item: string; readonly loadCase: string; readonly load: number; readonly capacity: number;
  readonly unit: string; readonly sf: number; readonly required: number;
}

const boxS = (b: number, h: number, t: number): number => {
  const I = (b * h ** 3 - (b - 2 * t) * (h - 2 * t) ** 3) / 12;
  return I / (h / 2);
};
const boxI = (b: number, h: number, t: number): number => (b * h ** 3 - (b - 2 * t) * (h - 2 * t) ** 3) / 12;

export function strengthChecks(gMoon = 1.62, gEarth = 9.80665): StrengthCheck[] {
  const M = MATERIALS;
  const Wmod = CARGO_TYPES.cyl40!.mass * gMoon;
  const Wtot = (MASS_BASE.mass + CARGO_TYPES.cyl40!.mass) * gMoon;
  const pinA = Math.PI / 4 * L.pinDia ** 2;
  const cb = M.crossbeamBox.value, rk = M.rockerBox.value, col = M.columnBox.value;
  const sy = M.al7075Yield.value;
  const out: StrengthCheck[] = [];
  const add = (id: string, item: string, loadCase: string, load: number, capacity: number, unit: string, required = 2): void => {
    out.push({ id, item, loadCase, load, capacity, unit, sf: capacity / load, required });
  };
  add('pin_shear', 'belly pins (2, 17-4PH)', '40-ft module static, Moon', Wmod, 2 * pinA * 0.577 * M.ph17Yield.value, 'N');
  add('detent', 'pin ball detents (2)', '40-ft module static, Moon', Wmod, 2 * L.detentHoldN, 'N');
  add('screws', 'lift roller screws (4)', '40-ft module static, Moon', Wmod, L.screws * L.screwRatingN, 'N');
  add('crossbeam', 'deck crossbeam (7075 box)', 'one pin load at mid-span', (Wmod / 2) * M.crossbeamSpan.value / 4,
    boxS(cb[0], cb[1], cb[2]) * sy, 'N m');
  add('rocker', 'rocker beam at the pivot (7075 box)', 'loaded wheel load x front lever', (Wtot / 6) * Math.abs(G.xFront - G.rockerPivotX),
    boxS(rk[0], rk[1], rk[2]) * sy, 'N m');
  add('tyre', 'hoop tyre', 'loaded static wheel load', Wtot / 6, M.tyreRating.value, 'N');
  const Pcr = Math.PI ** 2 * M.al7075E.value * boxI(col[0], col[1], col[2]) / (2 * M.columnLength.value) ** 2;
  add('column', 'side-frame post buckling (4)', 'loaded weight / 4', Wtot / 4, Pcr, 'N');
  const slope = M.holdSlope.value * Math.PI / 180;
  add('brake_hold', 'hub brakes (4 driven)', `loaded, ${M.holdSlope.value} deg slope`, Wtot * Math.sin(slope), 4 * D.brakeTorque / G.wheelR, 'N');
  const Wp = M.protoModuleKg.value * gEarth;
  add('proto_detent', 'prototype pin detents (2)', 'prototype module, Earth', Wp, 2 * M.protoDetentN.value, 'N');
  add('proto_screws', 'prototype lead screws (4)', 'prototype module, Earth', Wp, 4 * M.protoScrewN.value, 'N');
  return out;
}

export const STRENGTH_DERIVED = {
  minSF: derived(Math.min(...strengthChecks().map((c) => c.sf)), '-', 'min over strengthChecks()', 'must be >= 2'),
} as const;
