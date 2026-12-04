// Mass budget of the full-scale rover. Items carry a body-frame position and a box size; total mass, centre of mass
// and inertia are derived from them (parallel-axis theorem), so moving an item moves the CoM everywhere it is used.
import { assumed, cited, derived, SRC } from './types.ts';

export interface MassItem {
  readonly id: string; readonly label: string; readonly kg: number;
  readonly pos: readonly [number, number, number]; readonly size: readonly [number, number, number];
  readonly confidence: 'cited' | 'assumed'; readonly costPerKg: number; readonly option?: 'arm';
}

const it = (id: string, label: string, kg: number, pos: [number, number, number], size: [number, number, number], costPerKg: number,
  option?: 'arm'): MassItem => Object.freeze({ id, label, kg, pos, size, confidence: 'assumed', costPerKg, ...(option ? { option } : {}) });

// costPerKg [assumed]: flight-hardware cost per kg by subsystem class, USD (order-of-magnitude, for the ROLLUP only).
export const MASS_ITEMS: readonly MassItem[] = [
  it('structure', 'deck + gantry side frames (Al-Li)', 1845, [0, 3.3, 0], [4.9, 1.6, 4.9], 60000),
  it('wheel_FL', 'wheel end FL (tyre, hub motor, brake)', 150, [1.958, 0.53, -1.918], [0.6, 1.06, 0.6], 90000),
  it('wheel_FR', 'wheel end FR', 150, [1.958, 0.53, 1.918], [0.6, 1.06, 0.6], 90000),
  it('wheel_ML', 'wheel end ML (idler)', 150, [0, 0.53, -1.918], [0.6, 1.06, 0.6], 40000),
  it('wheel_MR', 'wheel end MR (idler)', 150, [0, 0.53, 1.918], [0.6, 1.06, 0.6], 40000),
  it('wheel_RL', 'wheel end RL', 150, [-1.958, 0.53, -1.918], [0.6, 1.06, 0.6], 90000),
  it('wheel_RR', 'wheel end RR', 150, [-1.958, 0.53, 1.918], [0.6, 1.06, 0.6], 90000),
  it('link_L', 'rocker-bogie + differential, left', 150, [-0.3, 1.1, -2.35], [4.0, 1.0, 0.2], 50000),
  it('link_R', 'rocker-bogie + differential, right', 150, [-0.3, 1.1, 2.35], [4.0, 1.0, 0.2], 50000),
  it('battery_L', 'battery strings 1-2 (2 x 37.5 kWh)', 450, [0, 1.9, -2.35], [3.2, 0.6, 0.3], 120000),
  it('battery_R', 'battery strings 3-4', 450, [0, 1.9, 2.35], [3.2, 0.6, 0.3], 120000),
  it('lift', 'belly lift carriage, 4 roller screws, 2 pins', 350, [0, 3.85, 0], [4.6, 0.3, 1.2], 70000),
  it('avionics', 'avionics vault (FC, PDU, IMU, radios)', 200, [1.6, 4.65, 0], [1.2, 0.5, 1.2], 400000),
  it('thermal', 'radiators, louvers, heaters, MLI', 250, [0, 3.0, 0], [4.0, 1.2, 4.8], 150000),
  it('harness', '400 V + data harness', 150, [0, 2.8, 0], [4.0, 2.0, 4.0], 80000),
  it('comms', 'surface-network + UHF radios, mast', 50, [-1.8, 5.0, 1.6], [0.4, 1.0, 0.4], 300000),
  it('keepalive', 'keep-alive solar blanket + mast', 55, [-2.2, 4.6, -2.2], [0.5, 0.8, 0.5], 200000),
  it('arm_L', 'arm kit left (tower, 3-DOF arm, hook)', 640, [1.2, 4.8, -1.43], [1.0, 1.0, 0.6], 150000, 'arm'),
  it('arm_R', 'arm kit right', 640, [1.2, 4.8, 1.43], [1.0, 1.0, 0.6], 150000, 'arm'),
];

export interface MassProps { readonly mass: number; readonly com: [number, number, number]; readonly inertia: [number, number, number] }

/** Total mass, CoM and principal inertia (about the CoM, body axes) of a set of items. */
export function massProps(items: readonly MassItem[]): MassProps {
  let m = 0, cx = 0, cy = 0, cz = 0;
  for (const i of items) { m += i.kg; cx += i.kg * i.pos[0]; cy += i.kg * i.pos[1]; cz += i.kg * i.pos[2]; }
  cx /= m; cy /= m; cz /= m;
  let ix = 0, iy = 0, iz = 0;
  for (const i of items) {
    const [sx, sy, sz] = i.size; const dx = i.pos[0] - cx, dy = i.pos[1] - cy, dz = i.pos[2] - cz;
    ix += i.kg * ((sy * sy + sz * sz) / 12 + dy * dy + dz * dz);
    iy += i.kg * ((sx * sx + sz * sz) / 12 + dx * dx + dz * dz);
    iz += i.kg * ((sx * sx + sy * sy) / 12 + dx * dx + dy * dy);
  }
  return { mass: m, com: [cx, cy, cz], inertia: [ix, iy, iz] };
}

export const BASE_ITEMS = MASS_ITEMS.filter((i) => !i.option);
const base = massProps(BASE_ITEMS);
const withArm = massProps(MASS_ITEMS);

export const MASS = {
  target: cited(5000, 'kg', SRC.USER, 'about 4.9 m and 5 t'),
  total: derived(base.mass, 'kg', 'sum of MASS_ITEMS (no arm kit)'),
  comX: derived(+base.com[0].toFixed(4), 'm', 'mass-weighted item positions'),
  comY: derived(+base.com[1].toFixed(4), 'm', 'mass-weighted item positions', 'belly carry keeps the loaded CoM low'),
  comZ: derived(+base.com[2].toFixed(4), 'm', 'mass-weighted item positions'),
  ixx: derived(Math.round(base.inertia[0]), 'kg m^2', 'boxes + parallel axis', 'roll'),
  iyy: derived(Math.round(base.inertia[1]), 'kg m^2', 'boxes + parallel axis', 'yaw'),
  izz: derived(Math.round(base.inertia[2]), 'kg m^2', 'boxes + parallel axis', 'pitch'),
  totalWithArm: derived(withArm.mass, 'kg', 'sum incl. arm kit option'),
  unsprungShare: assumed(0.18, '-', 'wheel ends + links share (informational)'),
} as const;

export const MASS_BASE = base;
export const MASS_WITH_ARM = withArm;
