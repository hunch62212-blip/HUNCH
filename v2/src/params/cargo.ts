// Cargo catalogue. Every belly-carry cargo presents the same spine pad (two sockets at the pin pitch) at the same
// height: the 20-ft container and the pod rack ride in a ring-adapter sled. One interface, three cargo systems.
import { assumed, cited, SRC } from './types.ts';

export type CargoShape = 'cylinder' | 'box' | 'podrack' | 'acm';

export interface CargoType {
  readonly id: string; readonly label: string; readonly shape: CargoShape; readonly handling: 'belly' | 'arm';
  readonly length: number; readonly radius: number; readonly width: number; readonly height: number;
  readonly mass: number; readonly color: number;
}

const ct = (c: CargoType): CargoType => Object.freeze(c);

export const CARGO_TYPES: Readonly<Record<string, CargoType>> = {
  cyl40: ct({ id: 'cyl40', label: '40-ft cargo module (12.19 x 3.0 m)', shape: 'cylinder', handling: 'belly', length: 12.192, radius: 1.5,
    width: 3.0, height: 3.0, mass: 14940, color: 0xd8dde3 }),
  box20: ct({ id: 'box20', label: '20-ft ISO container in ring-adapter sled', shape: 'box', handling: 'belly', length: 6.06, radius: 1.5,
    width: 2.44, height: 2.59, mass: 8500, color: 0xc9a227 }),
  // Same rack, with one centered pod. The simulated rigid body includes the adapter.
  single: ct({ id: 'single', label: 'One 4 ft × 2 ft pod restrained in a carrier', shape: 'podrack', handling: 'belly',
    length: 6.06, radius: 1.5, width: 2.44, height: 2.59, mass: 2050, color: 0xe8e8e2 }),
  pod4: ct({ id: 'pod4', label: '36 x 4-ft cargo pods on a 20-ft rack, sled', shape: 'podrack', handling: 'belly', length: 6.06, radius: 1.5,
    width: 2.44, height: 2.59, mass: 5900, color: 0xe8e8e2 }),
  acm: ct({ id: 'acm', label: 'ACM arm-handled cargo module', shape: 'acm', handling: 'arm', length: 1.469, radius: 0.6, width: 1.958,
    height: 1.142, mass: 2400, color: 0x8fa3b8 }),
  acmHeavy: ct({ id: 'acmHeavy', label: 'ACM loaded past its rating (arm overload demo)', shape: 'acm', handling: 'arm', length: 1.469, radius: 0.6,
    width: 1.958, height: 1.142, mass: 3600, color: 0xb88f8f }),
};

export const CARGO_PARAMS = {
  cyl40Length: cited(12.192, 'm', SRC.USER, '12.192 m x 3.0 m module'),
  cyl40Radius: cited(1.5, 'm', SRC.USER),
  cyl40Mass: cited(14940, 'kg', SRC.SPEC, 'up to 14,940 kg'),
  box20Mass: assumed(8500, 'kg', 'loaded 20-ft container + sled (V1)'),
  singleMass: assumed(CARGO_TYPES.single!.mass, 'kg', 'one 110 kg pod on the 1940 kg empty rack (5900 minus 36 × 110)'),
  pod4Mass: assumed(5900, 'kg', '36 pods x 110 kg + rack and sled (V1)'),
  acmMass: assumed(2400, 'kg', 'default ACM (rated 3,000 kg) (V1)'),
  sledLength: assumed(8.4, 'm', 'ring-adapter sled length (V1 adapterLen)'),
} as const;

/** The cargo on the pad at start, in M6 priority order (V1 terrain.js:118-123). */
export const CARGO_MANIFEST: readonly { readonly id: string; readonly type: string; readonly slot: number }[] = [
  { id: 'CM-40A', type: 'cyl40', slot: -1 },
  { id: 'CC-20B', type: 'box20', slot: 0 },
  { id: 'CP-36C', type: 'pod4', slot: 1 },
];
