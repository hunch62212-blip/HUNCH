// Contact and solver model constants: numerical choices of the physics layer rather than properties of the rover or
// the Moon. Changing one changes golden hashes, so each is listed here (and in docs/ASSUMPTIONS.md) instead of
// living as a literal in src/physics.
import { assumed, vals } from './types.ts';

export const PHYS = {
  substeps: assumed(4, '-', 'wheel shear / hub drive substeps per 1/120 s tick (stable for the wheel-soil spin mode)'),
  normalFd: assumed(0.35, 'm', 'half-span of the finite difference that gives the ground normal under a wheel'),
  rockShearK: assumed(0.006, 'm', 'shear deformation modulus of a steel tyre on rock (stiff, near Coulomb)'),
  rockRollRes: assumed(0.015, '-', 'rolling resistance coefficient on rock'),
  jointStopK: assumed(1e6, 'N m/rad', 'rocker and bogie end-stop stiffness'),
  dampRateMax: assumed(0.5, 'm/s', 'clamp on the penetration rate used for tyre damping (no kick on contact jumps)'),
  linkIter: assumed(8, '-', 'Newton iterations of the rocker-bogie moment balance per tick'),
  holdSpeed: assumed(0.03, 'm/s', 'auto brake hold engages below this speed with zero setpoints'),
  patchCells: assumed(76, 'cells', 'Rapier heightfield patch around the rover (95 m at 1.25 m spacing)'),
  patchRecentre: assumed(24, 'm', 'the patch is rebuilt when the rover is this far from its centre'),
  rockRange: assumed(40, 'm', 'rocks within this range get Rapier colliders (for chassis and cargo contact)'),
  rockMinProud: assumed(0.6, 'm', 'only rocks standing this far proud of the ground get colliders; wheels see all rocks'),
  refreshTicks: assumed(60, 'ticks', 'patch / rock collider refresh period'),
  accFilter: assumed(0.1, '-', 'low-pass gain on the chassis acceleration used by the tip-over margin'),
};

export const PH = vals(PHYS);
