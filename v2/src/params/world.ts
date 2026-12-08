// Site layout and procedural terrain. World frame: +X east, +Y up, +Z south (north = -Z). Route frame: t along the
// pad -> habitat line, l to its left-hand side (t rotated +90 deg about +Y).
import { assumed, cited, derived, SRC, vals } from './types.ts';

const dirLen = Math.hypot(1680, 1080);

export const WORLD = {
  seed: cited(20262027, '-', SRC.V1, 'default map seed; ?seed=N in the browser'),
  n: assumed(2048, 'samples', 'heightfield samples per side (power of two: GPU height texture, CDLOD)'),
  spacing: assumed(1.25, 'm', 'heightfield sample spacing; physics base grid, shader adds sub-metre relief'),
  routeLen: cited(2000, 'm', SRC.V1, 'landing pad -> habitat, LLASO-P2 storyboard'),
  routeDirX: cited(1680 / dirLen, '-', SRC.V1, 'unit route direction, x component'),
  routeDirZ: cited(1080 / dirLen, '-', SRC.V1, 'unit route direction, z component'),
  padRadius: cited(34, 'm', SRC.V1),
  plumeHazardRadius: cited(190, 'm', SRC.V1, 'ejecta hazard ring around the pad'),
  landerL: assumed(20, 'm', 'lander parked on the pad, pad frame l: beside the haul road that crosses the pad'),
  blastCoreRadius: cited(32, 'm', SRC.V1, 'no-go core (pad surface + lander)'),
  startT: cited(-58, 'm', 'V1 src/sim/terrain.js:124', 'rover start: pad - 58 m along t'),
  stagingT: assumed(215, 'm', 'M1 goal: pad + 215 m along t, outside the 190 m ejecta ring (V1 had 95 m, inside it)'),
  cargoT: assumed(140, 'm', 'cargo row centre, pad + 140 m along t; inside the 190 m ejecta ring, shielded by the pad berm (render) [moving it to 250 m broke the M6 haul: tilt upset]'),
  cargoSpacing: assumed(24, 'm', 'lateral spacing of the three cargo items'),
  habDepth: assumed(16, 'm', 'supply building depth along t'),
  habWidth: assumed(26, 'm', 'supply building width along l'),
  habHeight: assumed(9, 'm', 'supply building height'),
  portStandoff: cited(40, 'm', 'V1 autonomy.js (M4 ends 40 m off the port)'),
  portSpacing: assumed(8, 'm', 'lateral spacing of the three berthing ports on the habitat face (V1 had three ports)'),
  dockT: assumed(-24, 'm', 'power dock pad, habitat frame t'),
  dockL: assumed(62, 'm', 'power dock pad, habitat frame l'),
  dockArrayOffset: assumed(11, 'm', 'array masts sit +-this along l from the dock pad'),
  shedHalfW: assumed(5.0, 'm', 'dust shed side wall centreline either side of the dock (rover half-width 2.5 m)'),
  shedHalfL: assumed(4.5, 'm', 'dust shed half length along the approach axis; both ends open with strip curtains'),
  shedWallH: assumed(6.0, 'm', 'dust shed eave height (rover antenna 5.2 m)'),
  shedRise: assumed(1.8, 'm', 'dust shed arched roof rise above the eaves'),
  shedWallT: assumed(0.3, 'm', 'dust shed wall thickness'),
  shedExitS: assumed(20, 'm', 'a rover in the bay backs straight out to this far behind the pad (room for its turning arc) before it turns'),
  dropT: assumed(0, 'm', 'container laydown, power dock frame t'),
  dropL: assumed(-30, 'm', 'container laydown, power dock frame l: off the dock approach lane, between dock and habitat'),
  relayL: assumed(-18, 'm', 'comms relay mast, habitat frame l'),
  relayHeight: assumed(15, 'm', 'comms relay mast height'),
  flatPad: assumed(70, 'm', 'graded radius around the pad'),
  flatHab: assumed(60, 'm', 'graded radius around the habitat'),
  flatDock: assumed(35, 'm', 'graded radius around the power dock (covers the 30 m pre-line-up)'),
  flatDrop: assumed(22, 'm', 'graded radius around the container laydown'),
  flatCargo: assumed(42, 'm', 'graded radius around the cargo row'),
  routeClear: assumed(25, 'm', 'half-width of the surveyed corridor along the pad -> habitat line kept free of craters over 12 m'),
} as const;

export const TERRAIN = {
  baseAmp: assumed(7, 'm', 'large-scale undulation amplitude'),
  baseScale: assumed(700, 'm', 'large-scale undulation wavelength'),
  detailAmp: assumed(0.9, 'm', 'mid-scale relief amplitude'),
  detailScale: assumed(55, 'm', 'mid-scale relief wavelength'),
  octaves: assumed(5, '-', 'fBm octaves of the mid-scale relief'),
  craterDensity6: assumed(150, '1/km^2', 'craters >= 6 m per km^2; cumulative N(>=D) ~ D^-2'),
  craterDmin: assumed(6, 'm', 'smallest crater in the physics map (smaller ones are shader detail)'),
  craterDmax: assumed(240, 'm', 'largest crater'),
  craterDepthRatio: assumed(0.18, '-', 'depth / diameter of a fresh crater (degraded ones are shallower)'),
  craterRimRatio: assumed(0.035, '-', 'rim height / diameter'),
  rockDensity: assumed(0.0025, '1/m^2', 'rocks >= rockDmin per m^2 (25 per hectare)'),
  rockDmin: assumed(0.3, 'm', 'smallest physics rock; smaller rocks are render-only'),
  rockDmax: assumed(3.0, 'm', 'largest rock'),
  rockExp: assumed(2.5, '-', 'cumulative size exponent N(>=D) ~ D^-exp'),
  rockBurialMin: assumed(0.25, '-', 'buried fraction of the rock height, min'),
  rockBurialMax: assumed(0.55, '-', 'buried fraction of the rock height, max'),
  rimRockBoost: assumed(3, '-', 'rock density multiplier on crater rims'),
  rockCell: assumed(8, 'm', 'rock spatial-hash cell'),
  microAmp: assumed(0.035, 'm', 'sub-grid relief added identically in the wheel contact and the terrain shader'),
  microScale: assumed(2.2, 'm', 'sub-grid relief wavelength (second octave at 0.41x)'),
} as const;

export const W = vals(WORLD);
export const TG = vals(TERRAIN);

export const WORLD_DERIVED = {
  extent: derived((WORLD.n.value - 1) * WORLD.spacing.value, 'm', '(n - 1) x spacing', 'side of the square map'),
} as const;
