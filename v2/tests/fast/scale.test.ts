import { test } from 'node:test';
import assert from 'node:assert/strict';
import { FROUDE, S, froudeFactors, froudeNumber, toFull, toProto, V1_SPEED_FACTOR } from '../../src/params/scale.ts';
import type { ScaleFactors } from '../../src/params/scale.ts';
import { D, G } from '../../src/params/vehicle.ts';
import { PR } from '../../src/params/vex.ts';

const close = (a: number, b: number, rel = 1e-9): void =>
  assert.ok(Math.abs(a - b) <= rel * Math.max(1, Math.abs(a), Math.abs(b)), `${a} != ${b}`);

test('Froude number v^2/(gL) is invariant between full scale (Moon) and prototype (Earth)', () => {
  for (const v of [0.05, 0.3, 1, 2.5, 5]) for (const L of [G.wheelR, G.xFront, G.bodyLength]) {
    close(froudeNumber(v, L, S.gMoon), froudeNumber(v * FROUDE.speed, L * FROUDE.length, S.gEarth));
  }
});

test('scale factor algebra', () => {
  close(FROUDE.length, 1 / S.K);
  close(FROUDE.accel, S.gEarth / S.gMoon);
  close(FROUDE.time, Math.sqrt(FROUDE.length / FROUDE.accel));
  close(FROUDE.speed, FROUDE.length / FROUDE.time);
  close(FROUDE.angRate, 1 / FROUDE.time);
  close(FROUDE.force, FROUDE.massGeom * FROUDE.accel);
  close(FROUDE.torque, FROUDE.force * FROUDE.length);
  close(FROUDE.power, FROUDE.force * FROUDE.speed);
  close(FROUDE.energy, FROUDE.power * FROUDE.time);
  // V1 scaled speed by 1/sqrt(K): the same law with equal gravity on both sides.
  close(froudeFactors(S.K, 9.81, 9.81).speed, V1_SPEED_FACTOR);
  close(FROUDE.speed / V1_SPEED_FACTOR, Math.sqrt(S.gRatio));
});

test('toProto / toFull round trip for every quantity (property, 200 random values)', () => {
  let x = 12345;
  const rnd = (): number => ((x = (x * 1103515245 + 12345) % 2147483648) / 2147483648);
  for (let i = 0; i < 200; i++) {
    const v = (rnd() - 0.5) * 10 ** (rnd() * 8 - 2);
    for (const q of Object.keys(FROUDE) as (keyof ScaleFactors)[]) close(toFull(toProto(v, q), q), v, 1e-12);
  }
});

test('pendulum period of a wheel scales with the time factor (dynamic similarity)', () => {
  const period = (L: number, g: number): number => 2 * Math.PI * Math.sqrt(L / g);
  close(period(G.wheelR * FROUDE.length, S.gEarth) / period(G.wheelR, S.gMoon), FROUDE.time);
});

test('prototype design geometry is the full-scale geometry over K', () => {
  close(PR.trackDesign, +(2 * G.halfTrack / S.K).toFixed(4), 1e-12);
  // as-built prototype track is within 25 % of the design track (bench rover was built before V2's geometry)
  assert.ok(Math.abs(PR.trackAsBuilt / PR.trackDesign - 1) < 0.25, `${PR.trackAsBuilt} vs ${PR.trackDesign}`);
  assert.ok(D.speedLoaded * FROUDE.speed < D.speedLoaded, 'prototype runs slower than full scale');
});
