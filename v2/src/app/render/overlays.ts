// Engineering overlays, each toggled from the HUD: planned path, wheel loads (bar height) and slip (colour), the
// support polygon coloured by tip margin, camera and proximity hazards, the comms line of sight, the sun vector, and LOD tiles.
// Fixed-size buffers written in place, so toggling or updating allocates nothing per frame.
import * as THREE from 'three';
import { LineMaterial } from 'three/addons/lines/LineMaterial.js';
import { LineSegments2 } from 'three/addons/lines/LineSegments2.js';
import { LineSegmentsGeometry } from 'three/addons/lines/LineSegmentsGeometry.js';
import { SN } from '../../params/sensors.ts';
import { BEAMS, NEAR_GROUND, NOSE, inLens } from '../../systems/optics.ts';
import { F } from '../worker/frame.ts';

export const OVERLAYS = [
  { id: 'path', label: 'Planned path' },
  { id: 'loads', label: 'Wheel loads + slip' },
  { id: 'support', label: 'Support polygon / tip margin' },
  { id: 'hazards', label: 'Hazard map' },
  { id: 'comms', label: 'Comms line of sight' },
  { id: 'sun', label: 'Sun vector' },
  { id: 'lod', label: 'Terrain LOD tiles' },
] as const;
export type OverlayId = (typeof OVERLAYS)[number]['id'];

const MAX_PATH = 4096, MAX_HAZ = 600, RING = 12, RANGE_SEG = 72;

function lines(n: number, color: number, depthTest = false): THREE.LineSegments {
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(n * 6), 3).setUsage(THREE.DynamicDrawUsage));
  g.setAttribute('color', new THREE.BufferAttribute(new Float32Array(n * 6).fill(1), 3).setUsage(THREE.DynamicDrawUsage));
  const m = new THREE.LineSegments(g, new THREE.LineBasicMaterial({ color, vertexColors: true, depthTest, transparent: true, opacity: 0.95, toneMapped: false }));
  m.frustumCulled = false; m.renderOrder = 10;
  return m;
}

export class Overlays {
  readonly root = new THREE.Group();
  readonly on: Record<OverlayId, boolean> = { path: true, loads: false, support: false, hazards: false, comms: false, sun: false, lod: false };
  private readonly path = new THREE.Group();
  private readonly route = new LineSegmentsGeometry();
  private readonly segments = new Float32Array((MAX_PATH - 1) * 6);
  private readonly goal: THREE.Points;
  private readonly loads = lines(6, 0xffffff);
  private readonly support = lines(6, 0xffffff);
  private readonly comms = lines(1, 0xffffff);
  private readonly sun = lines(1, 0xffe08a);
  /** each mapped rock as a red ring of its radius; nominal ground coverage and proximity beams */
  private readonly haz = lines(MAX_HAZ * RING, 0xffffff);
  private readonly range = lines(RANGE_SEG + 3, 0xffffff, true);
  private readonly heightAt: (x: number, z: number) => number;
  private readonly relay: THREE.Vector3;
  private readonly m = new THREE.Matrix4(); private readonly q = new THREE.Quaternion();
  private readonly v = new THREE.Vector3(); private readonly one = new THREE.Vector3(1, 1, 1); private readonly pos = new THREE.Vector3();
  private readonly wp = new Float32Array(18);
  private pathVersion = -1;

  constructor(heightAt: (x: number, z: number) => number, relay: { x: number; z: number }) {
    this.heightAt = heightAt;
    this.relay = new THREE.Vector3(relay.x, heightAt(relay.x, relay.z) + 14, relay.z);
    // A constant screen-space stroke stays legible at a distance. Depth testing
    // keeps it on the ground behind wheels, cargo and terrain.
    this.route.setPositions(this.segments);
    this.route.instanceCount = 0;
    const stroke = (width: number, color: number, order: number): void => {
      const line = new LineSegments2(this.route, new LineMaterial({
        linewidth: width, color, transparent: true, depthWrite: false, toneMapped: false,
      }));
      line.renderOrder = order; line.frustumCulled = false;
      this.path.add(line);
    };
    stroke(5, 0x0a222b, 11);
    stroke(3, 0x36f5e1, 12);
    const dot = new THREE.BufferGeometry();
    dot.setAttribute('position', new THREE.Float32BufferAttribute([0, 0, 0], 3));
    this.goal = new THREE.Points(dot, new THREE.ShaderMaterial({
      vertexShader: `void main() {
        gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
        gl_PointSize = 19.0;
      }`,
      fragmentShader: `void main() {
        float d = length(gl_PointCoord - 0.5);
        vec3 ink = mix(vec3(1.5), vec3(0.005, 0.02, 0.03), smoothstep(0.14, 0.2, d));
        ink = mix(ink, vec3(0.04, 1.3, 1.1), smoothstep(0.29, 0.34, d));
        gl_FragColor = vec4(ink, 1.0 - smoothstep(0.41, 0.49, d));
      }`,
      transparent: true, depthWrite: false, depthTest: false, toneMapped: false,
    }));
    this.goal.renderOrder = 13; this.goal.visible = false;
    this.path.add(this.goal);
    this.haz.geometry.setDrawRange(0, 0);
    const hc = this.haz.geometry.getAttribute('color') as THREE.BufferAttribute;
    for (let i = 0; i < hc.count; i++) hc.setXYZ(i, 1, 0.28, 0.22);
    const rc = this.range.geometry.getAttribute('color') as THREE.BufferAttribute;
    for (let i = 0; i < rc.count; i++) { const on = (i >> 1) % 2 === 0; rc.setXYZ(i, on ? 0.3 : 0.1, on ? 0.85 : 0.3, on ? 1 : 0.4); }
    this.root.add(this.path, this.loads, this.support, this.comms, this.sun, this.haz, this.range);
    this.apply();
  }

  apply(): void {
    this.path.visible = this.on.path; this.loads.visible = this.on.loads; this.support.visible = this.on.support;
    this.haz.visible = this.on.hazards; this.range.visible = this.on.hazards; this.comms.visible = this.on.comms; this.sun.visible = this.on.sun;
  }

  /** path: x, z pairs. Resampled every 1.5 m so the stroke hugs the ground between sparse waypoints. */
  setPath(path: Float32Array | null, version: number): void {
    if (!path || version === this.pathVersion) return;
    this.pathVersion = version;
    const np = path.length >> 1, step = 1.5;
    let k = 0;
    const put = (x: number, z: number): void => {
      if (k >= MAX_PATH) return;
      const y = this.heightAt(x, z) + 0.16;
      const i = k * 6;
      if (k > 0) {
        this.segments[i - 3] = x; this.segments[i - 2] = y; this.segments[i - 1] = z;
      }
      if (++k < MAX_PATH) {
        this.segments[i] = x; this.segments[i + 1] = y; this.segments[i + 2] = z;
      }
    };
    for (let i = 0; i + 1 < np; i++) {
      const ax = path[2 * i]!, az = path[2 * i + 1]!, bx = path[2 * i + 2]!, bz = path[2 * i + 3]!, L = Math.hypot(bx - ax, bz - az);
      if (L < 1e-5) continue;
      const m = Math.max(1, Math.ceil(L / step));
      for (let j = 0; j < m; j++) { const t = j / m; put(ax + (bx - ax) * t, az + (bz - az) * t); }
    }
    if (np >= 2) {
      const gx = path[2 * np - 2]!, gz = path[2 * np - 1]!;
      put(gx, gz);
      this.goal.position.set(gx, this.heightAt(gx, gz) + 0.35, gz); this.goal.visible = true;
    } else this.goal.visible = false;
    this.route.instanceCount = Math.max(0, k - 1);
    (this.route.getAttribute('instanceStart') as THREE.InterleavedBufferAttribute).data.needsUpdate = true;
  }

  /** h: x, r, z per mapped rock (estimate frame, close enough to the truth for the overlay). */
  setHazards(h: Float32Array, n: number): void {
    const a = this.haz.geometry.getAttribute('position') as THREE.BufferAttribute;
    n = Math.min(n, MAX_HAZ);
    for (let i = 0; i < n; i++) {
      const x = h[3 * i]!, r = Math.max(0.4, h[3 * i + 1]!), z = h[3 * i + 2]!, y = this.heightAt(x, z) + 0.25;
      for (let k = 0; k < RING; k++) {
        const a0 = (k / RING) * Math.PI * 2, a1 = ((k + 1) / RING) * Math.PI * 2, o = 2 * (i * RING + k);
        a.setXYZ(o, x + r * Math.cos(a0), y, z + r * Math.sin(a0)); a.setXYZ(o + 1, x + r * Math.cos(a1), y, z + r * Math.sin(a1));
      }
    }
    a.needsUpdate = true;
    this.haz.geometry.setDrawRange(0, 2 * n * RING);
  }

  /** Per frame: wheel-attached overlays follow the blended pose. */
  update(f: Float64Array, linked: boolean): void {
    if (!this.on.loads && !this.on.support && !this.on.comms && !this.on.sun && !this.on.hazards) return;
    this.pos.set(f[F.x]!, f[F.y]!, f[F.z]!);
    if (this.on.hazards) {
      const a = this.range.geometry.getAttribute('position') as THREE.BufferAttribute;
      const r = f[F.depthRange]!, night = !!f[F.night];
      this.q.set(f[F.qx]!, f[F.qy]!, f[F.qz]!, f[F.qw]!);
      this.v.set(1, 0, 0).applyQuaternion(this.q);
      const yaw = Math.atan2(-this.v.z, this.v.x), c = Math.cos(yaw), s = Math.sin(yaw);
      let n = 0;
      const vertex = (forward: number, right: number): void => {
        const x = this.pos.x + c * forward + s * right, z = this.pos.z - s * forward + c * right;
        a.setXYZ(n++, x, this.heightAt(x, z) + 0.14, z);
      };
      // Nominal level-ground footprint. Actual detection also tests terrain
      // occlusion and body attitude. The short edge is the near blind zone.
      if (r > NEAR_GROUND) {
        const steps = RANGE_SEG / 2 - 1;
        let lastX = 0, lastW = 0;
        for (let i = 0; i <= steps; i++) {
          const x = NOSE + NEAR_GROUND + (r - NEAR_GROUND) * i / steps;
          let lo = 0, hi = r;
          for (let j = 0; j < 11; j++) {
            const mid = (lo + hi) / 2;
            if (inLens(x, 0, mid, r, night)) lo = mid; else hi = mid;
          }
          if (!i) { vertex(x, -lo); vertex(x, lo); }
          else {
            vertex(lastX, -lastW); vertex(x, -lo);
            vertex(lastX, lastW); vertex(x, lo);
          }
          lastX = x; lastW = lo;
        }
        vertex(lastX, -lastW); vertex(lastX, lastW);
      }
      for (let i = 0; i < BEAMS.length; i++) {
        const beam = BEAMS[i]!, d = Math.min(SN.tofRange, f[F.proximity + i]!);
        if (d < 0) continue;
        vertex(beam.x, beam.z); vertex(beam.x + beam.dx * d, beam.z + beam.dz * d);
      }
      this.range.geometry.setDrawRange(0, n);
      a.needsUpdate = true;
      if (!this.on.loads && !this.on.support && !this.on.comms && !this.on.sun) return;
    }
    this.q.set(f[F.qx]!, f[F.qy]!, f[F.qz]!, f[F.qw]!);
    this.m.compose(this.pos, this.q, this.one);
    const wp = this.wp;
    for (let i = 0; i < 6; i++) {
      // contact point: wheel centre minus one radius along body -y (good enough for the overlay)
      this.v.set(f[F.wheel + 2 * i]!, f[F.wheel + 2 * i + 1]! - 0.53, i % 2 === 0 ? -1.92 : 1.92).applyMatrix4(this.m);
      wp[3 * i] = this.v.x; wp[3 * i + 1] = this.v.y; wp[3 * i + 2] = this.v.z;
    }
    if (this.on.loads) {
      const a = this.loads.geometry.getAttribute('position') as THREE.BufferAttribute, c = this.loads.geometry.getAttribute('color') as THREE.BufferAttribute;
      for (let i = 0; i < 6; i++) {
        const h = Math.min(8, f[F.load + i]! / 6000), s = Math.min(1, Math.abs(f[F.slip + i]!) * 3);
        a.setXYZ(2 * i, wp[3 * i]!, wp[3 * i + 1]!, wp[3 * i + 2]!); a.setXYZ(2 * i + 1, wp[3 * i]!, wp[3 * i + 1]! + h, wp[3 * i + 2]!);
        c.setXYZ(2 * i, 0.2 + s, 1 - s, 0.3); c.setXYZ(2 * i + 1, 0.2 + s, 1 - s, 0.3);
      }
      a.needsUpdate = true; c.needsUpdate = true;
    }
    if (this.on.support) {
      // outer outline FL -> ML -> RL -> RR -> MR -> FR -> FL
      const order = SUPPORT_ORDER, a = this.support.geometry.getAttribute('position') as THREE.BufferAttribute, c = this.support.geometry.getAttribute('color') as THREE.BufferAttribute;
      const tip = f[F.tip]!, k = Math.max(0, Math.min(1, tip / 0.6));
      for (let e = 0; e < 6; e++) {
        const i = order[e]!, j = order[(e + 1) % 6]!;
        a.setXYZ(2 * e, wp[3 * i]!, wp[3 * i + 1]! + 0.05, wp[3 * i + 2]!); a.setXYZ(2 * e + 1, wp[3 * j]!, wp[3 * j + 1]! + 0.05, wp[3 * j + 2]!);
        c.setXYZ(2 * e, 1 - k, k, 0.2); c.setXYZ(2 * e + 1, 1 - k, k, 0.2);
      }
      a.needsUpdate = true; c.needsUpdate = true;
    }
    if (this.on.comms) {
      const a = this.comms.geometry.getAttribute('position') as THREE.BufferAttribute, c = this.comms.geometry.getAttribute('color') as THREE.BufferAttribute;
      a.setXYZ(0, this.pos.x, this.pos.y + 6.3, this.pos.z); a.setXYZ(1, this.relay.x, this.relay.y, this.relay.z);
      const g = linked ? 1 : 0.15, r = linked ? 0.2 : 1;
      c.setXYZ(0, r, g, 0.3); c.setXYZ(1, r, g, 0.3);
      a.needsUpdate = true; c.needsUpdate = true;
    }
    if (this.on.sun) {
      const a = this.sun.geometry.getAttribute('position') as THREE.BufferAttribute;
      a.setXYZ(0, this.pos.x, this.pos.y + 5, this.pos.z);
      a.setXYZ(1, this.pos.x + f[F.sun]! * 25, this.pos.y + 5 + f[F.sun + 1]! * 25, this.pos.z + f[F.sun + 2]! * 25);
      a.needsUpdate = true;
    }
  }
}

const SUPPORT_ORDER = [0, 2, 4, 5, 3, 1] as const;
