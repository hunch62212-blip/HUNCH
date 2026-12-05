// Engineering overlays, each toggled from the HUD: planned path, wheel loads (bar height) and slip (colour), the
// support polygon coloured by tip margin, LiDAR/scout hazards, the comms line of sight, the sun vector, and LOD tiles.
// Fixed-size buffers written in place, so toggling or updating allocates nothing per frame.
import * as THREE from 'three';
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

const MAX_PATH = 4096, MAX_HAZ = 600;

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
  private readonly path: THREE.Line;
  private readonly loads = lines(6, 0xffffff);
  private readonly support = lines(6, 0xffffff);
  private readonly comms = lines(1, 0xffffff);
  private readonly sun = lines(1, 0xffe08a);
  private readonly haz: THREE.Points;
  private readonly heightAt: (x: number, z: number) => number;
  private readonly relay: THREE.Vector3;
  private readonly m = new THREE.Matrix4(); private readonly q = new THREE.Quaternion();
  private readonly v = new THREE.Vector3(); private readonly one = new THREE.Vector3(1, 1, 1); private readonly pos = new THREE.Vector3();
  private readonly wp = new Float32Array(18);
  private pathVersion = -1;

  constructor(heightAt: (x: number, z: number) => number, relay: { x: number; z: number }) {
    this.heightAt = heightAt;
    this.relay = new THREE.Vector3(relay.x, heightAt(relay.x, relay.z) + 14, relay.z);
    const pg = new THREE.BufferGeometry();
    pg.setAttribute('position', new THREE.BufferAttribute(new Float32Array(MAX_PATH * 3), 3).setUsage(THREE.DynamicDrawUsage));
    pg.setDrawRange(0, 0);
    this.path = new THREE.Line(pg, new THREE.LineBasicMaterial({ color: 0x46e0ff, depthTest: false, transparent: true, opacity: 0.85, toneMapped: false }));
    this.path.frustumCulled = false; this.path.renderOrder = 10;
    const hg = new THREE.BufferGeometry();
    hg.setAttribute('position', new THREE.BufferAttribute(new Float32Array(MAX_HAZ * 3), 3).setUsage(THREE.DynamicDrawUsage));
    hg.setDrawRange(0, 0);
    this.haz = new THREE.Points(hg, new THREE.PointsMaterial({ color: 0xff4d4d, size: 7, sizeAttenuation: false, depthTest: false, toneMapped: false }));
    this.haz.frustumCulled = false; this.haz.renderOrder = 10;
    this.root.add(this.path, this.loads, this.support, this.comms, this.sun, this.haz);
    this.apply();
  }

  apply(): void {
    this.path.visible = this.on.path; this.loads.visible = this.on.loads; this.support.visible = this.on.support;
    this.haz.visible = this.on.hazards; this.comms.visible = this.on.comms; this.sun.visible = this.on.sun;
  }

  setPath(path: Float32Array | null, version: number): void {
    if (!path || version === this.pathVersion) return;
    this.pathVersion = version;
    const a = this.path.geometry.getAttribute('position') as THREE.BufferAttribute, n = Math.min(MAX_PATH, path.length >> 1);
    for (let i = 0; i < n; i++) { const x = path[2 * i]!, z = path[2 * i + 1]!; a.setXYZ(i, x, this.heightAt(x, z) + 0.35, z); }
    a.needsUpdate = true;
    this.path.geometry.setDrawRange(0, n);
  }

  setHazards(h: Float32Array, n: number): void {
    const a = this.haz.geometry.getAttribute('position') as THREE.BufferAttribute;
    n = Math.min(n, MAX_HAZ);
    for (let i = 0; i < n; i++) { const x = h[3 * i]!, z = h[3 * i + 1]!; a.setXYZ(i, x, this.heightAt(x, z) + 0.6, z); }
    a.needsUpdate = true;
    this.haz.geometry.setDrawRange(0, n);
  }

  /** Per frame: wheel-attached overlays follow the blended pose. */
  update(f: Float64Array, linked: boolean): void {
    if (!this.on.loads && !this.on.support && !this.on.comms && !this.on.sun) return;
    this.pos.set(f[F.x]!, f[F.y]!, f[F.z]!);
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
