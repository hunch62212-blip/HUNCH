// Rocks: the physics rock field drawn as one instanced mesh of a lumpy icosahedron. Only rocks within the tier's
// radius of the camera focus are written, and only when the focus has moved a few metres (not every frame).
import * as THREE from 'three';
import type { TerrainData } from '../worker/protocol.ts';

function rockGeometry(): THREE.BufferGeometry {
  const g = new THREE.IcosahedronGeometry(1, 2);
  const p = g.getAttribute('position') as THREE.BufferAttribute;
  // deterministic lumps: displace by a few low-frequency sines of the direction
  for (let i = 0; i < p.count; i++) {
    const x = p.getX(i), y = p.getY(i), z = p.getZ(i);
    const k = 1 + 0.16 * Math.sin(3.1 * x + 1.7 * y) + 0.12 * Math.sin(2.3 * z - 2.9 * y + 0.5) + 0.07 * Math.sin(5.3 * x + 4.1 * z);
    p.setXYZ(i, x * k, y * k * 0.78, z * k);
  }
  g.computeVertexNormals();
  return g;
}

export class Rocks {
  readonly mesh: THREE.InstancedMesh;
  private readonly R: NonNullable<TerrainData['rocks']>;
  private fx = 1e9; private fz = 1e9; private radius = 0; private max = 0;
  private readonly m = new THREE.Matrix4(); private readonly q = new THREE.Quaternion();
  private readonly p = new THREE.Vector3(); private readonly s = new THREE.Vector3(); private readonly up = new THREE.Vector3(0, 1, 0);
  private n = 0;
  private readonly visit: (i: number) => void;
  private cx = 0; private cz = 0;

  constructor(rocks: NonNullable<TerrainData['rocks']>, capacity = 20000) {
    this.R = rocks;
    const mat = new THREE.MeshStandardMaterial({ color: 0x8b877f, roughness: 0.95, metalness: 0, flatShading: true });
    this.mesh = new THREE.InstancedMesh(rockGeometry(), mat, capacity);
    this.mesh.instanceMatrix.setUsage(THREE.DynamicDrawUsage);
    this.mesh.castShadow = true; this.mesh.receiveShadow = true;
    this.mesh.count = 0;
    this.mesh.frustumCulled = false;
    this.visit = (i: number): void => this.add(i);
  }

  setTier(radius: number, max: number): void {
    this.radius = radius; this.max = Math.min(max, this.mesh.instanceMatrix.count);
    this.fx = 1e9; // force a rebuild
  }

  private add(i: number): void {
    if (this.n >= this.max) return;
    const R = this.R, dx = R.x[i]! - this.cx, dz = R.z[i]! - this.cz;
    if (dx * dx + dz * dz > this.radius * this.radius) return;
    const r = R.r[i]!, sh = R.shape[i]!;
    this.q.setFromAxisAngle(this.up, R.yaw[i]!);
    this.p.set(R.x[i]!, R.y[i]!, R.z[i]!);
    this.s.set(r * (0.9 + 0.35 * sh), r * (0.75 + 0.35 * (1 - sh)), r * (1.15 - 0.3 * sh));
    this.m.compose(this.p, this.q, this.s);
    this.mesh.setMatrixAt(this.n++, this.m);
  }

  /** Rebuilds the instance list when the focus moved more than 8 m. */
  update(x: number, z: number): void {
    if ((x - this.fx) ** 2 + (z - this.fz) ** 2 < 64) return;
    this.fx = x; this.fz = z; this.cx = x; this.cz = z; this.n = 0;
    const R = this.R, rad = this.radius;
    const c0x = Math.max(0, Math.floor((x - rad + R.half) / R.cell)), c1x = Math.min(R.cells - 1, Math.floor((x + rad + R.half) / R.cell));
    const c0z = Math.max(0, Math.floor((z - rad + R.half) / R.cell)), c1z = Math.min(R.cells - 1, Math.floor((z + rad + R.half) / R.cell));
    // nearest cells first so the cap drops the far rocks
    const cxm = Math.floor((x + R.half) / R.cell), czm = Math.floor((z + R.half) / R.cell);
    const ring = Math.max(c1x - c0x, c1z - c0z);
    for (let d = 0; d <= ring && this.n < this.max; d++) {
      for (let cz = czm - d; cz <= czm + d; cz++) for (let cx = cxm - d; cx <= cxm + d; cx++) {
        if (Math.max(Math.abs(cx - cxm), Math.abs(cz - czm)) !== d || cx < c0x || cx > c1x || cz < c0z || cz > c1z) continue;
        const c = cz * R.cells + cx;
        for (let i = R.start[c]!; i < R.start[c + 1]!; i++) this.visit(i);
      }
    }
    this.mesh.count = this.n;
    this.mesh.instanceMatrix.clearUpdateRanges();
    this.mesh.instanceMatrix.addUpdateRange(0, this.n * 16);
    this.mesh.instanceMatrix.needsUpdate = true;
  }
}
