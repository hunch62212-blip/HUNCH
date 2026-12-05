// Wheel tracks: a top-down render target around the rover. Each frame every wheel stamps a quad from its last contact
// point to the current one (max blending, so ruts never fade by overdraw). The stamp is 1.5 tread widths wide: R holds
// a flat-bottomed rut, B the berm of regolith shoved up just outside the tyre, G the chevron grouser imprint. The tread
// phase is tied to the ground (each side's front wheel's signed travel minus the wheel's distance behind it), so all
// three wheels of a side press the same pattern instead of blurring it, and it fades to its mean below ~3 texels. The terrain shader samples it for
// darker compacted regolith and bends the normal from its gradient. When the rover nears the edge of the window it is
// re-centred by copying the old target, shifted, into a fresh one.
import * as THREE from 'three';
import { FullScreenQuad } from 'three/addons/postprocessing/Pass.js';

const STAMP_VERT = /* glsl */ `
attribute vec2 aUv;
varying vec2 vUv;
void main() { vUv = aUv; gl_Position = projectionMatrix * viewMatrix * vec4(position, 1.0); }
`;
const STAMP_FRAG = /* glsl */ `
uniform float uHalfW;
varying vec2 vUv; // x across the stamp (0..1, the stamp is 1.5 tread widths), y along the ground in metres
void main() {
  float x = (vUv.x * 2.0 - 1.0) * 1.5;           // tread half-widths from the centre line
  float ax = abs(x);
  // flat-bottomed rut with rounded shoulders, regolith shoved up into a berm just outside the tyre
  float rut = 1.0 - smoothstep(0.8, 1.02, ax);
  float berm = smoothstep(0.92, 1.1, ax) * (1.0 - smoothstep(1.14, 1.48, ax));
  // chevron grousers on the hoop tyre (0.2 m pitch, matching the CAD shader), phase tied to the ground so the
  // three wheels of a side press the same pattern; faded to its mean when the target cannot resolve it
  float ph = vUv.y / 0.2 + ax * uHalfW * 1.2;
  float ch = fract(ph);
  float bar = smoothstep(0.0, 0.04, ch) * (1.0 - smoothstep(0.13, 0.19, ch));
  float aa = 1.0 - smoothstep(0.2, 0.45, fwidth(ph));
  float tread = rut * mix(0.16, bar, aa);
  gl_FragColor = vec4(rut, tread, berm, 1.0);
}
`;
const SHIFT_FRAG = /* glsl */ `
uniform sampler2D tSrc; uniform vec2 uOff;
varying vec2 vUv;
void main() { vec2 p = vUv + uOff; gl_FragColor = (p.x < 0.0 || p.y < 0.0 || p.x > 1.0 || p.y > 1.0) ? vec4(0.0) : texture2D(tSrc, p); }
`;

export class Tracks {
  private rt: [THREE.WebGLRenderTarget, THREE.WebGLRenderTarget];
  private cur = 0;
  readonly size: number; // metres covered
  readonly origin = new THREE.Vector2(); // window centre (world x, z)
  private readonly cam: THREE.OrthographicCamera;
  private readonly scene = new THREE.Scene();
  private readonly mesh: THREE.Mesh;
  private readonly pos: THREE.BufferAttribute; private readonly uv: THREE.BufferAttribute;
  private readonly last = new Float64Array(12); private have = false;
  private readonly shift: FullScreenQuad; private readonly shiftMat: THREE.ShaderMaterial;
  private readonly alongF = new Float64Array(2); // signed distance travelled by each side's front wheel (m)
  res = 0;

  constructor(res: number, size = 160) {
    this.size = size; this.res = res;
    const mk = (): THREE.WebGLRenderTarget => new THREE.WebGLRenderTarget(res, res, { type: THREE.UnsignedByteType, depthBuffer: false, minFilter: THREE.LinearFilter, magFilter: THREE.LinearFilter, generateMipmaps: false });
    this.rt = [mk(), mk()];
    this.cam = new THREE.OrthographicCamera(-size / 2, size / 2, size / 2, -size / 2, -100, 100);
    this.cam.up.set(0, 0, -1); this.cam.position.set(0, 50, 0); this.cam.lookAt(0, 0, 0);
    const geo = new THREE.BufferGeometry();
    this.pos = new THREE.BufferAttribute(new Float32Array(6 * 4 * 3), 3); this.pos.setUsage(THREE.DynamicDrawUsage);
    this.uv = new THREE.BufferAttribute(new Float32Array(6 * 4 * 2), 2); this.uv.setUsage(THREE.DynamicDrawUsage);
    geo.setAttribute('position', this.pos); geo.setAttribute('aUv', this.uv);
    const idx: number[] = []; for (let i = 0; i < 6; i++) { const b = 4 * i; idx.push(b, b + 1, b + 2, b + 2, b + 1, b + 3); }
    geo.setIndex(idx);
    this.mesh = new THREE.Mesh(geo, new THREE.ShaderMaterial({
      uniforms: { uHalfW: { value: 0.3 } }, vertexShader: STAMP_VERT, fragmentShader: STAMP_FRAG, depthTest: false, depthWrite: false, side: THREE.DoubleSide,
      blending: THREE.CustomBlending, blendEquation: THREE.MaxEquation, blendSrc: THREE.OneFactor, blendDst: THREE.OneFactor,
    }));
    this.mesh.frustumCulled = false;
    this.scene.add(this.mesh);
    this.shiftMat = new THREE.ShaderMaterial({
      uniforms: { tSrc: { value: null }, uOff: { value: new THREE.Vector2() } },
      vertexShader: 'varying vec2 vUv; void main(){ vUv = uv; gl_Position = vec4(position.xy, 0.0, 1.0); }', fragmentShader: SHIFT_FRAG,
    });
    this.shift = new FullScreenQuad(this.shiftMat);
  }

  get texture(): THREE.Texture { return this.rt[this.cur].texture; }

  /** `contacts` = 6 x (x, z) wheel contact points this frame; `width` tread width (m). */
  update(r: THREE.WebGLRenderer, contacts: Float64Array, width: number, onGround: boolean): void {
    const rx = (contacts[4]! + contacts[6]!) / 2, rz = (contacts[5]! + contacts[7]!) / 2;
    const prevRT = r.getRenderTarget();
    if (!this.have || Math.abs(rx - this.origin.x) > this.size * 0.3 || Math.abs(rz - this.origin.y) > this.size * 0.3) {
      const nx = Math.round(rx), nz = Math.round(rz);
      const src = this.rt[this.cur], dst = this.rt[1 - this.cur];
      this.shiftMat.uniforms.tSrc!.value = src.texture;
      // texture u runs with +x, v with -z (camera up is -z)
      (this.shiftMat.uniforms.uOff!.value as THREE.Vector2).set((nx - this.origin.x) / this.size, -(nz - this.origin.y) / this.size);
      r.setRenderTarget(dst);
      if (this.have) this.shift.render(r); else { r.setClearColor(0x000000, 0); r.clear(); }
      this.cur = 1 - this.cur;
      this.origin.set(nx, nz);
      this.cam.position.set(nx, 50, nz); this.cam.lookAt(nx, 0, nz); this.cam.updateMatrixWorld();
    }
    if (!this.have) { this.last.set(contacts); this.have = true; r.setRenderTarget(prevRT); return; }
    const P = this.pos.array as Float32Array, U = this.uv.array as Float32Array, hw = width * 0.75; // 1.5 treads wide
    (this.mesh.material as THREE.ShaderMaterial).uniforms.uHalfW!.value = width / 2;
    let any = false;
    for (let s = 0; s < 2; s++) {
      // side heading (rear -> front wheel) and the front wheel's signed travel along it
      let fx = contacts[2 * s]! - contacts[2 * (4 + s)]!, fz = contacts[2 * s + 1]! - contacts[2 * (4 + s) + 1]!;
      const fl = Math.hypot(fx, fz) || 1; fx /= fl; fz /= fl;
      const dfx = contacts[2 * s]! - this.last[2 * s]!, dfz = contacts[2 * s + 1]! - this.last[2 * s + 1]!;
      if (Math.hypot(dfx, dfz) <= 3) this.alongF[s] = this.alongF[s]! + dfx * fx + dfz * fz;
      for (let k = 0; k < 3; k++) {
        const i = 2 * k + s;
        const ax = this.last[2 * i]!, az = this.last[2 * i + 1]!, bx = contacts[2 * i]!, bz = contacts[2 * i + 1]!;
        let dx = bx - ax, dz = bz - az; const len = Math.hypot(dx, dz);
        const o = 12 * i, q = 8 * i;
        if (!onGround || len < 1e-4 || len > 3) { P.fill(0, o, o + 12); continue; }
        any = true;
        // ground-referenced phase: this wheel sits behind the front one by their separation
        const a1d = this.alongF[s]! - Math.hypot(contacts[2 * s]! - bx, contacts[2 * s + 1]! - bz);
        const a0d = a1d - (dx * fx + dz * fz);
        const base = Math.floor(a1d / 1000) * 1000, a0 = a0d - base, a1 = a1d - base;
        dx /= len; dz /= len;
        const nx = -dz * hw, nz = dx * hw;
        P[o] = ax - nx; P[o + 1] = 0; P[o + 2] = az - nz; P[o + 3] = ax + nx; P[o + 4] = 0; P[o + 5] = az + nz;
        P[o + 6] = bx - nx; P[o + 7] = 0; P[o + 8] = bz - nz; P[o + 9] = bx + nx; P[o + 10] = 0; P[o + 11] = bz + nz;
        U[q] = 0; U[q + 1] = a0; U[q + 2] = 1; U[q + 3] = a0; U[q + 4] = 0; U[q + 5] = a1; U[q + 6] = 1; U[q + 7] = a1;
      }
    }
    this.last.set(contacts);
    if (!any) { r.setRenderTarget(prevRT); return; }
    this.pos.needsUpdate = true; this.uv.needsUpdate = true;
    const ac = r.autoClear; r.autoClear = false;
    r.setRenderTarget(this.rt[this.cur]);
    r.render(this.scene, this.cam);
    r.autoClear = ac;
    r.setRenderTarget(prevRT);
  }

  dispose(): void { this.rt[0].dispose(); this.rt[1].dispose(); this.shiftMat.dispose(); this.shift.dispose(); }
}
