// Image-based light for the Moon: no sky (black above the horizon), sunlit regolith below it, brightest toward the
// horizon where the ground is seen at grazing angles. Metals and glossy plastics need something to reflect; without
// it, brushed aluminium on the Moon renders as black. Intensity follows the sun (Scene3D sets environmentIntensity).
//
// Directional when given the sun: looking away from the sun (anti-sun azimuth) you see the lit faces of every grain
// and rock plus the opposition surge, so the ground and the far massifs are brightest there; looking toward the sun
// you see their shadowed sides, so that half is darker. The azimuthal mean is unchanged, so the intensity calibration
// in Scene3D still holds. A faint broken band of near boulders/crater rims along the horizon gives metals detail.
import * as THREE from 'three';

const FRAG = /* glsl */ `varying vec3 vD; uniform vec3 uSunH; uniform float uDir;
  float hh(float x){ return fract(sin(x * 91.17) * 43758.5453); }
  float n1(float x){ float i = floor(x), f = fract(x); f = f * f * (3.0 - 2.0 * f); return mix(hh(i), hh(i + 1.0), f); }
  void main(){
    vec3 d = normalize(vD);
    float y = d.y;
    vec2 h = normalize(d.xz + vec2(1e-5));
    float c = uDir * dot(h, uSunH.xz);               // +1 toward the sun, -1 away from it
    float az = atan(d.z, d.x);
    float grazing = smoothstep(-0.6, -0.01, y);
    // regolith: albedo ~0.12 under a full sun, brighter toward the horizon (opposition / grazing view)
    vec3 ground = vec3(0.36, 0.35, 0.33) * (0.75 + 0.45 * grazing);
    ground *= 1.0 - (0.2 + 0.35 * grazing) * c;
    // near boulders and crater rims break the horizon band up (lit/shadowed alternation)
    float rims = n1(az * 9.0) * 0.6 + n1(az * 31.0) * 0.4;
    ground *= mix(1.0, 0.7 + 0.6 * rims, smoothstep(-0.25, -0.01, y));
    // far massifs catch the sun as a thin bright band just above the horizon, its top edge ragged
    float top = 0.025 + 0.06 * (n1(az * 5.0) * 0.7 + n1(az * 17.0) * 0.3);
    vec3 band = vec3(0.30, 0.29, 0.28) * (1.0 - smoothstep(top * 0.6, top, y)) * step(0.0, y) * (1.0 - 0.75 * c);
    // Broad cool reflection gradients and narrow sun-side glints on machined edges.
    vec3 fill = vec3(0.14,0.28,0.53) * (0.16 + 0.84 * pow(1.0 - abs(y), 3.0));
    vec3 strip = vec3(1.0,0.73,0.42) * pow(max(0.0,c), 14.0) * exp(-abs(y - 0.09) * 18.0);
    gl_FragColor = vec4((y < 0.0 ? ground : band) + fill + 3.5*strip, 1.0);
  }`;

/** Renders the lunar environment into a PMREM texture; re-renders only when the sun has moved in azimuth. */
export class LunarEnvironment {
  private readonly scene = new THREE.Scene();
  private readonly mat: THREE.ShaderMaterial;
  private readonly pm: THREE.PMREMGenerator;
  private rt: THREE.WebGLRenderTarget | null = null;
  private readonly last = new THREE.Vector2(2, 2);

  constructor(renderer: THREE.WebGLRenderer) {
    this.mat = new THREE.ShaderMaterial({
      side: THREE.BackSide, depthWrite: false,
      uniforms: { uSunH: { value: new THREE.Vector3(1, 0, 0) }, uDir: { value: 0 } },
      vertexShader: 'varying vec3 vD; void main(){ vD = position; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }',
      fragmentShader: FRAG,
    });
    this.scene.add(new THREE.Mesh(new THREE.SphereGeometry(10, 64, 32), this.mat));
    this.pm = new THREE.PMREMGenerator(renderer);
  }

  get texture(): THREE.Texture { if (!this.rt) this.render(); return this.rt!.texture; }

  /** Sun direction (world, any length). Returns true when a new texture was made (assign it to scene.environment). */
  update(sx: number, sy: number, sz: number): boolean {
    const l = Math.hypot(sx, sz);
    if (l < 1e-4) return false;
    const hx = sx / l, hz = sz / l;
    if (this.rt && hx * this.last.x + hz * this.last.y > 0.9994) return false; // ~2 deg
    this.last.set(hx, hz);
    (this.mat.uniforms.uSunH!.value as THREE.Vector3).set(hx, 0, hz);
    // directionality fades as the sun climbs (a high sun lights every face alike)
    this.mat.uniforms.uDir!.value = 1 - Math.min(1, Math.max(0, sy / Math.hypot(sx, sy, sz) - 0.2) / 0.6);
    this.render();
    return true;
  }

  private render(): void {
    const old = this.rt;
    this.rt = this.pm.fromScene(this.scene, 0.02);
    old?.dispose();
  }

  dispose(): void { this.rt?.dispose(); this.pm.dispose(); this.mat.dispose(); }
}

/** One-shot environment (isotropic in azimuth unless a sun direction is given). */
export function lunarEnvironment(renderer: THREE.WebGLRenderer, sun?: THREE.Vector3): THREE.Texture {
  const env = new LunarEnvironment(renderer);
  if (sun) env.update(sun.x, sun.y, sun.z);
  return env.texture;
}
