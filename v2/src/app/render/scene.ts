// The 3D view: one WebGLRenderer, the CDLOD terrain, instanced rocks, the rover/cargo/site models, the sky, lights and
// overlays. Quality is set by tier (grid density, LOD reach, shadow map size, rock reach, horizon-mask resolution,
// detail shading); the governor moves between tiers to hold the frame rate. Pixel density is never touched.
// Per-frame work writes into preallocated objects only.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { F } from '../worker/frame.ts';
import type { StaticScene, TerrainData } from '../worker/protocol.ts';
import { CargoModels, RoverModel, ScoutModel, SiteModels } from './models.ts';
import { Overlays } from './overlays.ts';
import { Governor, TIERS, type Tier } from './quality.ts';
import { Rocks } from './rocks.ts';
import { Sky } from './sky.ts';
import { TerrainRenderer } from './terrain.ts';

export type CameraMode = 'chase' | 'free' | 'top';

export class Scene3D {
  readonly renderer: THREE.WebGLRenderer;
  readonly scene = new THREE.Scene();
  readonly camera: THREE.PerspectiveCamera;
  readonly controls: OrbitControls;
  readonly governor: Governor;
  readonly terrain: TerrainRenderer;
  readonly overlays: Overlays;
  tier: Tier;
  camMode: CameraMode = 'chase';
  /** draw calls and triangles of the last frame */
  calls = 0; tris = 0;

  private readonly sun = new THREE.DirectionalLight(0xfff6ea, 3);
  private readonly hemi = new THREE.HemisphereLight(0x223044, 0x0c0b0a, 0.15);
  private readonly rocks: Rocks | null;
  private readonly rover = new RoverModel();
  private readonly cargo: CargoModels;
  private readonly site: SiteModels;
  private readonly scout = new ScoutModel();
  private readonly sky = new Sky();
  private readonly horizon: Worker | null;
  private horizonId = 0; private horizonRes = 0;
  private readonly lastSun = new THREE.Vector3(0, -1, 0);
  private readonly focus = new THREE.Vector3(); private readonly lastFocus = new THREE.Vector3(); private followed = false;
  private readonly tmp = new THREE.Vector3(); private readonly tmp2 = new THREE.Vector3();
  private readonly lightRot = new THREE.Matrix4(); private readonly lightInv = new THREE.Matrix4();
  private readonly up = new THREE.Vector3(0, 1, 0); private readonly origin = new THREE.Vector3();
  private readonly headDir = new THREE.Vector3();
  private exposure = 1;

  constructor(canvas: HTMLCanvasElement, data: TerrainData, sc: StaticScene, startTier: number) {
    const t0 = TIERS[startTier]!;
    this.renderer = new THREE.WebGLRenderer({ canvas, antialias: t0.msaa, powerPreference: 'high-performance', stencil: false });
    this.renderer.setPixelRatio(Math.min(2, window.devicePixelRatio || 1)); // fixed: the governor never changes it
    this.renderer.outputColorSpace = THREE.SRGBColorSpace;
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    this.renderer.info.autoReset = true;
    this.scene.background = new THREE.Color(0x000000);

    this.camera = new THREE.PerspectiveCamera(55, 1, 0.5, 6000);
    this.controls = new OrbitControls(this.camera, canvas);
    this.controls.enableDamping = true; this.controls.dampingFactor = 0.12;
    this.controls.maxPolarAngle = Math.PI * 0.495; this.controls.minDistance = 6; this.controls.maxDistance = 1800;
    this.controls.addEventListener('start', () => { if (this.camMode === 'top') this.camMode = 'chase'; });

    this.terrain = new TerrainRenderer(data, this.renderer.capabilities.getMaxAnisotropy());
    this.scene.add(this.terrain.mesh);
    this.rocks = data.rocks ? new Rocks(data.rocks) : null;
    if (this.rocks) this.scene.add(this.rocks.mesh);
    const heightAt = (x: number, z: number): number => this.terrain.heightAt(x, z);
    this.cargo = new CargoModels(sc);
    this.site = new SiteModels(sc, heightAt);
    this.overlays = new Overlays(heightAt, sc.site.relay);
    this.scene.add(this.rover.root, this.cargo.root, this.site.root, this.scout.root, this.sky.root, this.overlays.root, this.sun, this.sun.target, this.hemi);
    this.sun.shadow.bias = -0.0004; this.sun.shadow.normalBias = 0.6;

    const u = this.terrain.uniforms;
    (u.uEarthDir!.value as THREE.Vector3).copy(this.sky.earthDir);
    const P = sc.site.pad, D = sc.site.dock;
    (u.uPad!.value as THREE.Vector4).set(P.x, P.z, 60, 0.05);
    (u.uDock!.value as THREE.Vector4).set(D.x, D.z, 9, 0.08);

    // start behind the rover
    const s = sc.site.start;
    const y0 = this.terrain.heightAt(s.x, s.z);
    this.controls.target.set(s.x, y0 + 2, s.z);
    this.camera.position.set(s.x - 26, y0 + 13, s.z + 18);
    this.lastFocus.copy(this.controls.target);

    this.horizon = typeof Worker !== 'undefined' ? new Worker(new URL('../worker/horizon.worker.ts', import.meta.url), { type: 'module' }) : null;
    if (this.horizon) {
      this.horizon.postMessage({ type: 'grid', grid: { n: data.n, spacing: data.spacing, half: data.half, h: data.h, maxH: data.maxH } });
      this.horizon.onmessage = (e: MessageEvent<{ type: 'mask'; id: number; res: number; mask: Uint8Array }>) => {
        if (e.data.type === 'mask' && e.data.res === this.horizonRes) this.terrain.setHorizon(e.data.mask, e.data.res);
      };
    }

    this.governor = new Governor(startTier);
    this.tier = t0;
    this.applyTier(t0);
  }

  /** Applies a tier's feature set. Shadow on/off and map size changes recompile the lit materials once. */
  applyTier(t: Tier): void {
    const prev = this.tier;
    this.tier = t;
    this.terrain.setTier(t);
    this.rocks?.setTier(t.rockRadius, t.rockMax);
    const shadows = t.shadow > 0;
    if (shadows !== this.renderer.shadowMap.enabled || (shadows && this.sun.shadow.mapSize.x !== t.shadow) || prev === t) {
      this.renderer.shadowMap.enabled = shadows;
      this.sun.castShadow = shadows;
      this.sun.shadow.mapSize.set(Math.max(1, t.shadow), Math.max(1, t.shadow));
      this.sun.shadow.map?.dispose(); this.sun.shadow.map = null;
      const c = this.sun.shadow.camera;
      c.left = -t.shadowReach; c.right = t.shadowReach; c.top = t.shadowReach; c.bottom = -t.shadowReach;
      c.near = 1; c.far = 2400; c.updateProjectionMatrix();
      this.scene.traverse((o) => {
        const m = (o as THREE.Mesh).material as THREE.Material | THREE.Material[] | undefined;
        if (Array.isArray(m)) for (const x of m) x.needsUpdate = true; else if (m) m.needsUpdate = true;
      });
    }
    if (this.horizonRes !== t.horizon) { this.horizonRes = t.horizon; this.lastSun.set(0, -1, 0); }
  }

  setTierIndex(i: number): void { if (this.governor.set(i)) this.applyTier(TIERS[this.governor.tier]!); }

  resize(w: number, h: number): void {
    this.renderer.setSize(w, h, false);
    this.camera.aspect = w / Math.max(1, h); this.camera.updateProjectionMatrix();
  }

  setCamMode(m: CameraMode): void {
    this.camMode = m;
    if (m === 'top') {
      const t = this.controls.target;
      this.camera.position.set(t.x + 0.01, t.y + 220, t.z + 0.01);
    }
  }

  /** Draws one frame from the blended sim frame `f`. `dtMs` is the wall time since the last frame. */
  render(f: Float64Array, dtMs: number, linked: boolean): void {
    if (this.governor.sample(dtMs)) this.applyTier(TIERS[this.governor.tier]!);
    const night = f[F.night]! > 0.5;
    const sx = f[F.sun]!, sy = f[F.sun + 1]!, sz = f[F.sun + 2]!, frac = f[F.sun + 3]!;

    // camera follow: move target and camera by the rover's motion so the orbit offset is kept
    this.focus.set(f[F.x]!, f[F.y]! + 2, f[F.z]!);
    if (this.camMode !== 'free') {
      if (!this.followed) { this.lastFocus.copy(this.focus); this.followed = true; }
      this.tmp.subVectors(this.focus, this.lastFocus);
      if (this.tmp.lengthSq() > 400 * 400) { // teleport (restart): re-frame
        this.controls.target.copy(this.focus);
        this.camera.position.set(this.focus.x - 26, this.focus.y + 11, this.focus.z + 18);
      } else { this.controls.target.add(this.tmp); this.camera.position.add(this.tmp); }
    }
    this.lastFocus.copy(this.focus);
    this.controls.update();
    // keep the camera above the ground
    const gy = this.terrain.heightAt(this.camera.position.x, this.camera.position.z) + 1.5;
    if (this.camera.position.y < gy) this.camera.position.y = gy;
    this.camera.updateMatrixWorld();

    // sun: light direction, colour by visible fraction, shadow camera centred on the target with texel snapping
    const fx = this.controls.target.x, fz = this.controls.target.z, fy = this.terrain.heightAt(fx, fz);
    const sunUp = sy > -0.05 && frac > 0.001;
    this.sun.visible = sunUp;
    this.sun.intensity = 3.2 * frac;
    const u = this.terrain.uniforms;
    (u.uSunDir!.value as THREE.Vector3).set(sx, sy, sz);
    (u.uSunColor!.value as THREE.Color).setRGB(3.2 * frac, 3.1 * frac, 2.95 * frac);
    if (sunUp && this.sun.castShadow) {
      this.tmp.set(sx, sy, sz).normalize();
      this.lightRot.lookAt(this.origin, this.tmp, this.up.set(0, 1, 0));
      this.lightInv.copy(this.lightRot).invert();
      const texel = (2 * this.tier.shadowReach) / this.tier.shadow;
      this.tmp2.set(fx, fy, fz).applyMatrix4(this.lightInv);
      this.tmp2.x = Math.round(this.tmp2.x / texel) * texel; this.tmp2.y = Math.round(this.tmp2.y / texel) * texel;
      this.tmp2.applyMatrix4(this.lightRot);
      this.sun.target.position.copy(this.tmp2);
      this.sun.position.copy(this.tmp2).addScaledVector(this.tmp, 1000);
    } else {
      this.sun.target.position.set(fx, fy, fz);
      this.sun.position.set(fx + sx * 1000, fy + sy * 1000, fz + sz * 1000);
    }
    this.sun.target.updateMatrixWorld();
    // horizon mask: new request once the sun has moved ~0.4 deg
    if (this.horizon && this.lastSun.x * sx + this.lastSun.y * sy + this.lastSun.z * sz < 0.99997 && sy > -0.2) {
      this.lastSun.set(sx, sy, sz);
      this.horizon.postMessage({ type: 'sun', res: this.horizonRes, sun: [sx, sy, sz], id: ++this.horizonId });
    }

    // exposure eases toward night levels; a little sky fill so shadowed faces are not pure black
    const target = frac > 0.05 ? 1.0 : 1.6;
    this.exposure += (target - this.exposure) * Math.min(1, dtMs / 1500);
    this.renderer.toneMappingExposure = this.exposure;
    this.hemi.intensity = 0.05 + 0.12 * frac;

    // models
    this.rover.update(f, night);
    this.cargo.update(f);
    this.site.update(f);
    this.scout.update(f);
    this.rocks?.update(fx, fz);
    // headlight in the terrain shader (the SpotLight lights the models)
    const hl = this.rover.headlight;
    hl.getWorldPosition(this.tmp); hl.target.getWorldPosition(this.headDir);
    (u.uHeadPos!.value as THREE.Vector3).copy(this.tmp);
    (u.uHeadDir!.value as THREE.Vector3).copy(this.headDir.sub(this.tmp).normalize());
    u.uHeadI!.value = night ? 1 : 0;
    u.uShowLod!.value = this.overlays.on.lod ? 1 : 0;
    this.overlays.update(f, linked);
    this.sky.update(this.camera.position, sx, sy, sz, frac);
    this.terrain.update(this.camera, fx, fz);

    this.renderer.render(this.scene, this.camera);
    this.calls = this.renderer.info.render.calls; this.tris = this.renderer.info.render.triangles;
  }

  dispose(): void {
    this.horizon?.terminate();
    this.controls.dispose();
    this.renderer.dispose();
  }
}
