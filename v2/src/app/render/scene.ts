// The 3D view: one WebGLRenderer, the CDLOD terrain, the far massifs, instanced rocks and pebbles, the rover/cargo/site
// models, wheel dust and tracks, the sky, lights and overlays, then the HDR post chain (AO, bloom, lens, grade).
// Quality is set by tier (grid density, LOD reach, shadow maps, rock reach, post features, particle budgets); the
// governor moves between tiers to hold the frame rate. Pixel density is never touched (except for a still capture).
// Per-frame work writes into preallocated objects only.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { SN } from '../../params/sensors.ts';
import { NOSE, VFOV } from '../../systems/optics.ts';
import { G } from '../../params/vehicle.ts';
import { CARGO_STRIDE, F } from '../worker/frame.ts';
import type { StaticScene, TerrainData } from '../worker/protocol.ts';
import { Dust } from './dust.ts';
import { LunarEnvironment } from './envmap.ts';
import { Massifs } from './massifs.ts';
import { CargoModels, RoverModel, SiteModels, type ServiceState } from './models.ts';
import { Overlays } from './overlays.ts';
import { Post } from './post.ts';
import { Governor, TIERS, type Tier } from './quality.ts';
import { Rocks } from './rocks.ts';
import { Sky } from './sky.ts';
import { TerrainRenderer } from './terrain.ts';
import { Tracks } from './tracks.ts';

export type CameraMode = 'nose' | 'chase' | 'hero' | 'free' | 'top';

// Every built-in material writes a clamped radiance: a grazing GGX highlight can overflow the half-float target to
// Inf, which bloom then smears into a black box.
THREE.ShaderChunk.opaque_fragment = THREE.ShaderChunk.opaque_fragment.replace('vec4( outgoingLight,', 'vec4( clamp( outgoingLight, 0.0, 3.0e4 ),');

const FAR_REACH = 420; // m, half-size of the wide shadow map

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

  private readonly sun = new THREE.DirectionalLight(0xffe6c9, 3); // warm key for the cinematic display
  /** wide, coarse shadow map for the terrain far field: casts only (intensity 0), the terrain shader multiplies it in */
  private readonly sunFar = new THREE.DirectionalLight(0xffffff, 0);
  /** earthshine: a faint blue-white key from the Earth's direction, the only light in the lunar night */
  private readonly earth = new THREE.DirectionalLight(0xa8bcff, 0.05);
  /** light bounced off the sunlit regolith onto the undersides of the models */
  private readonly bounce = new THREE.HemisphereLight(0x9aa3b0, 0xb0a99e, 0.1); // grey sky side, warm regolith ground side (no blue cast)
  private readonly rocks: Rocks | null;
  private readonly rover = new RoverModel();
  private readonly cargo: CargoModels;
  private readonly site: SiteModels;
  private readonly sky = new Sky();
  private readonly massifs: Massifs;
  private readonly dust = new Dust(12000);
  private tracks: Tracks | null = null;
  private post: Post | null = null; private postSamples = -1;
  /** sun-aware reflection map (re-rendered when the sun moves ~2 deg) */
  private readonly env: LunarEnvironment;
  private readonly horizon: Worker | null;
  private horizonId = 0; private horizonRes = 0;
  private readonly lastSun = new THREE.Vector3(0, -1, 0);
  private readonly focus = new THREE.Vector3(); private readonly lastFocus = new THREE.Vector3(); private chaseInit = false;
  private dragging = false;
  private chaseHeading = 0;
  private readonly reducedMotion = window.matchMedia('(prefers-reduced-motion: reduce)');
  private blend = 1;
  private fromFov = 55;
  private readonly fromOrbit = new THREE.Spherical();
  private readonly toOrbit = new THREE.Spherical();
  private readonly fromTarget = new THREE.Vector3();
  private readonly endPosition = new THREE.Vector3();
  private readonly endRotation = new THREE.Quaternion();
  private lastSimTime = -1;
  private readonly tmp = new THREE.Vector3(); private readonly tmp2 = new THREE.Vector3();
  private readonly lightRot = new THREE.Matrix4(); private readonly lightInv = new THREE.Matrix4();
  private readonly up = new THREE.Vector3(0, 1, 0); private readonly origin = new THREE.Vector3();
  private readonly headDir = new THREE.Vector3();
  private readonly q = new THREE.Quaternion(); private readonly fwd = new THREE.Vector3();
  private readonly heroPos = new THREE.Vector3(); private readonly heroLook = new THREE.Vector3(); private heroInit = false;
  private readonly contacts = new Float64Array(12); private readonly lastContacts = new Float64Array(12); private haveContacts = false;
  private readonly cv = new THREE.Vector3();
  private exposure = 0.78; private clock = 0;
  private w = 1; private h = 1;
  private pendingCapture = 0;
  private farFrame = 0;

  constructor(canvas: HTMLCanvasElement, data: TerrainData, sc: StaticScene, startTier: number) {
    const t0 = TIERS[startTier]!;
    this.renderer = new THREE.WebGLRenderer({ canvas, antialias: t0.msaa && !t0.post, powerPreference: 'high-performance', stencil: false });
    this.renderer.setPixelRatio(Math.min(2, window.devicePixelRatio || 1)); // fixed: the governor never changes it
    this.renderer.outputColorSpace = THREE.SRGBColorSpace;
    this.renderer.toneMapping = THREE.AgXToneMapping;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    this.renderer.info.autoReset = false; // summed over every pass of a frame (shadow, tracks, post), reset after reading
    this.scene.background = new THREE.Color(0x000000);
    this.env = new LunarEnvironment(this.renderer);
    this.scene.environment = this.env.texture;

    this.camera = new THREE.PerspectiveCamera(55, 1, 0.5, 12000);
    this.controls = new OrbitControls(this.camera, canvas);
    this.controls.enableDamping = false; this.controls.enablePan = false; this.controls.dampingFactor = 0.12;
    this.controls.maxPolarAngle = Math.PI * 0.495; this.controls.minDistance = 7; this.controls.maxDistance = 1800;
    this.controls.addEventListener('start', () => {
      if (this.camMode === 'top') this.setCamMode('free');
      this.blend = 1;
      this.dragging = true;
    });
    this.controls.addEventListener('end', () => { this.dragging = false; });

    this.terrain = new TerrainRenderer(data, this.renderer.capabilities.getMaxAnisotropy());
    this.scene.add(this.terrain.mesh);
    const heightAt = (x: number, z: number): number => this.terrain.heightAt(x, z);
    this.rocks = data.rocks ? new Rocks(data.rocks, heightAt) : null;
    if (this.rocks) this.scene.add(this.rocks.mesh);
    this.massifs = new Massifs(data);
    this.cargo = new CargoModels(sc);
    this.rover.clamps.setTypes(sc.cargo.map((c) => c.type));
    this.site = new SiteModels(sc, heightAt);
    this.overlays = new Overlays(heightAt, sc.site.relay);
    this.scene.add(this.rover.root, this.cargo.root, this.site.root, this.sky.root, this.overlays.root, this.massifs.mesh, this.dust.points,
      this.sun, this.sun.target, this.sunFar, this.sunFar.target, this.earth, this.earth.target, this.bounce);
    // tight bias: under a grazing polar sun the small rocks' long shadows are the look, so no peter-panning
    this.sun.shadow.bias = -0.0001; this.sun.shadow.normalBias = 0.055;
    // wide map: 0.5 m normal bias. 2.5 m lifted the ground above most of the 3 m pad berm, so only its crest bulges
    // shadowed (a jagged polygon on the pad) and the near map's edge cut a blocky wedge outside the rim
    this.sunFar.shadow.bias = -0.0008; this.sunFar.shadow.normalBias = 0.5;

    const u = this.terrain.uniforms;
    (u.uEarthDir!.value as THREE.Vector3).copy(this.sky.earthDir);
    (this.massifs.uniforms.uEarthDir!.value as THREE.Vector3).copy(this.sky.earthDir);
    const P = sc.site.pad, D = sc.site.dock;
    (u.uPad!.value as THREE.Vector4).set(P.x, P.z, 60, 0.05);
    (u.uDock!.value as THREE.Vector4).set(D.x, D.z, 9, 0.08);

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
    this.rocks?.setTier(t.rockRadius, t.rockMax, t.pebbles);
    // post chain (created on first need; the MSAA sample count is fixed per target, so a change rebuilds it)
    if (t.post && (!this.post || this.postSamples !== t.samples)) {
      this.post?.dispose();
      this.post = new Post(this.renderer, this.scene, this.camera, t.samples); this.postSamples = t.samples;
      this.post.setSize(this.w, this.h);
    }
    if (!t.post && this.post) { this.post.dispose(); this.post = null; this.postSamples = -1; } // low tier: drop the HDR chain
    this.post?.setTier(t);
    this.dust.setBudget(t.dust);
    this.rover.setDetail(t.post);
    if (t.tracks > 0 && this.tracks?.res !== t.tracks) { this.tracks?.dispose(); this.tracks = new Tracks(t.tracks, t.tracks >= 4096 ? 160 : t.tracks >= 2048 ? 320 : 160); this.haveContacts = false; }
    if (t.tracks === 0 && this.tracks) { this.tracks.dispose(); this.tracks = null; }
    const tu = this.terrain.uniforms;
    tu.uTrack!.value = this.tracks?.texture ?? null;
    if (!this.tracks) (tu.uTrackRect!.value as THREE.Vector4).set(0, 0, 0, 0);

    const shadows = t.shadow > 0, far = shadows && t.farShadow > 0;
    if (shadows !== this.renderer.shadowMap.enabled || (shadows && this.sun.shadow.mapSize.x !== t.shadow) || far !== this.sunFar.castShadow
      || (far && this.sunFar.shadow.mapSize.x !== t.farShadow) || prev === t) {
      this.renderer.shadowMap.enabled = shadows;
      this.sun.castShadow = shadows;
      this.sun.shadow.mapSize.set(Math.max(1, t.shadow), Math.max(1, t.shadow));
      this.sun.shadow.map?.dispose(); this.sun.shadow.map = null;
      const c = this.sun.shadow.camera;
      c.left = -t.shadowReach; c.right = t.shadowReach; c.top = t.shadowReach; c.bottom = -t.shadowReach;
      c.near = 1; c.far = 900; c.updateProjectionMatrix();
      this.sunFar.castShadow = far;
      this.sunFar.shadow.mapSize.set(Math.max(1, t.farShadow), Math.max(1, t.farShadow));
      this.sunFar.shadow.map?.dispose(); this.sunFar.shadow.map = null;
      const cf = this.sunFar.shadow.camera;
      cf.left = -FAR_REACH; cf.right = FAR_REACH; cf.top = FAR_REACH; cf.bottom = -FAR_REACH;
      cf.near = 1; cf.far = 3000; cf.updateProjectionMatrix();
      this.scene.traverse((o) => {
        const m = (o as THREE.Mesh).material as THREE.Material | THREE.Material[] | undefined;
        if (Array.isArray(m)) for (const x of m) x.needsUpdate = true; else if (m) m.needsUpdate = true;
      });
    }
    if (this.horizonRes !== t.horizon) { this.horizonRes = t.horizon; this.lastSun.set(0, -1, 0); }
  }

  setTierIndex(i: number): void { if (this.governor.set(i)) this.applyTier(TIERS[this.governor.tier]!); }

  resize(w: number, h: number): void {
    // the window may have moved to a screen with another pixel density (or the page was zoomed)
    const dpr = Math.min(2, window.devicePixelRatio || 1);
    if (dpr !== this.renderer.getPixelRatio() && !this.pendingCapture) this.renderer.setPixelRatio(dpr);
    this.renderer.setSize(w, h, false);
    if (this.camera.aspect !== w / Math.max(1, h)) this.chaseInit = false;
    this.camera.aspect = w / Math.max(1, h); this.camera.updateProjectionMatrix();
    const pr = this.renderer.getPixelRatio();
    this.w = Math.round(w * pr); this.h = Math.round(h * pr);
    this.post?.setSize(this.w, this.h);
  }

  /** Radiator louvers, dust covers and dust, failed LRUs and the swap under way, for the rover's service kit. */
  setService(s: ServiceState): void { this.rover.service.setState(s); }

  setCamMode(m: CameraMode): void {
    if (this.camMode === m) return;
    if (this.camMode === 'hero') this.controls.target.copy(this.heroLook);
    this.fromFov = this.camera.fov;
    this.fromTarget.copy(this.controls.target);
    this.fromOrbit.setFromVector3(this.tmp.subVectors(this.camera.position, this.fromTarget));
    // A fixed onboard lens cuts directly in and out. A travelling camera
    // would pass through the rover and expose scenery outside its view.
    this.blend = this.reducedMotion.matches || m === 'nose' || this.camMode === 'nose' ? 1 : 0;
    this.renderer.domElement.style.clipPath = '';
    this.renderer.domElement.style.visibility = '';
    this.camMode = m;
    this.controls.enabled = m !== 'hero' && m !== 'nose';
    this.controls.minDistance = m === 'chase' ? 7 : 4;
    this.controls.enablePan = m === 'free';
    this.controls.enableDamping = m === 'free';
    this.dragging = false;
    this.chaseInit = false;
    this.heroInit = false;
    if (m !== 'hero' && this.camera.fov !== 55) { this.camera.fov = 55; this.camera.updateProjectionMatrix(); }
    if (m === 'top') {
      const t = this.controls.target.copy(this.focus);
      this.camera.position.set(t.x + 0.01, t.y + 220, t.z + 0.01);
    }
  }

  /** Saves a PNG of the next frame rendered at `scale` times the screen resolution. */
  async capture(scale = 2): Promise<void> { this.pendingCapture = Math.max(1, Math.min(4, scale)); }

  private doCapture(): void {
    const r = this.renderer, pr = r.getPixelRatio(), size = r.getSize(new THREE.Vector2());
    // cap the supersampled buffer at the GPU's texture limit (8K): a bigger HDR MSAA target runs out of memory
    const k = Math.max(1, Math.min(this.pendingCapture, Math.min(r.capabilities.maxTextureSize, 8192) / (Math.max(size.x, size.y) * pr)));
    this.pendingCapture = 0;
    r.setPixelRatio(pr * k); r.setSize(size.x, size.y, false);
    this.post?.setSize(Math.round(size.x * pr * k), Math.round(size.y * pr * k));
    if (this.post) this.post.render(this.clock); else r.render(this.scene, this.camera);
    r.domElement.toBlob((b) => {
      if (!b) return;
      const a = document.createElement('a'); a.href = URL.createObjectURL(b);
      a.download = `aegis-${new Date().toISOString().replace(/[:.]/g, '-')}.png`; a.click();
      setTimeout(() => URL.revokeObjectURL(a.href), 5000);
    }, 'image/png');
    r.setPixelRatio(pr); r.setSize(size.x, size.y, false);
    this.post?.setSize(this.w, this.h);
  }

  /** Chase uses the chassis heading, even when stopped or backing up. Rotate
   * the camera offset with the rover, keeping zoom and elevation independent.
   * A temporary orbit springs back along the shortest arc after release. */
  private chaseCam(f: Float64Array, dtMs: number): void {
    this.q.set(f[F.qx]!, f[F.qy]!, f[F.qz]!, f[F.qw]!);
    this.fwd.set(1, 0, 0).applyQuaternion(this.q);
    const heading = Math.hypot(this.fwd.x, this.fwd.z) > 1e-5
      ? Math.atan2(-this.fwd.z, -this.fwd.x) : this.chaseHeading;
    const reset = !this.chaseInit || this.focus.distanceToSquared(this.lastFocus) > 400 ** 2;
    const offset = this.tmp.subVectors(this.camera.position, this.controls.target);
    // Leave room for the rover between the telemetry and mission controls on phones.
    const framing = Math.max(1, 0.72 / Math.max(0.25, this.camera.aspect));
    const radius = reset ? 12.8 * framing : Math.hypot(offset.x, offset.z);
    const height = reset ? 2.95 * framing : offset.y;
    let angle = heading;
    if (!reset) {
      const delta = Math.atan2(offset.z, offset.x) - this.chaseHeading;
      const orbit = Math.atan2(Math.sin(delta), Math.cos(delta));
      angle += orbit * (this.dragging ? 1 : this.reducedMotion.matches ? 0 : Math.exp(-dtMs / 220));
    }
    this.chaseHeading = heading;
    this.chaseInit = true;
    this.controls.target.copy(this.focus);
    this.camera.position.set(this.focus.x + radius * Math.cos(angle), this.focus.y + height,
      this.focus.z + radius * Math.sin(angle));
  }

  private noseCam(f: Float64Array): void {
    const cam = this.camera, canvas = this.renderer.domElement;
    this.q.set(f[F.qx]!, f[F.qy]!, f[F.qz]!, f[F.qw]!);
    cam.position.set(NOSE, SN.camHeight, 0).applyQuaternion(this.q).add(this.tmp.set(f[F.x]!, f[F.y]!, f[F.z]!));
    cam.quaternion.copy(this.q);
    cam.rotateY(-Math.PI / 2); cam.rotateX(SN.camTilt);
    // Display the entire sensor at its native aspect ratio on any screen.
    const fov = THREE.MathUtils.radToDeg(2 * Math.atan(Math.tan(VFOV / 2) * Math.max(1, SN.camAspect / cam.aspect)));
    if (cam.fov !== fov) { cam.fov = fov; cam.updateProjectionMatrix(); }
    const v = 50 * Math.max(0, 1 - cam.aspect / SN.camAspect), h = 50 * Math.max(0, 1 - SN.camAspect / cam.aspect);
    canvas.style.clipPath = `inset(${v}% ${h}%)`;
    canvas.style.visibility = f[F.cameraOn] ? '' : 'hidden';
    this.controls.target.copy(this.focus);
  }

  /** Hero view: low rear three-quarter angle, long lens, lagging softly so turns swing the view. */
  private heroCam(f: Float64Array, dtMs: number): void {
    this.q.set(f[F.qx]!, f[F.qy]!, f[F.qz]!, f[F.qw]!);
    this.fwd.set(1, 0, 0).applyQuaternion(this.q); this.fwd.y = 0;
    if (this.fwd.lengthSq() < 1e-6) this.fwd.set(1, 0, 0); this.fwd.normalize();
    const x = f[F.x]!, y = f[F.y]!, z = f[F.z]!;
    const framing = Math.max(1, 0.86 / Math.max(0.25, this.camera.aspect));
    const back = (G.bodyLength + 6.8) * framing, side = G.bodyWidth * 1.92 * framing;
    this.tmp.set(x - this.fwd.x * back + this.fwd.z * side, 0, z - this.fwd.z * back - this.fwd.x * side);
    this.tmp.y = Math.max(y + G.deckUnderY * 0.79, this.terrain.heightAt(this.tmp.x, this.tmp.z) + 1.6);
    this.tmp2.set(x + this.fwd.x * G.bodyLength * 0.16, y + G.deckUnderY * 0.68, z + this.fwd.z * G.bodyLength * 0.16);
    const a = this.heroInit ? 1 - Math.exp(-dtMs / 450) : 1, b = this.heroInit ? 1 - Math.exp(-dtMs / 160) : 1;
    this.heroPos.lerp(this.tmp, a); this.heroLook.lerp(this.tmp2, b);
    if (!this.heroInit) { this.heroPos.copy(this.tmp); this.heroLook.copy(this.tmp2); this.heroInit = true; }
    this.camera.position.copy(this.heroPos);
    this.camera.position.y = Math.max(this.camera.position.y, this.terrain.heightAt(this.heroPos.x, this.heroPos.z) + 1.2);
    const shake = this.reducedMotion.matches ? 0 : Math.min(1, Math.abs(f[F.speed]!) / 2) * 0.025;
    this.camera.position.y += Math.sin(this.clock * 13.1) * shake + Math.sin(this.clock * 7.3) * shake * 0.6;
    this.camera.lookAt(this.heroLook);
    if (this.camera.fov !== 38) { this.camera.fov = 38; this.camera.updateProjectionMatrix(); }
    this.controls.target.set(x, y + 2, z);
  }

  // Travel on an arc around the subject, never through the chassis. Keep
  // the controls at the destination pose so zoom and orbit don't accumulate.
  private blendView(dtMs: number): void {
    this.blend = Math.min(1, this.blend + dtMs / 620);
    if (this.blend === 1) return;
    const t = THREE.MathUtils.smootherstep(this.blend, 0, 1);
    const target = this.camMode === 'hero' ? this.heroLook : this.controls.target;
    this.endPosition.copy(this.camera.position);
    this.endRotation.copy(this.camera.quaternion);
    const a = this.fromOrbit, b = this.toOrbit.setFromVector3(this.tmp.subVectors(this.endPosition, target));
    const turn = b.theta - a.theta;
    b.theta = a.theta + t * Math.atan2(Math.sin(turn), Math.cos(turn));
    b.phi = THREE.MathUtils.lerp(a.phi, b.phi, t);
    b.radius = a.radius * Math.pow(b.radius / Math.max(0.001, a.radius), t);
    this.tmp.lerpVectors(this.fromTarget, target, t);
    const pos = this.camera.position.setFromSpherical(b).add(this.tmp);
    pos.y = Math.max(pos.y, this.terrain.heightAt(pos.x, pos.z) + 1.2);
    this.camera.lookAt(this.tmp);
    this.camera.fov = THREE.MathUtils.lerp(this.fromFov, this.camera.fov, t);
    this.camera.updateProjectionMatrix();
  }

  /** Draws one frame from the blended sim frame `f`. `dtMs` is the wall time since the last frame. */
  render(f: Float64Array, dtMs: number, linked: boolean): void {
    if (this.governor.sample(dtMs)) this.applyTier(TIERS[this.governor.tier]!);
    // Pause physical effects with the simulation. User camera gestures still
    // use wall time, and time warp cannot amplify spray velocities.
    const elapsed = f[F.t]! - this.lastSimTime;
    const dt = elapsed > 0 ? Math.min(0.1, dtMs / 1000) : 0;
    this.lastSimTime = f[F.t]!;
    this.clock += dt;
    const night = f[F.night]! > 0.5;
    const sx = f[F.sun]!, sy = f[F.sun + 1]!, sz = f[F.sun + 2]!, frac = f[F.sun + 3]!;

    this.focus.set(f[F.x]!, f[F.y]! + G.deckUnderY * 0.9, f[F.z]!);
    if (this.camMode === 'nose') {
      this.noseCam(f);
    } else if (this.camMode === 'hero') {
      this.heroCam(f, dtMs);
    } else {
      if (this.camMode === 'chase') this.chaseCam(f, dtMs);
      if (this.camMode === 'top') {
        this.camera.position.add(this.tmp.subVectors(this.focus, this.controls.target));
        this.controls.target.copy(this.focus);
      }
      this.controls.update();
      // keep the camera above the ground
      const gy = this.terrain.heightAt(this.camera.position.x, this.camera.position.z) + 1.2;
      if (this.camera.position.y < gy) {
        this.camera.position.y = gy;
        this.camera.lookAt(this.controls.target);
      }
    }
    this.lastFocus.copy(this.focus);
    const endFov = this.camera.fov;
    if (this.blend < 1) this.blendView(dtMs);
    this.camera.updateMatrixWorld();

    // sun: light direction, colour by visible fraction, shadow cameras centred on the target with texel snapping
    const fx = this.controls.target.x, fz = this.controls.target.z, fy = this.terrain.heightAt(fx, fz);
    const sunUp = sy > -0.05 && frac > 0.001;
    // lights stay in the scene (toggling visibility changes the light count and recompiles every lit program at
    // sunrise/sunset); intensity carries the day/night switch. Models use three's Lambert (albedo/pi): x pi keeps
    // them in the same radiance units as the terrain shader (albedo x E, no 1/pi), so a boulder and the regolith of
    // equal albedo read equally bright.
    this.sun.intensity = sunUp ? 3.2 * Math.PI * frac : 0;
    const u = this.terrain.uniforms;
    (u.uSunDir!.value as THREE.Vector3).set(sx, sy, sz);
    (u.uSunColor!.value as THREE.Color).setRGB(3.7 * frac, 3.12 * frac, 2.56 * frac);
    this.tmp.set(sx, sy, sz).normalize();
    this.lightRot.lookAt(this.origin, this.tmp, this.up.set(0, 1, 0));
    this.lightInv.copy(this.lightRot).invert();
    const place = (l: THREE.DirectionalLight, reach: number, res: number): void => {
      if (sunUp && l.castShadow) {
        const texel = (2 * reach) / res;
        this.tmp2.set(fx, fy, fz).applyMatrix4(this.lightInv);
        this.tmp2.x = Math.round(this.tmp2.x / texel) * texel; this.tmp2.y = Math.round(this.tmp2.y / texel) * texel;
        this.tmp2.applyMatrix4(this.lightRot);
        l.target.position.copy(this.tmp2);
      } else l.target.position.set(fx, fy, fz);
      l.position.copy(l.target.position).addScaledVector(this.tmp, l === this.sun ? 400 : 1400);
      l.target.updateMatrixWorld();
    };
    place(this.sun, this.tier.shadowReach, Math.max(1, this.tier.shadow));
    place(this.sunFar, FAR_REACH, Math.max(1, this.tier.farShadow));
    // the wide map (0.2 m texels over 840 m) is re-rendered every third frame: a rover moving at 2 m/s shifts its
    // shadow in it by about one texel in that time, and the near map is current anyway
    this.sunFar.shadow.autoUpdate = false;
    if (++this.farFrame % 3 === 0 || !this.sunFar.shadow.map) this.sunFar.shadow.needsUpdate = true;
    // horizon mask: new request once the sun has moved ~0.4 deg
    if (this.horizon && this.lastSun.x * sx + this.lastSun.y * sy + this.lastSun.z * sz < 0.99997 && sy > -0.2) {
      this.lastSun.set(sx, sy, sz);
      this.horizon.postMessage({ type: 'sun', res: this.horizonRes, sun: [sx, sy, sz], id: ++this.horizonId });
    }

    // exposure eases toward night levels; earthshine is the night key, bounce follows the sunlit ground
    const target = THREE.MathUtils.lerp(2.15, 0.99, THREE.MathUtils.smoothstep(frac, 0, 0.65));
    this.exposure += (target - this.exposure) * Math.min(1, dtMs / 1500);
    this.earth.position.copy(this.sky.earthDir).multiplyScalar(1000).add(this.controls.target);
    this.earth.target.position.copy(this.controls.target); this.earth.target.updateMatrixWorld();
    // fill on the models follows the sunlit ground: regolith radiance ~ albedo x E x sin(elevation); sun-facing
    // slopes nearby keep a floor at the grazing polar sun
    const ground = 0.12 * 3.2 * frac * Math.max(0.1, sy);
    this.scene.environmentIntensity = 0.23 + ground / 0.18;
    if (this.env.update(sx, sy, sz)) this.scene.environment = this.env.texture;
    // earthshine follows Earth's phase as seen from the Moon (full Earth when the Sun is behind the Moon's horizon)
    const ed = this.sky.earthDir, ePhase = (1 - (sx * ed.x + sy * ed.y + sz * ed.z) / Math.hypot(sx, sy, sz)) / 2;
    (u.uEarthColor!.value as THREE.Color).setRGB(0.065 * ePhase, 0.125 * ePhase, 0.24 * ePhase);
    (this.massifs.uniforms.uEarthColor!.value as THREE.Color).setRGB(0.065 * ePhase, 0.125 * ePhase, 0.24 * ePhase);
    this.earth.intensity = 0.64 * ePhase;
    // regolith bounce keeps wheels and the underside faintly shaped inside the rover's own shadow
    this.bounce.intensity = 0.37 + ground * 1.6;
    const mu = this.massifs.uniforms;
    (mu.uSunDir!.value as THREE.Vector3).set(sx, sy, sz);
    this.massifs.updateShadow(this.renderer, mu.uSunDir!.value as THREE.Vector3);
    (mu.uSunColor!.value as THREE.Color).setRGB(3.7 * frac, 3.12 * frac, 2.56 * frac);
    (mu.uCam!.value as THREE.Vector3).copy(this.camera.position);

    // models
    this.rover.update(f, night, this.clock);
    this.cargo.update(f, this.clock);
    // set-down: a ring of regolith kicked out from under both skids
    for (const k of this.cargo.touchdowns) {
      const b = F.cargo + k * CARGO_STRIDE, cx = f[b]!, cz = f[b + 2]!, yaw = f[b + 3]!, hl = this.cargo.lengthOf(k) / 2;
      const ux = Math.cos(yaw), uz = -Math.sin(yaw);
      for (let j = 0; j < 10; j++) {
        const along = (j / 9 - 0.5) * 2 * hl, side = j % 2 === 0 ? 1 : -1;
        const x = cx + ux * along - uz * side * 1.2, z = cz + uz * along + ux * side * 1.2;
        this.dust.emit(this.clock, x, this.terrain.heightAt(x, z), z, -uz * side * 1.6, ux * side * 1.6, 1, 0.06);
      }
    }
    this.site.update(f);
    this.rocks?.update(fx, fz);
    // headlight in the terrain shader (the SpotLight lights the models)
    const hl = this.rover.headlight;
    hl.getWorldPosition(this.tmp); hl.target.getWorldPosition(this.headDir);
    (u.uHeadPos!.value as THREE.Vector3).copy(this.tmp);
    (u.uHeadDir!.value as THREE.Vector3).copy(this.headDir.sub(this.tmp).normalize());
    u.uHeadI!.value = night ? 3.2 : 0;
    (u.uBay!.value as THREE.Vector3).copy(this.rover.bay.getWorldPosition(this.tmp));
    u.uBayPower!.value = this.rover.bay.intensity;
    (u.uBayColor!.value as THREE.Color).copy(this.rover.bay.color);
    u.uShowLod!.value = this.overlays.on.lod ? 1 : 0;
    this.overlays.update(f, linked);
    this.sky.update(this.camera.position, sx, sy, sz, frac);
    this.terrain.update(this.camera, fx, fz);

    // wheel contacts drive dust and tracks
    let onGround = true;
    for (let i = 0; i < 6; i++) {
      this.rover.contact(i, this.cv);
      this.cv.toArray(u.uFeet!.value as Float32Array, 3 * i);
      this.contacts[2 * i] = this.cv.x; this.contacts[2 * i + 1] = this.cv.z;
      if (this.cv.y > this.terrain.heightAt(this.cv.x, this.cv.z) + 0.25) onGround = false;
      if (this.haveContacts && dt > 0 && f[F.load + i]! > 0) {
        const vx = (this.cv.x - this.lastContacts[2 * i]!) / elapsed, vz = (this.cv.z - this.lastContacts[2 * i + 1]!) / elapsed;
        if (vx * vx + vz * vz < 100) this.dust.emit(this.clock, this.cv.x, this.cv.y, this.cv.z, vx, vz, Math.min(1, Math.abs(f[F.slip + i]!)), dt, G.wheelR);
      }
    }
    this.lastContacts.set(this.contacts); this.haveContacts = true;
    this.dust.update(this.clock, this.h / (2 * Math.tan(THREE.MathUtils.degToRad(this.camera.fov) / 2)), frac);
    if (this.tracks) {
      this.tracks.update(this.renderer, this.contacts, G.wheelW, onGround);
      tuSet(u, this.tracks);
    }

    if (this.post) {
      // sun in screen space for the lens flare
      this.tmp.set(sx, sy, sz).multiplyScalar(5000).add(this.camera.position).project(this.camera);
      this.camera.getWorldDirection(this.tmp2);
      const front = sunUp && this.tmp2.x * sx + this.tmp2.y * sy + this.tmp2.z * sz > 0.05;
      this.post.sun.set(this.tmp.x * 0.5 + 0.5, this.tmp.y * 0.5 + 0.5, front ? 1 : 0);
      this.post.grade.uniforms.uFlare!.value = Math.min(1, frac * 1.5);
      this.post.exposure = this.exposure * 0.7; // terrain writes plain linear radiance now (no contrast curve)
      this.renderer.toneMappingExposure = 1;
      if (this.pendingCapture) this.doCapture(); else this.post.render(this.clock);
    } else {
      this.renderer.toneMappingExposure = this.exposure * 0.7; // same as the post path: no jump across low <-> medium
      if (this.pendingCapture) this.doCapture(); else this.renderer.render(this.scene, this.camera);
    }
    this.calls = this.renderer.info.render.calls; this.tris = this.renderer.info.render.triangles;
    if (this.blend < 1) {
      this.camera.position.copy(this.endPosition);
      this.camera.quaternion.copy(this.endRotation);
      this.camera.fov = endFov;
      this.camera.updateProjectionMatrix();
      this.camera.updateMatrixWorld();
    }
    this.renderer.info.reset();
  }

  dispose(): void {
    this.renderer.domElement.style.clipPath = '';
    this.renderer.domElement.style.visibility = '';
    this.horizon?.terminate();
    this.controls.dispose();
    this.post?.dispose(); this.tracks?.dispose(); this.env.dispose();
    this.sun.shadow.dispose(); this.sunFar.shadow.dispose();
    this.renderer.dispose();
    // Scenario changes replace the canvas. Release the retired context now
    // instead of waiting for the browser to evict one at its WebGL limit.
    this.renderer.forceContextLoss();
  }
}

function tuSet(u: Record<string, THREE.IUniform>, t: Tracks): void {
  u.uTrack!.value = t.texture;
  (u.uTrackRect!.value as THREE.Vector4).set(t.origin.x, t.origin.y, t.size, 1.5 / t.res);
}
