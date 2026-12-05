// Scanned PBR textures (Poly Haven, CC0, in public/textures/polyhaven). Loaded once, shared, created lazily so the
// headless tests never touch them. Ground: the "moon dusted" regolith scans, two sets of normal + height (the height
// maps also drive the micro-shadow march, so each normal map is paired with its own height; their albedo is almost
// flat, so the terrain keeps its own albedo field). Rock: a dry boulder scan, desaturated to basalt
// grey at load because lunar rock has no iron-oxide warmth.
import * as THREE from 'three';

const BASE = `${import.meta.env?.BASE_URL ?? '/'}textures/polyhaven/`;
let cache: Textures | null = null;

export interface Textures {
  groundN: THREE.Texture; groundN2: THREE.Texture; groundH: THREE.Texture; groundH2: THREE.Texture;
  rockMap: THREE.Texture; rockN: THREE.Texture; rockR: THREE.Texture;
}

function load(name: string, srgb: boolean, aniso: number, transform?: (g: CanvasRenderingContext2D, w: number, h: number) => void): THREE.Texture {
  const t = new THREE.Texture();
  t.wrapS = t.wrapT = THREE.RepeatWrapping; t.anisotropy = aniso;
  t.colorSpace = srgb ? THREE.SRGBColorSpace : THREE.NoColorSpace;
  t.minFilter = THREE.LinearMipmapLinearFilter; t.generateMipmaps = true;
  const img = new Image();
  img.decoding = 'async';
  img.onload = () => {
    if (transform) {
      const c = document.createElement('canvas'); c.width = img.width; c.height = img.height;
      const g = c.getContext('2d')!; g.drawImage(img, 0, 0); transform(g, c.width, c.height);
      t.image = c;
    } else t.image = img;
    t.needsUpdate = true;
    for (const f of (t.userData.ready as (() => void)[] | undefined) ?? []) f();
    t.userData.ready = null;
  };
  img.src = BASE + name;
  return t;
}

/** All textures (null without a DOM). Each starts as an empty texture and fills in when its image arrives. */
export function textures(aniso = 8): Textures | null {
  if (typeof document === 'undefined') return null;
  if (cache) return cache;
  const desat = (g: CanvasRenderingContext2D, w: number, h: number): void => {
    const d = g.getImageData(0, 0, w, h), p = d.data;
    for (let i = 0; i < p.length; i += 4) {
      const l = 0.3 * p[i]! + 0.59 * p[i + 1]! + 0.11 * p[i + 2]!;
      const k = 0.78; // keep a whisper of the original colour
      p[i] = l * k + p[i]! * (1 - k) * 0.95; p[i + 1] = l * k + p[i + 1]! * (1 - k) * 0.95; p[i + 2] = l * k + p[i + 2]! * (1 - k) * 1.02;
    }
    g.putImageData(d, 0, 0);
  };
  cache = {
    groundN: load('moon_dusted_04_nor_gl_2k.jpg', false, aniso),
    groundN2: load('moon_dusted_02_nor_gl_2k.jpg', false, aniso),
    groundH: load('moon_dusted_04_disp_2k.jpg', false, aniso),
    groundH2: load('moon_dusted_02_disp_2k.jpg', false, aniso),
    rockMap: load('rock_boulder_dry_diff_2k.jpg', true, aniso, desat),
    rockN: load('rock_boulder_dry_nor_gl_2k.jpg', false, aniso),
    rockR: load('rock_boulder_dry_rough_2k.jpg', false, aniso),
  };
  return cache;
}

/** Runs `fn` once the texture has its image (right away if it already has). Unloaded textures sample black. */
export function whenReady(t: THREE.Texture, fn: () => void): void {
  if (t.image) { fn(); return; }
  ((t.userData.ready ??= []) as (() => void)[]).push(fn);
}
