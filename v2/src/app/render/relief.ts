// Render-only impact relief. Bake signed slopes, reflectance and cavity shading
// once. Mipmaps average the slopes of unresolved pits instead of switching off
// an entire layer when grazing angles stretch the pixel footprint.
import * as THREE from 'three';

let cached: THREE.DataTexture | undefined;
export function impactRelief(): THREE.DataTexture {
  if (cached) return cached;
  const size = 512, mask = size - 1;
  const pixels = new Uint8Array(size * size * 4);
  let seed = 3819;
  const random = (): number => {
    seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0;
    return seed / 4294967296;
  };
  const byte = (v: number): number => Math.min(255, Math.max(0, Math.round(v)));
  for (let i = 0; i < pixels.length; i += 4) {
    pixels[i] = 128 + (random() - 0.5) * 64;
    pixels[i + 1] = 128 + (random() - 0.5) * 64;
    pixels[i + 2] = 128 + (random() - 0.5) * 96;
    pixels[i + 3] = 255;
  }
  // Old broad bowls under younger impacts. Wrap writes across both seams.
  for (let k = 0; k < 2450; k++) {
    const cx = random() * size, cy = random() * size;
    const radius = 1.3 + 23 / Math.sqrt(1 + k * 0.17);
    const depth = 0.38 + random() * 0.62, stretch = 0.86 + random() * 0.28;
    for (let y = Math.floor(cy - 2 * radius); y <= cy + 2 * radius; y++) {
      for (let x = Math.floor(cx - 2 * radius); x <= cx + 2 * radius; x++) {
        const dx = (x - cx) / radius, dy = (y - cy) * stretch / radius;
        const d = Math.sqrt(dx * dx + dy * dy);
        if (d >= 1.6) continue;
        const i = 4 * ((y & mask) * size + (x & mask));
        const rim = Math.exp(-32 * (d - 1) ** 2);
        const bowl = Math.max(0, 1 - d * d);
        const slope = depth * (d < 1 ? -112 * (1 - rim) : 64 * Math.sin((d - 1) * Math.PI / 0.6));
        pixels[i] = byte(pixels[i]! + dx * slope);
        pixels[i + 1] = byte(pixels[i + 1]! + dy * slope);
        pixels[i + 2] = byte(pixels[i + 2]! + depth * (68 * rim - 38 * bowl));
        pixels[i + 3] = byte(pixels[i + 3]! * (1 - depth * 0.6 * bowl));
      }
    }
  }
  const map = new THREE.DataTexture(pixels, size, size);
  map.wrapS = map.wrapT = THREE.RepeatWrapping;
  map.generateMipmaps = true;
  map.minFilter = THREE.LinearMipmapLinearFilter;
  map.magFilter = THREE.LinearFilter;
  map.anisotropy = 8;
  map.needsUpdate = true;
  cached = map;
  return map;
}

export const RELIEF = /* glsl */ `
uniform sampler2D uImpact;
void impact(inout vec3 normal, inout float albedo, vec2 uv, mat2 rotation, float strength) {
  vec4 sampleData = texture2D(uImpact, rotation * uv);
  vec2 slope = (sampleData.rg - vec2(0.5)) * rotation;
  // Gradually flatten subpixel relief at grazing angles. Keep broad albedo
  // differences even after the small shadows can no longer be resolved.
  float footprint = max(length(dFdx(uv)), length(dFdy(uv)));
  slope *= 0.6 * (1.0 - smoothstep(0.01, 0.075, footprint));
  normal = normalize(normal + vec3(slope.x, 0.0, slope.y) * strength);
  albedo *= max(0.15, 1.0 + strength * (sampleData.b - 0.5 + 0.8 * (sampleData.a - 1.0)));
}
`;
