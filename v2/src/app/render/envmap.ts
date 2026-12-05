// Image-based light for the Moon: no sky (black above the horizon), sunlit regolith below it, brightest toward the
// horizon where the ground is seen at grazing angles. Metals and glossy plastics need something to reflect; without
// it, brushed aluminium on the Moon renders as black. Intensity follows the sun (Scene3D sets environmentIntensity).
import * as THREE from 'three';

export function lunarEnvironment(renderer: THREE.WebGLRenderer): THREE.Texture {
  const scene = new THREE.Scene();
  const mat = new THREE.ShaderMaterial({
    side: THREE.BackSide, depthWrite: false,
    vertexShader: 'varying vec3 vD; void main(){ vD = normalize(position); gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }',
    fragmentShader: `varying vec3 vD;
      void main(){
        float y = vD.y;
        // regolith: albedo ~0.12 under a full sun, a little brighter toward the horizon (opposition / grazing view)
        vec3 ground = vec3(0.36, 0.35, 0.33) * (0.75 + 0.45 * smoothstep(-0.9, -0.02, y));
        // far massifs catch the sun as a thin bright band just above the horizon
        vec3 band = vec3(0.30, 0.29, 0.28) * smoothstep(0.08, 0.0, y) * step(0.0, y);
        gl_FragColor = vec4(y < 0.0 ? ground : band, 1.0);
      }`,
  });
  scene.add(new THREE.Mesh(new THREE.SphereGeometry(10, 48, 24), mat));
  const pm = new THREE.PMREMGenerator(renderer);
  const rt = pm.fromScene(scene, 0.02);
  pm.dispose(); mat.dispose();
  return rt.texture;
}
