import * as THREE from "three";

/** Colours of the sky, from the ground up. */
export const SKY = {
  /** what the ground reflects up: the off-white of the scene */
  ground: new THREE.Color(0xd8d4cb),
  /** a pale, warm haze along the horizon, the same as the page's background */
  horizon: new THREE.Color(0xe8e0d4),
  /** straight up: a soft, slightly greyed blue */
  zenith: new THREE.Color(0x93adc8),
};

/**
 * A sphere painted with the sky: ground colour below the horizon, blending from
 * the horizon's pale band to blue overhead. Drawn from the inside, centred on
 * whatever looks at it.
 */
export function buildSkyDome(radius: number): THREE.Mesh {
  const material = new THREE.ShaderMaterial({
    uniforms: {
      ground: { value: SKY.ground },
      horizon: { value: SKY.horizon },
      zenith: { value: SKY.zenith },
    },
    vertexShader: /* glsl */ `
      varying vec3 vDirection;
      void main() {
        vDirection = position;
        gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
      }`,
    fragmentShader: /* glsl */ `
      uniform vec3 ground, horizon, zenith;
      varying vec3 vDirection;
      void main() {
        float up = normalize(vDirection).y;
        // the horizon band is narrow below, wide above
        vec3 c = up < 0.0
          ? mix(horizon, ground, smoothstep(0.0, 0.08, -up))
          : mix(horizon, zenith, pow(smoothstep(0.0, 1.0, up), 0.6));
        gl_FragColor = vec4(c, 1.0);
        #include <colorspace_fragment>
      }`,
    side: THREE.BackSide,
    depthWrite: false,
    fog: false,
  });
  const dome = new THREE.Mesh(new THREE.SphereGeometry(radius, 32, 16), material);
  dome.frustumCulled = false;
  return dome;
}

/**
 * The sky, prefiltered for reflections (an environment map): what shiny things
 * like the car's paint and rims show.
 */
export function buildEnvironment(renderer: THREE.WebGLRenderer): THREE.Texture {
  const scene = new THREE.Scene();
  scene.add(buildSkyDome(100));
  const pmrem = new THREE.PMREMGenerator(renderer);
  const env = pmrem.fromScene(scene, 0, 0.1, 200).texture;
  pmrem.dispose();
  return env;
}
