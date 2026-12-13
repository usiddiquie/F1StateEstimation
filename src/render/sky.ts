import * as THREE from "three";
import { SUN_FROM } from "./lighting";
import { noiseTexture } from "./surfaces";

/** Colours of the sky, from the ground up. */
export const SKY = {
  /** what the ground reflects up: the off-white of the scene */
  ground: new THREE.Color(0xd8d4cb),
  /** a pale, warm haze along the horizon, the same as the page's background */
  horizon: new THREE.Color(0xe8e0d4),
  /** straight up: a clear, mid blue */
  zenith: new THREE.Color(0x5f8fc9),
  /**
   * The sky above the horizon is this many times brighter than its colours:
   * a little brighter than sunlit surfaces, so it reads as the light source it
   * is, but not so bright that tone mapping washes its blue and its clouds out
   * to white.
   */
  brightness: 1.2,
  /**
   * Added to `brightness` in a narrow band just above the horizon, fading out
   * by about 6° up: the one part of the sky bright enough for bloom (see View)
   * to catch, so the skyline glows round hills and the car. The clouds have
   * already faded into the haze there, so the glow costs them no detail.
   */
  horizonGlow: 0.9,
};

/**
 * What the haze fades distant things into: the horizon's colour, but not its
 * full brightness, so far hills stay a little darker than the sky behind them
 * instead of dissolving into it.
 */
export const HAZE_COLOR = SKY.horizon.clone();

/**
 * Fair-weather clouds, painted on the sky dome (no objects of their own): the
 * shared noise texture (see surfaces.ts) laid on a flat layer overhead, its
 * peaks above `cover` drawn as cloud.
 */
export const CLOUDS = {
  /** noise tiles across a stretch of the layer as wide as the layer is high: bigger means smaller clouds */
  scale: 0.35,
  /** noise above this (0 to 1, mean 0.5) is cloud; higher means fewer clouds */
  cover: 0.53,
  /** how far above `cover` a cloud is fully opaque: the softness of its edges */
  softness: 0.08,
  /** sunlit tops and shaded undersides, before the sky's brightness */
  lit: new THREE.Color(0xfffaf2),
  shade: new THREE.Color(0x9aa3b3),
  /** times SKY.brightness: sunlit tops brighter than the blue round them, as real clouds are */
  brightness: 1.15,
};

/**
 * A sphere painted with the sky: ground colour below the horizon, blending from
 * the horizon's pale band to blue overhead, with clouds (see CLOUDS). Drawn from the inside, centred on
 * whatever looks at it.
 */
export function buildSkyDome(radius: number): THREE.Mesh {
  const material = new THREE.ShaderMaterial({
    uniforms: {
      ground: { value: SKY.ground },
      horizon: { value: SKY.horizon },
      zenith: { value: SKY.zenith },
      brightness: { value: SKY.brightness },
      horizonGlow: { value: SKY.horizonGlow },
      noise: { value: noiseTexture() },
      sunFrom: { value: SUN_FROM },
      cloudScale: { value: CLOUDS.scale },
      cloudCover: { value: CLOUDS.cover },
      cloudSoftness: { value: CLOUDS.softness },
      cloudLit: { value: CLOUDS.lit },
      cloudShade: { value: CLOUDS.shade },
      cloudBrightness: { value: CLOUDS.brightness },
    },
    vertexShader: /* glsl */ `
      varying vec3 vDirection;
      void main() {
        vDirection = position;
        gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
      }`,
    fragmentShader: /* glsl */ `
      uniform vec3 ground, horizon, zenith;
      uniform float brightness, horizonGlow;
      uniform sampler2D noise;
      uniform vec3 sunFrom;
      uniform float cloudScale, cloudCover, cloudSoftness, cloudBrightness;
      uniform vec3 cloudLit, cloudShade;
      varying vec3 vDirection;

      // cloud density at uv on the layer: mostly the medium blotches (g), at two
      // unrelated scales, gathered loosely by the large patches (b)
      float density(vec2 uv) {
        vec4 a = texture2D(noise, uv);
        vec4 b = texture2D(noise, uv * 2.3 + vec2(0.37, 0.71));
        return 0.3 * a.b + 0.45 * a.g + 0.25 * b.g;
      }

      void main() {
        vec3 d = normalize(vDirection);
        float up = d.y;
        // the horizon band is narrow below, wide above
        vec3 c = up < 0.0
          ? mix(horizon, ground, smoothstep(0.0, 0.08, -up))
          : mix(horizon, zenith, pow(smoothstep(0.0, 1.0, up), 0.45));

        if (up > 0.0) {
          // where this direction meets a flat layer overhead; the small constant
          // keeps the far layer from stretching to infinity at the horizon
          vec2 uv = d.xz / (up + 0.12) * cloudScale;
          float n = density(uv);
          float cover = smoothstep(cloudCover, cloudCover + cloudSoftness, n);
          // fade into the horizon's haze, so the layer has no visible edge
          cover *= smoothstep(0.02, 0.3, up);
          if (cover > 0.0) {
            // lit where the cloud thins towards the sun, shaded where it thickens:
            // the density one step sunwards on the layer, against here
            vec2 sunStep = normalize(sunFrom.xz) * 0.03;
            float towardSun = density(uv + sunStep);
            float light = clamp(0.6 + 5.0 * (n - towardSun) - 1.5 * (n - cloudCover), 0.0, 1.0);
            vec3 cloud = mix(cloudShade, cloudLit, light);
            // brighter and warmer near the sun, greyer away from it
            float sunward = max(dot(d, sunFrom), 0.0);
            cloud *= 0.9 + 0.25 * pow(sunward, 4.0);
            // distant clouds take on the haze
            cloud = mix(horizon, cloud, smoothstep(0.0, 0.35, up));
            c = mix(c, cloud * cloudBrightness, cover);
          }
        }

        // full brightness from just above the horizon, brightest in a band along
        // it (see SKY.horizonGlow); the ground below stays as it is
        float glow = horizonGlow * (1.0 - smoothstep(0.0, 0.1, up));
        c *= mix(1.0, brightness + glow, smoothstep(-0.01, 0.02, up));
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
