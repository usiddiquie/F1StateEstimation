import { ShaderPass } from "three/addons/postprocessing/ShaderPass.js";

/**
 * A gentle colour grade, on the finished (tone-mapped, sRGB) image:
 *
 * - lift: the darkest shadows are raised a little, so they read as shade on a
 *   bright day rather than black;
 * - split toning: shadows lean slightly cool, highlights slightly warm;
 * - a touch more saturation, so the car and kerbs hold their own against the
 *   white;
 * - a faint vignette, darkening the corners.
 */
export const GRADING = {
  lift: 0.035,
  /** added to shadows and highlights, weighted by how dark or bright a pixel is */
  coolShadows: [-0.012, 0.0, 0.02] as [number, number, number],
  warmHighlights: [0.012, 0.004, -0.012] as [number, number, number],
  saturation: 1.08,
  vignette: 0.12,
};

export function buildGradingPass(): ShaderPass {
  return new ShaderPass({
    name: "GradingShader",
    uniforms: {
      tDiffuse: { value: null },
      lift: { value: GRADING.lift },
      coolShadows: { value: GRADING.coolShadows },
      warmHighlights: { value: GRADING.warmHighlights },
      saturation: { value: GRADING.saturation },
      vignette: { value: GRADING.vignette },
    },
    vertexShader: /* glsl */ `
      varying vec2 vUv;
      void main() {
        vUv = uv;
        gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
      }`,
    fragmentShader: /* glsl */ `
      uniform sampler2D tDiffuse;
      uniform float lift, saturation, vignette;
      uniform vec3 coolShadows, warmHighlights;
      varying vec2 vUv;
      void main() {
        vec4 texel = texture2D(tDiffuse, vUv);
        vec3 c = texel.rgb;
        float luma = dot(c, vec3(0.2126, 0.7152, 0.0722));
        c = mix(vec3(luma), c, saturation);
        c += coolShadows * (1.0 - smoothstep(0.0, 0.6, luma)) + warmHighlights * smoothstep(0.4, 1.0, luma);
        c = lift + c * (1.0 - lift);
        // vignette: 0 in the middle, up to "vignette" darker in the corners
        vec2 d = vUv - 0.5;
        c *= 1.0 - vignette * smoothstep(0.2, 0.75, dot(d, d) * 2.0);
        gl_FragColor = vec4(clamp(c, 0.0, 1.0), texel.a);
      }`,
  });
}
