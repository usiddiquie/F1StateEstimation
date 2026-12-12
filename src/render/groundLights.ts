import * as THREE from "three";

/** how many ground lights the shaders have room for */
const MAX_LIGHTS = 4;

/**
 * The look of a ground light, as amounts of its colour × strength added as
 * light (so times each surface's own colour, as a lamp's light would be).
 * Widths are in metres on the ground, so they shrink with distance like
 * everything else in the scene instead of staying a fixed size on screen.
 */
const LOOK = {
  /** the pool inside the ellipse: brightest in the middle, fading to faint at the ring */
  fillCentre: 1.0,
  fillEdge: 0.12,
  /**
   * The pool is this bright up to this area [m²], about a car's ellipse; a
   * bigger one is dimmer, as the same lamp spread wider would be (by the
   * square root of the area, gentler than a lamp), so an ellipse that has
   * grown past the whole scene doesn't tint everything. The ring stays.
   */
  fillArea: 30,
  /** the band along the edge: how bright, and how wide [m], its outside on the edge */
  rim: 1.8,
  rimWidth: 0.14,
  /** a faint spill just outside the edge, and how far it reaches [m] */
  halo: 0.12,
  haloReach: 0.25,
  /**
   * Light shows in proportion to the colour it falls on, so on dark asphalt
   * (an eighth as bright as the grass) it would barely show. Each surface's
   * colour is taken this far towards this grey first: the light still takes
   * on the texture underneath, but reads about as well on the road as on the grass.
   */
  evenness: 0.35,
  evenGrey: 0.2,
  /**
   * The light lifts no channel past this, about white paint in the sun. Far
   * off, kerbs and lines crossing the ring slide under it a few pixels at a
   * time; any brighter and they twinkle.
   */
  ceiling: 1.0,
  /** a light's dot: its fill, and its white rim and the rim's width [m] */
  dotFill: 1.2,
  dotRim: 2.0,
  dotRimWidth: 0.12,
};

/** texels across the light map (see GroundLightMap) */
const MAP_TEXELS = 2048;
/** the light map's possible widths [m]: the smallest that holds every point is used */
const MAP_SIZES = [16, 32, 64, 128, 256];
/** room left round the points in the light map [m] */
const MAP_MARGIN = 1;

/**
 * Coloured light shone straight down onto the ground: the road, its lines and
 * kerbs, the run-off, the racing line and the grass. Each GroundLight is an
 * ellipse and a dot; any number of smaller spots (a filter's sigma points and
 * particles) go in the light map (see GroundLightMap). Not onto
 * the barriers or the car, so a barrier hides the part of an ellipse behind
 * it, as it would hide a patch of road.
 *
 * Drawn by the ground's own shaders (see `receiveGroundLights`), not as a
 * mesh: the light follows every bump and kerb exactly, takes on the texture
 * of what it falls on, and needs no lift or depth tricks. It is added after
 * the scene's own lighting, so it shows as much in the shade as in the sun.
 *
 * One set of uniforms shared by every receiving material: moving a light is
 * setting a few numbers once a frame. The ellipses and dots are worked out
 * exactly at every pixel, so they stay crisp however near and can be any
 * size or anywhere, kilometres off included.
 */
const uniforms = {
  /** centre, three.js (x, z) */
  groundLightCentre: { value: Array.from({ length: MAX_LIGHTS }, () => new THREE.Vector2()) },
  /** the matrix from an (x, z) offset to the unit disc, column-major */
  groundLightShape: { value: Array.from({ length: MAX_LIGHTS }, () => new THREE.Vector4(1, 0, 0, 1)) },
  /** linear colour × strength; black is off */
  groundLightColor: { value: Array.from({ length: MAX_LIGHTS }, () => new THREE.Vector3()) },
  /** how bright the pool is, from its area (see LOOK.fillArea) */
  groundLightFill: { value: Array.from({ length: MAX_LIGHTS }, () => 1) },
  /** the dot: centre, three.js (x, z), and radius [m]; radius 0 is off */
  groundDot: { value: Array.from({ length: MAX_LIGHTS }, () => new THREE.Vector3()) },
  /** its fill and rim, linear colour × strength */
  groundDotColor: { value: Array.from({ length: MAX_LIGHTS }, () => new THREE.Vector3()) },
  groundDotRim: { value: Array.from({ length: MAX_LIGHTS }, () => new THREE.Vector3()) },
  /** the light map (see GroundLightMap), the matrix from world to its clip space, and whether to use it */
  groundLightMap: { value: null as THREE.Texture | null },
  groundLightMapMatrix: { value: new THREE.Matrix4() },
  groundLightMapOn: { value: 0 },
};
let used = 0;

/** One ellipse of light on the ground, and a dot of it (both may be hidden). */
export class GroundLight {
  private readonly i: number;
  private readonly color = new THREE.Color();
  private strength: number;
  private shown = true;

  /** `color` as CSS (sRGB); `strength` scales it, about like a light's intensity */
  constructor(color: THREE.ColorRepresentation, strength = 1) {
    if (used >= MAX_LIGHTS) throw new Error(`at most ${MAX_LIGHTS} ground lights`);
    this.i = used++;
    this.color.set(color);
    this.strength = strength;
    this.apply();
  }

  get visible(): boolean { return this.shown; }
  set visible(v: boolean) {
    if (v === this.shown) return;
    this.shown = v;
    this.apply();
  }

  /**
   * Put the ellipse at simulation (x, y), its first axis along `angle` (from
   * east, anticlockwise) with half-length r1, the other r2 [m].
   */
  place(x: number, y: number, angle: number, r1: number, r2: number): void {
    // three.js (x, z) is simulation (x, -y): the offset (dx, dz) is (dx, -dy)
    // in the simulation, which the ellipse's axes turn and scale onto the unit disc
    const c = Math.cos(angle), s = Math.sin(angle);
    const a = 1 / Math.max(r1, 1e-3), b = 1 / Math.max(r2, 1e-3);
    uniforms.groundLightCentre.value[this.i].set(x, -y);
    // rows (c, -s)·a and (-s, -c)·b, stored by columns
    uniforms.groundLightShape.value[this.i].set(c * a, -s * b, -s * a, -c * b);
    uniforms.groundLightFill.value[this.i] = Math.min(1, Math.sqrt(LOOK.fillArea / (Math.PI * r1 * r2)));
  }

  /** Put the dot at simulation (x, y), `radius` [m] across; 0 hides it. */
  placeDot(x: number, y: number, radius: number): void {
    uniforms.groundDot.value[this.i].set(x, -y, radius);
  }

  private apply(): void {
    const k = this.shown ? this.strength : 0;
    uniforms.groundLightColor.value[this.i].set(this.color.r * k, this.color.g * k, this.color.b * k);
    const f = this.strength * LOOK.dotFill, w = this.strength * LOOK.dotRim;
    uniforms.groundDotColor.value[this.i].set(this.color.r * f, this.color.g * f, this.color.b * f);
    uniforms.groundDotRim.value[this.i].setScalar(w);
  }
}

/**
 * Many small spots of light on the ground, too many for uniforms: drawn each
 * frame from straight above into a texture (the light map), which the ground
 * shaders look up where they are. Add meshes to `scene`, in three.js world
 * coordinates, drawn in colours that are amounts of light (see
 * `lightSpotMaterial`); call `frame` with the area they cover, then `render`.
 *
 * The map is a square of MAP_SIZES metres round the spots, 2048 texels across
 * (8 mm to 12 cm a texel), moved in whole texels so still spots don't crawl.
 * It is mipmapped, so spots far off fade into a soft glow instead of
 * twinkling. Spots outside the largest square are not drawn.
 */
export class GroundLightMap {
  readonly scene = new THREE.Scene();
  private readonly target: THREE.WebGLRenderTarget;
  private readonly camera = new THREE.OrthographicCamera();
  private readonly clear = new THREE.Color();
  private on = false;

  constructor() {
    this.target = new THREE.WebGLRenderTarget(MAP_TEXELS, MAP_TEXELS, {
      type: THREE.HalfFloatType,
      depthBuffer: false,
      generateMipmaps: true,
      minFilter: THREE.LinearMipmapLinearFilter,
      magFilter: THREE.LinearFilter,
    });
    this.target.texture.anisotropy = 8; // the ground is mostly seen at a grazing angle
    this.camera.up.set(0, 0, -1); // north up the map
    uniforms.groundLightMap.value = this.target.texture;
  }

  /**
   * Cover the simulation area from (x0, y0) to (x1, y1); an empty area
   * (x1 < x0) turns the map off.
   */
  frame(x0: number, y0: number, x1: number, y1: number): void {
    this.on = x1 >= x0 && y1 >= y0;
    uniforms.groundLightMapOn.value = this.on ? 1 : 0;
    if (!this.on) return;
    const extent = Math.max(x1 - x0, y1 - y0) + 2 * MAP_MARGIN;
    const size = MAP_SIZES.find((s) => s >= extent) ?? MAP_SIZES[MAP_SIZES.length - 1];
    const texel = size / MAP_TEXELS;
    const cx = Math.round((x0 + x1) / 2 / texel) * texel, cy = Math.round((y0 + y1) / 2 / texel) * texel;
    const cam = this.camera;
    cam.left = cam.bottom = -size / 2;
    cam.right = cam.top = size / 2;
    // far above everything, seeing down past the lowest ground
    cam.near = 1;
    cam.far = 20_000;
    cam.position.set(cx, 10_000, -cy);
    cam.lookAt(cx, 0, -cy);
    cam.updateProjectionMatrix();
    cam.updateMatrixWorld();
    uniforms.groundLightMapMatrix.value.multiplyMatrices(cam.projectionMatrix, cam.matrixWorldInverse);
  }

  /** Draw the spots into the map. Call once a frame, after `frame`, before the scene is drawn. */
  render(renderer: THREE.WebGLRenderer): void {
    if (!this.on) return;
    const previous = renderer.getRenderTarget();
    const alpha = renderer.getClearAlpha();
    renderer.getClearColor(this.clear);
    renderer.setRenderTarget(this.target);
    renderer.setClearColor(0x000000, 0);
    renderer.clear();
    renderer.render(this.scene, this.camera);
    renderer.setRenderTarget(previous);
    renderer.setClearColor(this.clear, alpha);
  }
}

/** The light map the ground receives. */
export const groundLightMap = new GroundLightMap();

/**
 * For spots in the light map: a disc of radius 1 (stretched into place by
 * its matrix, instanced or not) giving `fill` of light, with a band of `rim`
 * of light round its outer `rimFraction` of the radius. Amounts of light,
 * linear colour × strength; overlapping spots add up.
 */
export function lightSpotMaterial(o: { fill: THREE.Color; rim: THREE.Color; rimFraction: number }): THREE.ShaderMaterial {
  return new THREE.ShaderMaterial({
    uniforms: {
      fill: { value: o.fill },
      rim: { value: o.rim },
      rimFraction: { value: o.rimFraction },
    },
    vertexShader: /* glsl */ `
      varying vec2 vUnit;
      void main() {
        vUnit = position.xy;
        vec4 p = vec4(position, 1.0);
        #ifdef USE_INSTANCING
          p = instanceMatrix * p;
        #endif
        gl_Position = projectionMatrix * modelViewMatrix * p;
      }`,
    fragmentShader: /* glsl */ `
      uniform vec3 fill;
      uniform vec3 rim;
      uniform float rimFraction;
      varying vec2 vUnit;
      void main() {
        float r = length(vUnit);
        float px = fwidth(r); // a texel, in units of the radius
        float inside = 1.0 - smoothstep(1.0 - px, 1.0, r);
        float band = rimFraction > 0.0 ? smoothstep(1.0 - rimFraction - px, 1.0 - rimFraction, r) * inside : 0.0;
        gl_FragColor = vec4(fill * inside * (1.0 - band) + rim * band, 1.0);
      }`,
    blending: THREE.AdditiveBlending,
    transparent: true,
    depthTest: false,
    depthWrite: false,
    side: THREE.DoubleSide,
  });
}

const VERTEX_HEADER = /* glsl */ `
varying vec3 vGroundPos;
varying float vGroundUp;
`;

const FRAGMENT_HEADER = /* glsl */ `
#define GROUND_LIGHTS ${MAX_LIGHTS}
uniform vec2 groundLightCentre[GROUND_LIGHTS];
uniform vec4 groundLightShape[GROUND_LIGHTS];
uniform vec3 groundLightColor[GROUND_LIGHTS];
uniform float groundLightFill[GROUND_LIGHTS];
uniform vec3 groundDot[GROUND_LIGHTS];
uniform vec3 groundDotColor[GROUND_LIGHTS];
uniform vec3 groundDotRim[GROUND_LIGHTS];
uniform sampler2D groundLightMap;
uniform mat4 groundLightMapMatrix;
uniform float groundLightMapOn;
varying vec3 vGroundPos;
varying float vGroundUp;

// light i's ellipse
vec3 groundEllipse(int i) {
  vec3 color = groundLightColor[i];
  mat2 m = mat2(groundLightShape[i]);
  vec2 q = m * (vGroundPos.xz - groundLightCentre[i]);
  float r = length(q);
  // signed distance from the edge [m]: (r - 1) over r's change per metre,
  // |∇r| = |mᵀ q| / r. Exact at the edge, which is where it matters.
  float perMetre = length(transpose(m) * q) / max(r, 1e-6);
  float d = (r - 1.0) / max(perMetre, 1e-6);
  float px = max(fwidth(d), 1e-4); // a pixel, in metres
  // Every term below stays within its stated amount wherever the pixel is:
  // far off, one pixel can span hundreds of metres of ground, and the edge
  // smoothing then reaches pixels far outside the ellipse.
  float inside = 1.0 - smoothstep(-px, px, d);
  float t = min(r, 1.0);
  float fill = inside * groundLightFill[i] * mix(${LOOK.fillEdge.toFixed(3)}, ${LOOK.fillCentre.toFixed(3)}, 1.0 - t * t);
  // a solid band, its edges smoothed over a pixel; at least a pixel and a
  // half wide, dimmed to match when widened, or far away it would break up
  float w = max(${LOOK.rimWidth.toFixed(3)}, 1.5 * px);
  float band = smoothstep(-w - px, -w + px, d) * (1.0 - smoothstep(-px, px, d));
  float rim = ${LOOK.rim.toFixed(3)} * band * ${LOOK.rimWidth.toFixed(3)} / w;
  float halo = (1.0 - inside) * ${LOOK.halo.toFixed(3)} * exp(-max(d, 0.0) / max(${LOOK.haloReach.toFixed(3)}, px));
  return color * (fill + rim + halo);
}

// light i's dot: a filled disc with a white rim, bounded like the ellipse
vec3 groundDotLight(int i) {
  float d = length(vGroundPos.xz - groundDot[i].xy) - groundDot[i].z;
  float px = max(fwidth(d), 1e-4);
  float inside = 1.0 - smoothstep(-px, px, d);
  float w = max(${LOOK.dotRimWidth.toFixed(3)}, 1.5 * px);
  float band = smoothstep(-w - px, -w + px, d) * inside;
  return groundDotColor[i] * inside * (1.0 - band) + groundDotRim[i] * band * ${LOOK.dotRimWidth.toFixed(3)} / w;
}

// the light falling here from every ground light and the light map
vec3 groundLight() {
  vec3 sum = vec3(0.0);
  // each test is the same for every pixel, so derivatives inside stay defined
  for (int i = 0; i < GROUND_LIGHTS; i++) {
    if (groundLightColor[i] != vec3(0.0)) sum += groundEllipse(i);
    if (groundDot[i].z > 0.0) sum += groundDotLight(i);
  }
  if (groundLightMapOn > 0.0) {
    vec2 uv = (groundLightMapMatrix * vec4(vGroundPos, 1.0)).xy * 0.5 + 0.5;
    // looked up everywhere (so its mipmap level is chosen well), kept only on the map
    vec3 spots = texture2D(groundLightMap, uv).rgb;
    sum += spots * step(0.0, uv.x) * step(uv.x, 1.0) * step(0.0, uv.y) * step(uv.y, 1.0);
  }
  // shone from straight above: full on flat ground, none on a vertical face
  return sum * clamp(vGroundUp, 0.0, 1.0);
}
`;

/**
 * Let `material` (a lit three.js material) receive the ground lights. Goes on
 * top of whatever onBeforeCompile it already has.
 */
export function receiveGroundLights<M extends THREE.MeshStandardMaterial>(material: M): M {
  const previous = material.onBeforeCompile;
  const key = material.customProgramCacheKey.bind(material);
  material.onBeforeCompile = (shader, renderer) => {
    previous.call(material, shader, renderer);
    Object.assign(shader.uniforms, uniforms);
    shader.vertexShader = shader.vertexShader
      .replace("#include <common>", `#include <common>\n${VERTEX_HEADER}`)
      .replace(
        "#include <begin_vertex>",
        "#include <begin_vertex>\nvGroundPos = (modelMatrix * vec4(transformed, 1.0)).xyz;\nvGroundUp = normalize(mat3(modelMatrix) * objectNormal).y;",
      );
    shader.fragmentShader = shader.fragmentShader
      .replace("#include <common>", `#include <common>\n${FRAGMENT_HEADER}`)
      .replace(
        "#include <opaque_fragment>",
        /* glsl */ `{
          vec3 added = mix(diffuseColor.rgb, vec3(${LOOK.evenGrey.toFixed(3)}), ${LOOK.evenness.toFixed(3)}) * groundLight();
          outgoingLight += min(added, max(vec3(${LOOK.ceiling.toFixed(3)}) - outgoingLight, 0.0));
        }
        #include <opaque_fragment>`,
      );
  };
  material.customProgramCacheKey = () => `${key()}-groundLights`;
  return material;
}
