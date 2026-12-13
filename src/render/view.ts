import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { EffectComposer } from "three/addons/postprocessing/EffectComposer.js";
import { OutputPass } from "three/addons/postprocessing/OutputPass.js";
import { RenderPass } from "three/addons/postprocessing/RenderPass.js";
import { UnrealBloomPass } from "three/addons/postprocessing/UnrealBloomPass.js";
import { buildGradingPass } from "./grading";
import { Lighting } from "./lighting";
import { buildSkyDome, HAZE_COLOR } from "./sky";

/**
 * Haze: things fade towards the horizon's colour with distance, so far hills
 * recede. Linear from HAZE_NEAR to HAZE_FAR [m], but the furthest anything is
 * drawn is about 8 km, so it never gets more than about half way.
 */
const HAZE_NEAR = 300;
const HAZE_FAR = 16_000;
/** overall brightness, applied when tone-mapping: the scene's colours are mostly dark (asphalt, grass) */
const EXPOSURE = 1.15;
/**
 * Bloom: light above THRESHOLD (linear, before exposure) spills softly over its
 * surroundings. The band of sky along the horizon is brighter than that (see
 * SKY.horizonGlow); sunlit surfaces are not, even white paint, nor is the blue
 * sky higher up, so the skyline glows round the hills and the car while the
 * ground stays crisp; so do sun glints on the car and barriers, and, faintly,
 * the brightest sunlit cloud tops.
 */
const BLOOM = { threshold: 1.1, strength: 0.08, radius: 0 };
/** the sky's radius: inside the camera's far plane, outside everything else [m] */
const SKY_RADIUS = 5000;

/**
 * Renderer, camera, orbit controls, lighting and post-processing.
 *
 * Left-drag rotates, right-drag pans, scroll zooms.
 *
 * Rendering goes through an effect composer, which draws the scene into a
 * multisampled (antialiased) buffer, adds bloom, tone-maps it for the screen,
 * then grades its colours a little (see grading.ts). Shadows
 * and ambient occlusion of the static scene are baked (see BakedLighting), so
 * none is computed per frame.
 */
export class View {
  readonly renderer: THREE.WebGLRenderer;
  readonly scene = new THREE.Scene();
  readonly camera: THREE.PerspectiveCamera;
  readonly controls: OrbitControls;
  readonly lighting: Lighting;
  private readonly sky: THREE.Mesh;
  private readonly composer: EffectComposer;

  constructor(container: HTMLElement) {
    // the composer's buffer does the antialiasing, not the canvas
    this.renderer = new THREE.WebGLRenderer({ antialias: false });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.setSize(window.innerWidth, window.innerHeight);
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFShadowMap; // softened by shadow.radius
    // keeps white surfaces white instead of greying them like filmic curves do
    this.renderer.toneMapping = THREE.NeutralToneMapping;
    this.renderer.toneMappingExposure = EXPOSURE;
    container.appendChild(this.renderer.domElement);

    this.scene.background = HAZE_COLOR;
    this.scene.fog = new THREE.Fog(HAZE_COLOR, HAZE_NEAR, HAZE_FAR);
    this.sky = buildSkyDome(SKY_RADIUS);
    this.scene.add(this.sky);
    this.camera = new THREE.PerspectiveCamera(45, window.innerWidth / window.innerHeight, 1, 20_000);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.maxPolarAngle = Math.PI * 0.49; // don't go under the ground
    this.lighting = new Lighting(this.scene);

    // half floats keep the light linear until the output pass tone-maps it;
    // 4× multisampling smooths edges, including thin ones like barrier tops far away
    const target = new THREE.WebGLRenderTarget(1, 1, { type: THREE.HalfFloatType, samples: 4 });
    this.composer = new EffectComposer(this.renderer, target);
    this.composer.setSize(window.innerWidth, window.innerHeight); // a given buffer keeps its own size until told
    this.composer.addPass(new RenderPass(this.scene, this.camera));
    // on the linear light, before tone-mapping
    this.composer.addPass(buildBloomPass());
    this.composer.addPass(new OutputPass());
    this.composer.addPass(buildGradingPass());

    window.addEventListener("resize", () => this.resize());
  }

  private resize(): void {
    this.camera.aspect = window.innerWidth / window.innerHeight;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(window.innerWidth, window.innerHeight);
    this.composer.setSize(window.innerWidth, window.innerHeight);
  }

  /** Point the camera at `target` from a distance, looking down at an angle. */
  frame(target: THREE.Vector3, distance: number): void {
    this.controls.target.copy(target);
    this.camera.position.copy(target).add(new THREE.Vector3(0.5, 0.7, 0.8).normalize().multiplyScalar(distance));
    this.controls.update();
  }

  /**
   * Adjust everything that depends on how far the camera is from what it looks at.
   *
   * The near clipping plane moves out as the camera pulls back. Depth precision
   * depends on the near plane, and the ground sits only 10 cm under the road, so
   * a fixed small near plane would make road and ground flicker when seen from
   * far away.
   */
  private updateForDistance(): void {
    const distance = this.camera.position.distanceTo(this.controls.target);
    this.camera.near = THREE.MathUtils.clamp(distance * 0.01, 0.1, 50);
    this.camera.far = distance + 6000;
    this.camera.updateProjectionMatrix();
    this.sky.position.copy(this.camera.position);
  }

  /**
   * Start drawing every frame. `onFrame` runs first with the real time since the
   * previous frame [s], to move things (and possibly the camera).
   */
  start(onFrame: (dt: number) => void): void {
    const clock = new THREE.Clock();
    this.renderer.setAnimationLoop(() => {
      const dt = Math.min(clock.getDelta(), 0.1);
      onFrame(dt);
      if (this.controls.enabled) this.controls.update();
      this.updateForDistance();
      this.composer.render();
    });
  }
}

/**
 * Bloom (see BLOOM), at half the resolution the composer gives it: the glow is
 * soft, so it looks the same, and its blurs cost a quarter as much.
 */
function buildBloomPass(): UnrealBloomPass {
  const bloom = new UnrealBloomPass(new THREE.Vector2(window.innerWidth, window.innerHeight), BLOOM.strength, BLOOM.radius, BLOOM.threshold);
  const setSize = bloom.setSize.bind(bloom);
  bloom.setSize = (width, height) => setSize(Math.max(1, Math.round(width / 2)), Math.max(1, Math.round(height / 2)));
  return bloom;
}
