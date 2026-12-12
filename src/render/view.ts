import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { EffectComposer } from "three/addons/postprocessing/EffectComposer.js";
import { GTAOPass } from "three/addons/postprocessing/GTAOPass.js";
import { OutputPass } from "three/addons/postprocessing/OutputPass.js";
import { RenderPass } from "three/addons/postprocessing/RenderPass.js";
import { Lighting } from "./lighting";
import { buildSkyDome, SKY } from "./sky";

/**
 * Haze: things fade towards the horizon's colour with distance, so far hills
 * recede. Linear from HAZE_NEAR to HAZE_FAR [m], but the furthest anything is
 * drawn is about 8 km, so it never gets more than about half way.
 */
const HAZE_NEAR = 300;
const HAZE_FAR = 16_000;
/** the sky's radius: inside the camera's far plane, outside everything else [m] */
const SKY_RADIUS = 5000;

/**
 * Renderer, camera, orbit controls, lighting and post-processing.
 *
 * Left-drag rotates, right-drag pans, scroll zooms.
 *
 * Rendering goes through an effect composer: the scene is drawn, then ambient
 * occlusion (GTAO) darkens creases and contact points, which is what makes an
 * all-white scene readable.
 */
export class View {
  readonly renderer: THREE.WebGLRenderer;
  readonly scene = new THREE.Scene();
  readonly camera: THREE.PerspectiveCamera;
  readonly controls: OrbitControls;
  readonly lighting: Lighting;
  private readonly sky: THREE.Mesh;
  private readonly composer: EffectComposer;
  private readonly ao: GTAOPass;

  constructor(container: HTMLElement) {
    this.renderer = new THREE.WebGLRenderer({ antialias: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.setSize(window.innerWidth, window.innerHeight);
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFShadowMap; // softened by shadow.radius
    // keeps white surfaces white instead of greying them like filmic curves do
    this.renderer.toneMapping = THREE.NeutralToneMapping;
    container.appendChild(this.renderer.domElement);

    this.scene.background = SKY.horizon;
    this.scene.fog = new THREE.Fog(SKY.horizon, HAZE_NEAR, HAZE_FAR);
    this.sky = buildSkyDome(SKY_RADIUS);
    this.sky.userData.noAmbientOcclusion = true;
    this.scene.add(this.sky);
    this.camera = new THREE.PerspectiveCamera(45, window.innerWidth / window.innerHeight, 1, 20_000);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.maxPolarAngle = Math.PI * 0.49; // don't go under the ground
    this.lighting = new Lighting(this.scene);

    this.composer = new EffectComposer(this.renderer);
    this.composer.addPass(new RenderPass(this.scene, this.camera));
    this.ao = new OverlayAwareGTAOPass(this.scene, this.camera, window.innerWidth, window.innerHeight);
    this.ao.blendIntensity = 0.8;
    this.composer.addPass(this.ao);
    this.composer.addPass(new OutputPass());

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
    // the occlusion radius is in metres: about a metre close up, wider from afar
    this.ao.updateGtaoMaterial({ radius: THREE.MathUtils.clamp(distance * 0.02, 0.8, 30) });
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
 * Ambient occlusion that leaves out overlays (estimates, beams): anything
 * inside an object with `userData.noAmbientOcclusion`. GTAO only skips plain
 * lines and points by itself, so a translucent patch on the ground got a dark
 * halo, as if it were a solid slab.
 */
class OverlayAwareGTAOPass extends GTAOPass {
  _overrideVisibility(): void {
    // @ts-expect-error: not in three's type declarations, but GTAOPass calls it
    // before drawing the depth and normals it shades from
    super._overrideVisibility();
    // @ts-expect-error: as above, restored by _restoreVisibility
    const cache = this._visibilityCache as THREE.Object3D[];
    this.scene.traverse((o) => {
      if (o.visible && (o.userData.noAmbientOcclusion || (o as { isLineSegments2?: boolean }).isLineSegments2)) {
        o.visible = false;
        cache.push(o);
      }
    });
  }
}
