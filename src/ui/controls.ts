import GUI from "lil-gui";
import type * as THREE from "three";
import type { CameraMode, CameraRig } from "../render/cameraRig";
import type { Simulation } from "../sim/simulation";

/** What the render loop reads every frame. */
export interface PlaybackState {
  timeScale: number;
  paused: boolean;
}

/**
 * The control panel (top right).
 *
 * - Road grip is the real friction of the tarmac. Believed grip is what the
 *   controller plans its speeds with, and margin is how much of that it dares
 *   use. Lower the road grip and leave the belief alone, and the car arrives at
 *   corners too fast and runs wide.
 * - Time scale speeds the simulation up or slows it down; the physics step is
 *   the same, there are just more or fewer of them per frame.
 * - Under "View": the camera, and "racing line", which shows or hides the line
 *   the controller follows, drawn on the road, and "trees", which shows or
 *   hides the trees, for a faster frame on a slow machine.
 *
 * The panel starts open, with its folders closed.
 */
export function buildControls(
  sim: Simulation,
  rig: CameraRig,
  playback: PlaybackState,
  resetCar: () => void,
  racingLine: THREE.Object3D,
  trees: THREE.Object3D | undefined,
): GUI {
  const gui = new GUI({ title: "Controls" });
  const grip = {
    road: sim.options.roadGrip,
    believed: sim.options.believedGrip,
    margin: sim.options.margin,
    linked: true,
  };

  const conditions = gui.addFolder("Grip");
  const believedCtrl = conditions
    .add(grip, "believed", 0.3, 1.2, 0.01)
    .name("controller believes")
    // rebuilding the speed profile takes a moment, so only when the slider is let go
    .onFinishChange((v: number) => sim.setBelievedGrip(v, grip.margin));
  conditions
    .add(grip, "road", 0.3, 1.2, 0.01)
    .name("road grip")
    .onChange((v: number) => {
      sim.setRoadGrip(v);
      if (grip.linked) {
        grip.believed = v;
        believedCtrl.updateDisplay();
      }
    })
    .onFinishChange((v: number) => {
      if (grip.linked) sim.setBelievedGrip(v, grip.margin);
    });
  conditions.add(grip, "linked").name("controller knows grip");
  conditions
    .add(grip, "margin", 0.5, 1.0, 0.01)
    .name("margin used")
    .onFinishChange((v: number) => sim.setBelievedGrip(grip.believed, v));
  conditions.close();

  const time = gui.addFolder("Time");
  time.add(playback, "timeScale", [0.1, 0.25, 0.5, 1, 2, 5, 10, 20]).name("time scale");
  time.add(playback, "paused");
  time.add({ resetCar }, "resetCar").name("reset car");
  time.close();

  const view = gui.addFolder("View");
  const camera = { mode: rig.mode as CameraMode };
  view
    .add(camera, "mode", ["chase", "orbit", "free"])
    .name("camera")
    .onChange((m: CameraMode) => rig.setMode(m));
  view.add(racingLine, "visible").name("racing line");
  if (trees) view.add(trees, "visible").name("trees");
  view.close();

  return gui;
}
