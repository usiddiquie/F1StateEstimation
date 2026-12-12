import * as THREE from "three";
import { assetUrl } from "./assetUrl";
import { ESTIMATOR_KINDS } from "./estimation/kinds";
import { WorkerBank } from "./estimation/workerBank";
import { CameraRig } from "./render/cameraRig";
import { CarMesh } from "./render/carMesh";
import { BeamMatchView } from "./render/beamMatchView";
import { EstimatesView } from "./render/estimatesView";
import { SceneFrame } from "./render/frame";
import { buildRacingLineMesh } from "./render/racingLineMesh";
import { BakedLighting } from "./render/bakedLighting";
import { buildEnvironment } from "./render/sky";
import { buildTrackScene } from "./render/trackScene";
import { View } from "./render/view";
import { Simulation } from "./sim/simulation";
import type { TrackJSON } from "./sim/trackData";
import { createWorld } from "./sim/world";
import { buildControls, type PlaybackState } from "./ui/controls";
import { addEstimatorControls } from "./ui/estimatorControls";
import { addEstimatorPlots, addLidarPlots } from "./ui/estimatorPlots";
import { Dock } from "./ui/dock";
import { Hud } from "./ui/hud";
import { LoadingScreen } from "./ui/loading";
import { LidarPlot } from "./ui/lidarPlot";
import { PlotPanel } from "./ui/plotPanel";
import { addSensorControls } from "./ui/sensorControls";
import { addSensorPlots } from "./ui/sensorPlots";
import { TheoryPane } from "./ui/theoryPane";

const loading = new LoadingScreen(7);

async function main() {
  await loading.step("downloading the track");
  const json = (await (await fetch(assetUrl("tracks/spa.json"))).json()) as TrackJSON;
  await loading.step("reading the track");
  const world = createWorld(json);
  const { track } = world;
  // heights in the scene are relative to the lowest point of the track
  const frame = new SceneFrame(Math.min(...json.centerline.z));

  const view = new View(document.body);
  await loading.step("loading the baked lighting");
  const baked = await BakedLighting.load(json.id);
  await loading.step("building the scene");
  const trackScene = buildTrackScene(world, frame, baked);
  view.scene.add(trackScene);
  const racingLine = buildRacingLineMesh(world, frame);
  racingLine.visible = false; // shown from the control panel
  view.scene.add(racingLine);

  // the car starts just before the line, rolling at the planned speed
  await loading.step("planning the racing line's speeds");
  const sim = new Simulation(world);
  // the filters, run side by side on the car's sensors, each in a web worker
  const bank = new WorkerBank(sim, ["pf"]);
  const start = world.racingLine.length - 150;
  const resetCar = () => {
    sim.laps.length = 0;
    sim.placeCar(start, sim.profile.speedAt(start));
  };
  resetCar();
  await loading.step("loading the car");
  const carMesh = await CarMesh.load(sim.options.car, frame, (x, y) => world.ground.height(x, y));
  carMesh.setEnvironment(buildEnvironment(view.renderer));
  view.scene.add(carMesh.group, carMesh.contactPatch);
  const rig = new CameraRig(view);
  rig.setMode("chase");

  const estimatesView = new EstimatesView(frame, bank, sim);
  const beamViews = ESTIMATOR_KINDS.filter((k) => k.lidar).map((k) => new BeamMatchView(world, frame, k.id));
  for (const b of beamViews) view.scene.add(b.group);

  const state: PlaybackState = { timeScale: 1, paused: false };
  // down the left: buttons that choose what shows, then under them the live
  // plots, the lidar plot and the HUD, which scroll together
  const dock = new Dock(document.body);
  const plots = new PlotPanel(dock.container, () => sim.time);
  addEstimatorPlots(plots, bank);
  addLidarPlots(plots, bank);
  addSensorPlots(plots, sim);
  const { length, width } = sim.options.car;
  const lidarPlot = new LidarPlot(dock.container, { length, width, mountForward: sim.sensors.lidar.config.mountForward });
  const hud = new Hud(dock.container);
  const plotRow = dock.row("plots");
  for (const name of plots.groupNames) dock.toggle(plotRow, name, () => plots.isShown(name), (v) => plots.setShown(name, v));
  const panels = dock.row("panels");
  dock.toggleElement(panels, "lidar", lidarPlot.element);
  dock.toggleElement(panels, "stats", hud.element);
  // beside the column rather than in it: wider, and it scrolls on its own
  const theory = new TheoryPane(document.body, () => dock.refresh());
  dock.toggleElement(panels, "theory", theory.element, false);
  const gui = buildControls(
    sim,
    rig,
    state,
    () => {
      resetCar();
      plots.clear();
    },
    racingLine,
    trackScene.getObjectByName("trees"),
  );
  addEstimatorControls(gui, bank, estimatesView, beamViews);
  addSensorControls(gui, sim.sensors, lidarPlot);

  // the baked sunlight on the road under the car, averaged from nose to tail so
  // it dims gradually as the car drives into a shadow
  const sunOnCar = () => {
    const { x, y, yaw } = sim.car;
    let sum = 0;
    for (const d of [-1.6, -0.8, 0, 0.8, 1.6]) {
      const p = world.index.project(x + d * Math.cos(yaw), y + d * Math.sin(yaw));
      sum += baked!.sunAt(p.s, p.lateral);
    }
    return sum / 5;
  };

  await loading.step("drawing the first frame");
  // real-time stepping: run as many fixed physics steps as the frame's time covers
  let owed = 0;
  view.start((dt) => {
    const x0 = sim.car.x, y0 = sim.car.y;
    if (!state.paused) {
      owed += dt * state.timeScale;
      const steps = Math.floor(owed / sim.options.physicsDt);
      for (let i = 0; i < steps; i++) sim.step();
      owed -= steps * sim.options.physicsDt;
    }
    bank.send();
    carMesh.update(sim.car, Math.hypot(sim.car.x - x0, sim.car.y - y0));
    view.lighting.follow(carMesh.group.position);
    if (baked) carMesh.setSunlight(sunOnCar());
    rig.update(carMesh.group.position, sim.car.yaw, dt);
    // what the screen is shown of the filters this frame
    const snapshots = bank.snapshots();
    estimatesView.update(snapshots);
    estimatesView.render(view.renderer);
    for (const b of beamViews) b.update(snapshots);
    hud.update(sim, snapshots, state.timeScale, state.paused);
    plots.draw();
    lidarPlot.update(sim.sensors.latest.lidar);
  });

  // in development, expose the main objects to the browser console for poking around;
  // lookAt(s) switches to the free camera at the point s metres along the lap,
  // e.g. lookAt(944) for Eau Rouge
  if (import.meta.env.DEV) {
    const lookAt = (s: number, offset: [number, number, number] = [25, 30, 40]) => {
      rig.setMode("free");
      const p = track.at(s);
      const target = frame.toVector(p.x, p.y, p.z);
      view.controls.target.copy(target);
      view.camera.position.copy(target).add(new THREE.Vector3(...offset));
      view.controls.update();
    };
    Object.assign(window, { THREE, view, world, frame, sim, bank, rig, state, carMesh, baked, racingLine, lidarPlot, estimatesView, beamViews, plots, lookAt });
  }
}

main().then(
  () => loading.finish(),
  (e) => {
    console.error(e);
    loading.fail(e);
  },
);
