import * as THREE from "three";
import { SceneFrame } from "./render/frame";
import { buildTrackScene } from "./render/trackScene";
import { View } from "./render/view";
import type { TrackJSON } from "./sim/trackData";
import { createWorld } from "./sim/world";

async function main() {
  const json = (await (await fetch("/tracks/spa.json")).json()) as TrackJSON;
  const world = createWorld(json);
  const { track } = world;
  // heights in the scene are relative to the lowest point of the track
  const frame = new SceneFrame(Math.min(...json.centerline.z));

  const view = new View(document.body);
  const trackScene = buildTrackScene(world, frame);
  view.scene.add(trackScene);

  // start with the whole track in view
  const bounds = new THREE.Box3().setFromObject(trackScene).getBoundingSphere(new THREE.Sphere());
  view.frame(bounds.center, bounds.radius * 1.9);
  view.start(() => {});

  // in development, expose the main objects to the browser console for poking around;
  // lookAt(s) moves the camera to the point s metres along the lap, e.g. lookAt(944) for Eau Rouge
  if (import.meta.env.DEV) {
    const lookAt = (s: number, offset: [number, number, number] = [25, 30, 40]) => {
      const p = track.at(s);
      const target = frame.toVector(p.x, p.y, p.z);
      view.controls.target.copy(target);
      view.camera.position.copy(target).add(new THREE.Vector3(...offset));
      view.controls.update();
    };
    Object.assign(window, { THREE, view, world, frame, lookAt });
  }
}

main();
