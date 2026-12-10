import * as THREE from "three";
import { buildRoadGeometry } from "./render/roadMesh";
import { SceneFrame } from "./render/frame";
import { View } from "./render/view";
import type { TrackJSON } from "./sim/trackData";
import { createWorld } from "./sim/world";

async function main() {
  const json = (await (await fetch("/tracks/spa.json")).json()) as TrackJSON;
  const world = createWorld(json);
  const { track } = world;
  const frame = new SceneFrame(Math.min(...json.centerline.z));

  const view = new View(document.body);
  view.scene.add(new THREE.HemisphereLight(0xffffff, 0xb8b4ad, 1.2));
  const sun = new THREE.DirectionalLight(0xffffff, 2.0);
  sun.position.set(800, 1200, 600);
  view.scene.add(sun);

  const road = new THREE.Mesh(
    buildRoadGeometry(track, frame),
    new THREE.MeshStandardMaterial({ color: 0xd4d4d0, roughness: 0.9 }),
  );
  view.scene.add(road);

  road.geometry.computeBoundingSphere();
  const bs = road.geometry.boundingSphere!;
  view.frame(bs.center, bs.radius * 2.2);
  view.start(() => {});

  // in development, expose the main objects to the browser console for poking around
  if (import.meta.env.DEV) Object.assign(window, { THREE, view, world, frame });
}

main();
