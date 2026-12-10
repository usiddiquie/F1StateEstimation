import * as THREE from "three";
import { buildBarrierGeometry } from "./render/barrierMesh";
import { buildPlatformGeometry } from "./render/platformMesh";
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

  const barriers = new THREE.Mesh(
    buildBarrierGeometry(world.barriers, frame),
    new THREE.MeshStandardMaterial({ color: 0xf4f4f2, roughness: 0.8 }),
  );
  view.scene.add(barriers);

  const t0 = performance.now();
  const platform = buildPlatformGeometry(world, frame);
  console.log(`platform built in ${(performance.now() - t0).toFixed(0)} ms`);
  view.scene.add(new THREE.Mesh(platform.top, new THREE.MeshStandardMaterial({ color: 0xf2f0eb, roughness: 1 })));
  view.scene.add(new THREE.Mesh(platform.sides, new THREE.MeshStandardMaterial({ color: 0xe0ddd6, roughness: 1 })));

  road.geometry.computeBoundingSphere();
  const bs = road.geometry.boundingSphere!;
  view.frame(bs.center, bs.radius * 2.2);
  view.start(() => {});

  // in development, expose the main objects to the browser console for poking around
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
