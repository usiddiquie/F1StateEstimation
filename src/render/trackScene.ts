import * as THREE from "three";
import type { World } from "../sim/world";
import { buildBarrierGeometry } from "./barrierMesh";
import type { SceneFrame } from "./frame";
import { buildPlatformGeometry } from "./platformMesh";
import { buildRoadGeometry } from "./roadMesh";
import { buildRunoffGeometry } from "./runoffMesh";

/**
 * Colours: everything is a slightly different off-white so the surfaces can be
 * told apart once lit. No textures.
 */
const COLORS = {
  road: 0xcfcfcb,
  barrier: 0xfafaf8,
  ground: 0xf1efe9,
  platformSides: 0xdedbd3,
};

/** All static meshes of the track scene: road, run-off, barriers and the platform. */
export function buildTrackScene(world: World, frame: SceneFrame): THREE.Group {
  const group = new THREE.Group();

  const road = new THREE.Mesh(
    buildRoadGeometry(world.track, frame),
    new THREE.MeshStandardMaterial({
      color: COLORS.road,
      roughness: 0.85,
      // drawn as if slightly nearer the camera, an extra guard against the ground
      // (10 cm below) showing through at long range
      polygonOffset: true,
      polygonOffsetFactor: -1,
      polygonOffsetUnits: -1,
    }),
  );
  road.receiveShadow = true;
  group.add(road);

  // the run-off between road and barriers, in the ground's colour
  const runoff = new THREE.Mesh(
    buildRunoffGeometry(world.track, world.ground.runoff, frame),
    new THREE.MeshStandardMaterial({
      color: COLORS.ground,
      roughness: 1,
      polygonOffset: true,
      polygonOffsetFactor: -1,
      polygonOffsetUnits: -1,
    }),
  );
  runoff.receiveShadow = true;
  group.add(runoff);

  const barriers = new THREE.Mesh(
    buildBarrierGeometry(world.barriers, frame),
    new THREE.MeshStandardMaterial({ color: COLORS.barrier, roughness: 0.7 }),
  );
  barriers.castShadow = true;
  barriers.receiveShadow = true;
  group.add(barriers);

  const platform = buildPlatformGeometry(world, frame);
  const top = new THREE.Mesh(platform.top, new THREE.MeshStandardMaterial({ color: COLORS.ground, roughness: 1 }));
  top.castShadow = true; // hills shade the valleys when the sun is low
  top.receiveShadow = true;
  group.add(top);
  const sides = new THREE.Mesh(platform.sides, new THREE.MeshStandardMaterial({ color: COLORS.platformSides, roughness: 1 }));
  sides.receiveShadow = true;
  group.add(sides);

  return group;
}
