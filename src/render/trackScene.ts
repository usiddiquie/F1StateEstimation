import * as THREE from "three";
import type { World } from "../sim/world";
import { buildBarrierGeometry } from "./barrierMesh";
import type { BakedLighting } from "./bakedLighting";
import type { SceneFrame } from "./frame";
import { receiveGroundLights } from "./groundLights";
import { buildKerbGeometry, buildLineGeometry, kerbMaterial, lineMaterial } from "./markingsMesh";
import { buildPlatformGeometry } from "./platformMesh";
import { buildRoadGeometry } from "./roadMesh";
import { buildRunoffGeometry } from "./runoffMesh";
import { surfaceMaterial } from "./surfaces";
import { buildTrees, placeTrees, treeFingerprint } from "./trees";

/**
 * All static meshes of the track scene: road, run-off, barriers, the platform
 * and the trees on it (a group named "trees", see trees.ts).
 *
 * Dark asphalt, a red-brown run-off, silver barriers and grass beyond, each
 * with a procedural texture (see surfaces.ts).
 *
 * The ground (not the barriers) receives the ground lights (see groundLights.ts).
 *
 * Their shadows and ambient occlusion are baked (see BakedLighting), so none of
 * them casts a live shadow. They still receive the car's.
 */
export function buildTrackScene(world: World, frame: SceneFrame, baked: BakedLighting | null): THREE.Group {
  const group = new THREE.Group();

  const road = new THREE.Mesh(
    buildRoadGeometry(world.track, frame),
    receiveGroundLights(surfaceMaterial("asphalt", {
      // drawn as if slightly nearer the camera, an extra guard against the ground
      // (10 cm below) showing through at long range
      polygonOffset: true,
      polygonOffsetFactor: -1,
      polygonOffsetUnits: -1,
    })),
  );
  road.receiveShadow = true;
  baked?.apply(road.material, "ribbon");
  group.add(road);

  // the run-off between road and barriers
  const runoff = new THREE.Mesh(
    buildRunoffGeometry(world.track, world.ground.runoff, frame),
    receiveGroundLights(surfaceMaterial("runoff", {
      polygonOffset: true,
      polygonOffsetFactor: -1,
      polygonOffsetUnits: -1,
    })),
  );
  runoff.receiveShadow = true;
  baked?.apply(runoff.material, "ribbon");
  group.add(runoff);

  // painted lines on the road and kerbs on the run-off, lit like what they lie on
  for (const mesh of [
    new THREE.Mesh(buildLineGeometry(world.track, frame), receiveGroundLights(lineMaterial())),
    new THREE.Mesh(buildKerbGeometry(world.track, world.ground.runoff, frame), receiveGroundLights(kerbMaterial())),
  ]) {
    mesh.receiveShadow = true;
    baked?.apply(mesh.material, "ribbon");
    group.add(mesh);
  }

  const barriers = new THREE.Mesh(
    buildBarrierGeometry(world.barriers, frame),
    surfaceMaterial("barrier"),
  );
  barriers.receiveShadow = true;
  if (baked?.attachToBarriers(barriers.geometry)) baked.apply(barriers.material, "vertex");
  group.add(barriers);

  const platform = buildPlatformGeometry(world, frame);
  const top = new THREE.Mesh(platform.top, receiveGroundLights(surfaceMaterial("grass")));
  top.receiveShadow = true;
  baked?.apply(top.material, "terrain");
  group.add(top);
  const sides = new THREE.Mesh(platform.sides, surfaceMaterial("soil"));
  sides.receiveShadow = true;
  group.add(sides);

  const trees = placeTrees(world);
  group.add(buildTrees(trees, frame));

  baked?.check([road.geometry, runoff.geometry, barriers.geometry, top.geometry], [treeFingerprint(trees)]);
  return group;
}
