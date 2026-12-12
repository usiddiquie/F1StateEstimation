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

/**
 * All static meshes of the track scene: road, run-off, barriers and the platform.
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
    receiveGroundLights(new THREE.MeshStandardMaterial({
      color: COLORS.road,
      roughness: 0.85,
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

  // the run-off between road and barriers, in the ground's colour
  const runoff = new THREE.Mesh(
    buildRunoffGeometry(world.track, world.ground.runoff, frame),
    receiveGroundLights(new THREE.MeshStandardMaterial({
      color: COLORS.ground,
      roughness: 1,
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
    new THREE.MeshStandardMaterial({ color: COLORS.barrier, roughness: 0.7 }),
  );
  barriers.receiveShadow = true;
  if (baked?.attachToBarriers(barriers.geometry)) baked.apply(barriers.material, "vertex");
  group.add(barriers);

  const platform = buildPlatformGeometry(world, frame);
  const top = new THREE.Mesh(platform.top, receiveGroundLights(new THREE.MeshStandardMaterial({ color: COLORS.ground, roughness: 1 })));
  top.receiveShadow = true;
  baked?.apply(top.material, "terrain");
  group.add(top);
  const sides = new THREE.Mesh(platform.sides, new THREE.MeshStandardMaterial({ color: COLORS.platformSides, roughness: 1 }));
  sides.receiveShadow = true;
  group.add(sides);

  baked?.check([road.geometry, runoff.geometry, barriers.geometry, top.geometry]);
  return group;
}
