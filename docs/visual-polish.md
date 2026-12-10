# Visual polish: ideas for later

Nothing here affects the simulation. Best done after the sensors and filters are
in. Rough order of value.

## 1. Bake lighting for the static scene

The sun doesn't move and the track never changes, so the shadows and ambient
occlusion of the road, run-off, barriers and terrain can be computed once and
stored, instead of being recomputed every frame.

- **Per vertex**: store a brightness in each vertex. No textures, but too coarse
  for crisp barrier shadows on our current meshes.
- **Lightmap**: a texture laid over the track meshes. Sharper.
- **How**: cast rays towards the sun (shadow) and over the hemisphere (ambient
  occlusion) with `three-mesh-bvh`. Either at startup or in an offline Node
  script that writes a file next to `public/tracks/spa.json`.
- **Gain**: shadows reach the horizon, cost nothing per frame, and the shadow box
  and bias settings in `src/render/lighting.ts` go away (with the bugs they caused:
  detached barrier shadows, shadows ending 40 m ahead).
- **Catch**: moving the sun (say, a time-of-day slider) means re-baking. Fine
  offline, slow live.

## 2. Live shadow for the car only

With the static scene baked, the only moving shadow caster is the car:

- a small, sharp shadow map that follows the car, or
- a cheap soft "contact shadow" blob under it.

Fallback if we don't bake: three.js cascaded shadow maps (`CSM` addon), several
shadow maps at different ranges, sharp near the camera and coarser far away.

## 3. Cheap extras (no textures needed)

- **Environment map** so the car's body and glass catch reflections: three.js
  `RoomEnvironment` or a sky gradient. Biggest win for the car.
- **Kerbs and road markings**: red and white kerbs on the run-off at corners
  (would also hide the faint edge where the run-off narrows at La Source), edge
  lines. As extra geometry or a small shader.
- **Haze**: a faint fade in the far distance so the hills recede. Not the fog at
  the platform edges, which we didn't want.
- **Antialiasing**: post-processing (the GTAO pass) turned off the renderer's
  built-in antialiasing; an SMAA pass at the end of the composer would bring
  smooth edges back.
- **Small touches**: slight lift in the shadows, gentle colour grading, maybe a
  little bloom on the sky.

## Suggested start

Baked lightmap plus car-only live shadow, then the environment map and SMAA.
