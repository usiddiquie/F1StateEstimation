# Visual polish

What was done, and what is left. Nothing here affects the simulation.

## Done

1. **Baked lighting for the static scene** (`npm run bake`, scripts/bake-lighting.ts).
   Sun visibility and sky visibility (ambient occlusion) are traced offline on
   every core against a small BVH of our own (scripts/bake/bvh.ts) and stored
   next to the track:
   - road, run-off and 4 m of ground beyond the barriers in a "ribbon" texture
     addressed by distance along the lap and offset from the centreline, 15 cm
     texels, cut into chunks stacked in a 4096-wide image;
   - the rest of the terrain in a 1 m top-down texture;
   - the barriers per vertex.

   The shaders scale the sun by the first and the sky light by the second
   (src/render/bakedLighting.ts). Shadows reach the horizon and cost nothing
   per frame. The page warns in the console when the bake is stale.
2. **Live shadow for the car only**: a 12 m shadow box following the car
   (src/render/lighting.ts), a soft contact patch under it, and its sunlight
   dimmed where the baked lighting has the road in shade.
3. **Cheap extras**
   - Environment map: a sky dome, prefiltered, reflected by the car only; the
     paint has a clear coat (src/render/sky.ts, carMesh.ts).
   - Kerbs at every corner tighter than 250 m, white lines along the road
     edges, a start line (src/render/markingsMesh.ts). The dip where the
     run-off narrows at La Source is baked as level, which hides it.
   - Haze from 300 m, under a sky gradient background.
   - Antialiasing: GTAO was dropped (the bake replaces it), so the composer
     draws into a 4× multisampled buffer; better on thin edges than SMAA.
   - A gentle colour grade: lifted shadows, cool shadows and warm highlights,
     a little saturation, a faint vignette (src/render/grading.ts).

## Not done

- **Bloom**: tried, but the sky is darker than the sunlit white surfaces, so a
  threshold low enough to catch the sky makes the whole scene glow.
- **Moving the sun** (a time-of-day slider) would mean re-baking: fine
  offline, too slow live.
