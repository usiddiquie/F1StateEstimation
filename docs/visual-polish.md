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

4. **Coloured, textured surfaces** (src/render/surfaces.ts): dark asphalt,
   a red-brown run-off, silver barriers, grass beyond them and soil on the
   platform's sides. No image files: one 256² tileable noise texture is made
   at startup (~10 ms) and each surface samples it 3–7 times at unrelated
   scales in world coordinates, for a tint, a roughness change and a bump.
   Mipmapped and used linearly, so far away it averages to the plain colour;
   the grass's large patches are also turned, and its soft light spots
   (a 40 m tile) are turned and slowly warped, so no tiling grid or repeat
   shows from high up.
5. **A brighter sky, and bloom** (src/render/sky.ts, view.ts, lighting.ts).
   Above the horizon the sky is drawn 1.2× its colours, and a narrow band
   along the horizon up to 2.1×, so that band is brighter than any sunlit
   surface, even white paint; the sun, the sky light and the exposure went up
   to suit the darker ground. That separation is what makes bloom work: its
   threshold (1.1, linear) catches the horizon band and sun glints but not the
   ground, so the skyline glows softly while the track stays crisp. (The whole
   sky was once 2.2×: tone mapping then washed its blue and its clouds out to
   near white, so the extra brightness is now kept to the band, where the
   clouds have already faded into the haze.)
   Kept weak and tight, and drawn at half resolution: no measurable cost here
   (still at 120 Hz). The haze fades to the horizon's plain colour, so far
   hills stay a shade darker than the sky behind them.
6. **The filters' drawings as light on the ground** (src/render/groundLights.ts).
   Not a disc drawn over the scene but a pool of the filter's colour added
   as light by the ground's own shaders (road, lines, kerbs, run-off, racing
   line, grass): it follows every bump, takes on the texture underneath,
   and the barriers hide it like they hide the road. Widths are in metres,
   so it shrinks with distance like the rest of the scene: a crisp ring
   round a pool brightest at the centre. The light never lifts a pixel past
   1.0, under the bloom threshold, so kerbs and lines crossing the ring far
   off don't twinkle. Where filters' pools overlap their light adds up. A
   pool bigger than about a car's ellipse dims with its area, like a lamp
   spread wider, so dead reckoning's (kilometres across) doesn't tint the
   whole scene; its ring stays.
   The estimate dots are worked out the same way. The sigma points and
   particles, hundreds of spots, are drawn each frame from straight above
   into a 2048² light map (16–256 m square round them, moved in whole
   texels, mipmapped so far-off spots don't twinkle) that the ground shaders
   look up; where particles crowd, their light adds up. Nothing is drawn
   over the scene any more, so the car no longer needs a draw order.

7. **Clouds** (src/render/sky.ts). Painted on the sky dome, not objects:
   the surfaces' noise texture laid on a flat layer overhead, its peaks drawn
   as cloud, shaded by comparing the density a step towards the sun (lit
   edges, grey undersides), faded into the horizon's haze. Their sunlit tops
   are brighter than the blue round them, as real clouds are. Four texture
   lookups per sky pixel, no draw calls; the car's reflections get them free,
   since the environment map is made from the same dome.
8. **Trees** (src/render/trees.ts). About 11,800 low-poly conifers and
   broadleaf trees (about 60 triangles each). Nearly all stand in a belt of
   woods along the track, dense for 50 m beyond the clearance and thinning
   over the next 40 m, in clumps and clearings, so from the car the view out
   is mostly trees; thinner woods behind the belt where the large noise
   patches are high, gone by 180 m out, so no trees are spent on ground
   nobody sees from the car; a few lone trees elsewhere, none within 15.5 m
   of the road edge (beyond the barrier and the flat ground behind it).
   Placement is seeded, so the page and the bake agree. One instanced mesh
   per kind per 400 m chunk (60 meshes) so chunks out of view are skipped;
   Lambert, no live shadows. Their shadows and the shade under the woods are
   baked into the ground (the bake traces their triangles too); the trees
   themselves aren't. The control panel can hide them on a slow machine.
   They are not in the simulation: the lidar doesn't see them.

## Not done

- **Moving the sun** (a time-of-day slider) would mean re-baking: fine
  offline, too slow live.
