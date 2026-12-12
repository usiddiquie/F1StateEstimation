# State estimation on a race track

A browser simulation of a car lapping Spa-Francorchamps, built up towards a state
estimation demo: the car will carry a lidar and an IMU, and Bayes filters will
estimate its state (later, SLAM).

Current stage: **a car with its own dynamics, driven round the racing line by a
path-following controller, carrying an IMU, wheel speed sensors and a 2D
lidar, and three filters that track it from those sensors: an extended and an
unscented Kalman filter (EKF, UKF), to within a few centimetres, and a particle
filter, to within about ten**. You can change the road's grip, and whether the
controller knows about it, and each sensor's noise. SLAM comes next.

## Running it

```bash
npm install
npm run dev        # http://localhost:5173
npm test           # unit tests for the simulation code
npm run build      # type-check and production build
npm run laps -- --laps 3 --grip 0.8 --believed 1.0   # timed laps, no graphics
npm run bake       # re-bake the scene's shadows and occlusion (about a minute)
```

The static scene's lighting is baked into `public/tracks/spa.lighting.*`.
Re-run `npm run bake` after changing the track meshes or the sun's direction;
the page warns in the console when the bake no longer matches.

The panel at the top right sets:

- **road grip**: the tarmac's real friction (1.0 is a dry road);
- **controller believes** and **margin used**: the grip the controller plans its
  speeds with, and how much of it it uses. By default the controller knows the
  road grip; untick *controller knows grip* to change one without the other;
- time scale, pause, reset, and the camera (chase, orbit around the car, free);
- whether the racing line is drawn on the road (off by default).

In orbit and free mode, left-drag rotates the view, right-drag pans, scroll
zooms. In development, the browser console has `sim`, `world`, `view`, `rig` and
`lookAt(s)`, which jumps to the point `s` metres along the lap (for example
`lookAt(944)` for Eau Rouge).

`npm run laps` runs the same simulation without graphics, about 120× faster than
real time, and prints each lap's time, worst and RMS distance from the racing
line, wall contact, time off the tarmac and recoveries. At 90% of the true grip
the car laps in about 2:51 within 2 m of the line; told the grip is 1.0 when it
is 0.8, it runs wide at most corners, hits walls and takes about 3:54.

## The car and the controller

- **Car** (`src/sim/vehicle/`): a single-track ("bicycle") model with one tyre
  per axle. Pacejka tyre curves, a friction circle shared between cornering and
  driving or braking, weight transfer, tyre load sensitivity, downforce and
  drag, and the road's slope, camber and dips and crests. Steering is rate
  limited and lags a little. The rear axle keeps its cornering grip first, as
  traction and stability control would, so an overdriven car runs wide rather
  than spinning. Physics steps at 1 kHz.
- **Barriers**: the car's outline is checked against the walls every step and
  pushed out with a bounce and friction. A car stuck for 3 s is put back on the
  racing line, and the recovery is counted.
- **Speed profile** (`control/speedProfile.ts`): the fastest speed at each point
  of the racing line for a given grip, from the cornering limit, then forward
  (engine, rear traction) and backward (braking) passes.
- **Controller** (`control/controller.ts`, 100 Hz): steering is curvature
  feedforward plus feedback on the lateral and heading error looked at 14 m
  ahead (Kapania & Gerdes, 2015); speed follows the profile with feedforward
  plus PI. It reads a `StateEstimate`, which is the true state for now and will
  be a filter's estimate later.

## The sensors

All in `src/sim/sensors/`, sampled as the simulation runs (`SensorSuite`). Each
has its own seeded noise, so a run repeats exactly. Every reading also carries
its noise-free values, for the plots and for judging filters later; a filter
must not read them.

| Sensor | Rate | Measures | Errors |
|---|---|---|---|
| IMU (`imu.ts`) | 100 Hz | specific force (everything but gravity: reads +9.81 up when parked, feels slopes and camber) and roll, pitch and yaw rates, in the car frame | white noise, plus a bias per axis that starts random and slowly wanders |
| Wheel speeds (`wheelSpeeds.ts`) | 100 Hz | speed of each of the four wheels along the direction it points; the left/right difference gives the yaw rate too | white noise, plus a fixed scale error per wheel (tyre radius) |
| Lidar (`lidar.ts`) | 10 Hz | range to the barrier walls along 360 horizontal beams, up to 80 m | range noise, dropped beams |

The lidar is 2D: it sees the walls' road-facing surfaces in the plane of the
road and nothing else. On long straights the walls look the same everywhere, so
a scan says where the car is across the track but not how far along it: a
problem the filters will have to live with.

In the browser, the left of the screen has buttons at the top that choose what
shows, and under them the live plots, the latest lidar scan and the HUD, which
scroll together when they don't fit. The lidar
scan is seen from above in the car's frame (nose up): a dot per returned beam,
optionally the beams too, with range rings; the Sensors folder of the panel sets
how far out it reaches and whether it draws the beams. The live plots come in
groups, any of which can show at once, such as all six IMU values, or speed and
distance from the racing line, each as measured against the truth. IMU axes are
fixed to the car: x forward, y left, z up; the gyroscope's rates about them are
called roll, pitch and yaw.

Each sensor's folder has two kinds of error setting. *Noise* is fresh on every
reading. *Bias* (IMU) and *tyre size error* (wheel speeds) are fixed offsets that
real sensors pick up afresh each time they are switched on: their sliders set
the spread these are drawn from, the "current" lists show the values in force,
and "switch sensors off and on" draws new ones.

## Estimation

All in `src/estimation/` (no three.js). Every filter implements one interface,
`Estimator`, so they can be swapped or run side by side:

- it is created with what a real car's engineers would know (`FilterContext`):
  the map (the walls' faces), the car's dimensions and the sensors' spec-sheet
  noise;
- it is fed **measurements**: sensor readings with the truth taken off
  (`measurements.ts`), so a filter can't peek;
- it reports an **estimate**: a state vector and its covariance.

The state is `[x, y, heading, gyroBias, speedScale, slideError]`. Speed isn't
in it: the wheel speeds measure it 100 times a second, so it is an input. The
two biases are: left alone, the gyro bias turns into a heading error that grows
with time, and a tyre size error into a distance error that grows with every
metre.

All filters share one **motion model** (`models/motion.ts`), driven by the yaw
gyro, the rear wheel speeds and the accelerometer, with the inputs averaged
over each 10 ms step. The rear axle moves the way its tyres point, give or take
their slip angle: the tyre curve read backwards for the share of grip the
cornering takes, from the full rear-tyre load (vertical acceleration, load
shifted by braking, downforce, load sensitivity). Below 90% of the rear grip
that predicts the car's sideways speed to 0.1–0.35 m/s. At the limit the curve
is flat and the slip can't be told from the force, so what the model gets
wrong is tracked as `slideError`: a state that fades over 0.5 s and whose
spread follows how hard the tyres are working.

The `Harness` (`harness.ts`) is the only part that reads the truth: it strips
it off the sensor readings, starts the filters again whenever the car is moved
(from the true pose plus an error the size of a GPS fix), and attaches the
truth they are compared with, 20 times a second (`metrics.ts`). Each filter
runs inside a `FilterRunner` (`filterRunner.ts`), which feeds it, judges it
and keeps what the screen is shown of it. `FilterBank` runs them all in one
thread, every filter taking every measurement, so its results are the same on
every run: the tests and `npm run laps` use it.

In the browser each filter runs in a web worker of its own instead
(`WorkerBank`, `filterWorker.ts`), so the page's thread is left to the
simulation and the drawing, and the filters run on other cores. Measurements
go to each worker in batches, one batch at a time. A worker that is still busy
when a lidar scan comes skips it (only the newest waiting scan is kept); IMU
and wheel speed readings are never skipped, since the prediction adds them all
up. So a slow filter takes in fewer scans rather than slowing the page: the
HUD's "scans" column shows what share it kept up with over the last 2 s. The
particle filter keeps up to about 2× real time; at 20× even its predictions
alone are too slow for it, and it falls further and further behind until the
time scale comes down. The screen sees the filters only through plain-data
snapshots and events (`snapshot.ts`), so it can't tell the two banks apart.
Position errors are measured along and across the car's direction. NEES is the
error measured in the filter's own standard deviations: it averages about 3 for
a filter that is honest about its uncertainty.

| Filter | |
|---|---|
| Dead reckoning (`deadReckoning.ts`) | The baseline: integrates the motion model and its covariance, never looks at the lidar. The default gyro bias turns the heading by ~50° in a lap. |
| EKF (`ekf.ts`) | Predicts as dead reckoning does. Each lidar scan, ~36 beams are cast against the map from the estimated pose (`models/lidar.ts`, with the range's derivatives by the pose) and applied one at a time; beams over 3σ out are rejected, and if most of a scan is, the filter widens its uncertainty and tries again. About 3 cm rms position error, 0.01° heading, NEES ~3; it works out the gyro bias and tyre size within a lap. |
| UKF (`ukf.ts`) | Takes no derivatives: it pushes sigma points (the mean, and a pair either side along each direction of the covariance's square root) through the real models and takes the mean and covariance of where they land. Predict: 23 points over the state and the five inputs' noise. Lidar: 13 points over the state, each cast against the map, and all the beams at once. As good as the EKF on a normal lap (its mean even accounts for the heading's uncertainty shortening the path, which the EKF can't); about twice as good when the car slides on a low-grip road (`npm run laps -- --grip 0.85 --believed 1`), where the models bend most. |
| Particle filter (`particleFilter.ts`) | No Gaussian at all: 500 particles, each a whole guess at the state, each moved by the motion model with its own draw of the inputs' noise. Each lidar scan, every particle casts the ~36 beams from where it puts the car (`BeamSubset` in `models/lidar.ts`, the chosen beams only) and is weighted by how well they fit; then they are resampled (systematic: the likely ones copied, the unlikely dropped) and roughened (Liu–West: each copy nudged so they aren't identical). One scan is sharp enough to leave a single particle standing, so the scan is taken in stages (tempering: a fraction of its likelihood at a time, resampling in between, each stage as large as keeps half the particles counting). Resampling picks particles by their pose, so it would whittle away the gyro bias and tyre size, which no single scan says anything about; their spread is put back after each stage, and they get a small random walk. About 10 cm rms on a normal lap, NEES ~3–5: with 500 particles in six dimensions it is coarser than the Kalman filters, and about 15 times slower. But it assumes no shape for the uncertainty, so it copes best when the car slides on a low-grip road: 0.2 m rms against the UKF's 0.7–1.3 m and the EKF's 1.4–2.3 m (though it claims more certainty there than it has). |

In the browser, the Estimation folder chooses which filters run (the EKF and
UKF by default; the particle filter costs more) and what is drawn for each, in its colour on the ground: a dot at
its estimated position, and an ellipse of light shone onto the ground out to
3σ of its uncertainty (where it is 99% sure the car is). The EKF's errors are millimetres, smaller
than a tyre, so "magnify errors ×100" (on by default) draws the dot 100 times
further from the true car than it is and the ellipse 100 times larger: if the
true car sits inside the ellipse, the filter is honest at any zoom. Magnified, the
small jump at every lidar scan becomes a blur, so "display smoothing" averages
what is drawn over about half a second. It averages the error and covariance
in the true car's frame, so the drawing stays on the car at any speed; the
plots always show the raw estimates. For the UKF, "show UKF sigma points"
draws its 13 sigma points as small dots, magnified and averaged the same way.
For the particle filter, "show particles" draws its 500 particles as tiny dots
around its dot, magnified but not averaged: particles have no lasting identity
(resampling copies some and drops others), so the cloud is drawn as it is.
The "estimation" plots show each filter's errors inside a shaded band of ±3σ of
its own uncertainty (an honest filter keeps its line inside its band), and its
bias and slide estimates against the truth. For each filter that uses the lidar, "show beams
the EKF (UKF, particle filter) used" draws the ~36 beams of the last scan from where the filter thought the
lidar was, out to what the lidar read, coloured by how surprised it was
(green as expected, yellow 2σ, orange 3σ, red rejected), with a tick across
each where it expected the wall (the gap is the innovation, magnified too).
The "EKF lidar", "UKF lidar" and "particle filter lidar" plots show how surprised each scan left it, in its own σ
(about 1 if it is honest), and how many beams it used and rejected; for the
particle filter also how many particles count after each scan (the effective
number), how many different ones survive resampling, and in how many stages it
took the scan. `npm run laps` prints each filter's errors per lap.

## How the code is organised

The split that matters: **`src/sim` never imports three.js**. It's the
simulation's own model of the world, so it can run without graphics and faster
than real time. **`src/render`** turns that model into meshes and draws them.

| File | What it does |
|---|---|
| `src/sim/trackData.ts` | Types for the track JSON (see `track-builder/README.md`) |
| `src/sim/track.ts` | `Track`: the centreline as a smooth curve, `at(s)` for any distance along the lap |
| `src/sim/trackIndex.ts` | `TrackIndex`: nearest point on the track to any (x, y), as distance along the lap and lateral offset |
| `src/sim/terrain.ts` | `Terrain`: the natural ground height, smoothly interpolated from the 40 m lidar grid |
| `src/sim/ground.ts` | `Ground`: ground height near the track; flush with the road edge, blending into the terrain |
| `src/sim/barriers.ts` | Barrier walls 4 m beyond each road edge, as plain polylines |
| `src/sim/layout.ts` | Run-off, barrier and platform dimensions |
| `src/sim/path.ts` | `ClosedPath`: a smooth closed curve (used for both the centreline and the racing line) |
| `src/sim/world.ts` | `createWorld(json)`: builds all of the above |
| `src/sim/vehicle/` | Car parameters, tyre model, road surface under the car, dynamics, wall collisions |
| `src/sim/control/` | Speed profile and path-following controller |
| `src/sim/sensors/` | IMU, wheel speed and lidar models, and `SensorSuite`, which samples them |
| `src/sim/random.ts` | Seeded random numbers for sensor noise |
| `src/sim/simulation.ts` | Steps car, controller and sensors, times laps, keeps per-lap stats |
| `src/estimation/` | The filters and what they share: measurement types, `Estimator`, motion model, metrics; `kinds.ts`: every filter there is |
| `src/estimation/harness.ts`, `filterRunner.ts` | The truth's side of the experiment, and one filter with the bookkeeping round it |
| `src/estimation/filterBank.ts` | All the filters in one thread, for the tests and the lap runner |
| `src/estimation/workerBank.ts`, `filterWorker.ts` | Each filter in a web worker of its own, for the browser |
| `src/estimation/snapshot.ts` | The plain-data snapshots and events the screen is shown of the filters |
| `scripts/run-laps.ts` | `npm run laps`: the simulation without graphics, with each filter's errors per lap |
| `src/render/frame.ts` | Converts simulation coordinates to three.js coordinates |
| `src/render/roadMesh.ts`, `barrierMesh.ts`, `platformMesh.ts`, `markingsMesh.ts` | Mesh builders (markings: kerbs, edge lines, start line) |
| `src/render/bakedLighting.ts`, `bakedLightingLayout.ts` | Baked shadows and occlusion: where they are stored, and the shader that reads them |
| `scripts/bake-lighting.ts`, `scripts/bake/` | `npm run bake`: traces the static scene's lighting on every core, against a small BVH |
| `src/render/sky.ts`, `grading.ts` | Sky dome and its reflections on the car; the final colour grade |
| `src/render/trackScene.ts` | Puts the meshes together with their materials |
| `src/render/lighting.ts`, `view.ts` | Sun and sky light, the car's shadow, camera, controls, antialiasing, bloom |
| `src/render/carMesh.ts`, `racingLineMesh.ts` | The car (steering, rolling wheels) and the racing line on the road |
| `src/render/cameraRig.ts` | Chase, orbit and free camera |
| `src/render/estimatesView.ts` | Each filter's estimate: a dot, its 3σ ellipse, sigma points or particles |
| `src/render/groundLights.ts` | Light shone onto the ground: the filters' ellipses and dots, and a light map for their sigma points and particles |
| `src/render/beamMatchView.ts` | The beams a filter used from the last scan, coloured by surprise |
| `src/ui/` | Control panel (lil-gui), HUD, live plots (sensors, estimation), the 2D lidar scan plot |
| `src/main.ts` | Loads the track, runs the simulation in real time and draws it |

## Coordinates

The simulation uses the track data's frame: **x = east, y = north, z = height
above sea level**, in metres (z-up). three.js is y-up, so `SceneFrame` maps a
simulation point `(x, y, z)` to `(x, z − zRef, −y)`, where `zRef` is the lowest
point of the track. Simulation code never sees three.js coordinates.

## Track data

`public/tracks/spa.json` is generated by `track-builder/` (Python) from
OpenStreetMap and Wallonia lidar data. See `track-builder/README.md`.
