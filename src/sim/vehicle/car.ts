import { wrapAngle } from "../angles";
import { AIR_DENSITY, GRAVITY, wheelbase, type VehicleParams } from "./params";
import type { Surface } from "./surface";
import { combineForces, lateralForceFactor } from "./tyre";

/**
 * The car's state. Position and heading are in the world frame (x east, y north);
 * velocities are in the car's own frame (x forward, y left).
 */
export interface CarState {
  /** position of the centre of mass [m] */
  x: number;
  y: number;
  /** heading of the car's nose, anticlockwise from east [rad] */
  yaw: number;
  /** forward and leftward velocity in the car frame [m/s] */
  vx: number;
  vy: number;
  /** yaw rate, positive = turning left [rad/s] */
  yawRate: number;
  /** actual front wheel angle, positive = steering left [rad] */
  steer: number;

  // ---- worked out each step from the above, for drawing, sensors and the next step
  /**
   * Acceleration from everything except gravity (tyres, air), in the car frame:
   * forward, leftward, and up out of the road surface [m/s²]. This is what an
   * accelerometer fixed to the car measures ("specific force"); az is about
   * +9.81 on a flat road, more in a dip, less over a crest.
   */
  ax: number;
  ay: number;
  az: number;
  /** height of the road under the centre of mass, and the car's tilt from it [m, rad] */
  z: number;
  /** nose-up pitch and left-side-up roll [rad] */
  pitch: number;
  roll: number;
  /** normal load on each axle [N] */
  loadFront: number;
  loadRear: number;
  /** slip angle of each axle [rad] */
  slipFront: number;
  slipRear: number;
  /** grip coefficient under each axle */
  gripFront: number;
  gripRear: number;
  /** surface lookup hints for the front axle, rear axle and centre (see Surface) */
  hints: [number, number, number];
}

/** What the controller asks of the car. */
export interface CarInputs {
  /** requested front wheel angle [rad]; the actuator follows with a lag */
  steer: number;
  /** requested longitudinal force: positive drives, negative brakes [N] */
  force: number;
}

/** A car at rest at (x, y), facing `yaw`, moving forward at `speed`. */
export function initialCarState(x: number, y: number, yaw: number, speed = 0, hint = 0): CarState {
  return {
    x, y, yaw, vx: speed, vy: 0, yawRate: 0, steer: 0,
    ax: 0, ay: 0, az: 0, z: 0, pitch: 0, roll: 0,
    loadFront: 0, loadRear: 0, slipFront: 0, slipRear: 0, gripFront: 1, gripRear: 1,
    hints: [hint, hint, hint],
  };
}

// Below LOW_SPEED the tyre slip angles become meaningless (they divide by speed),
// so the car is blended towards simple geometric steering with no slip, fully so
// below STOP_SPEED.
const LOW_SPEED = 4.0;
const STOP_SPEED = 1.5;

/**
 * Advance the car by `dt` seconds. A single-track ("bicycle") model: each axle's
 * two tyres act as one, at the axle's centre.
 *
 * Forces on the car, in its own frame:
 * - tyres: lateral force from slip angle (magic formula), driving and braking
 *   force from the input, both limited together by grip × load on that axle
 *   (the rear axle serves cornering first, like traction and stability control;
 *   the front serves braking first, like ABS, so braking hard into a corner
 *   makes the car run wide);
 * - air drag, rolling resistance;
 * - gravity along the road surface: the slope slows it uphill, camber pushes it
 *   sideways.
 *
 * Loads on the axles change with downforce, braking and acceleration (weight
 * transfer), and with dips and crests in the road.
 *
 * The car moves in the plane of the road; its height, pitch and roll are set from
 * the road surface under it rather than simulated.
 *
 * Integrated with semi-implicit Euler (velocities first, then positions with the
 * new velocities), which is stable for this model at 1 ms steps.
 */
export function stepCar(
  car: CarState,
  input: CarInputs,
  p: VehicleParams,
  surface: Surface,
  dt: number,
): void {
  const L = wheelbase(p);
  const m = p.mass;
  const cos = Math.cos(car.yaw), sin = Math.sin(car.yaw);

  // ---- steering actuator: first-order lag, rate limited
  const target = Math.max(-p.maxSteer, Math.min(p.maxSteer, input.steer));
  const rate = Math.max(-p.maxSteerRate, Math.min(p.maxSteerRate, (target - car.steer) / p.steerLag));
  car.steer += rate * dt;
  const delta = car.steer;

  // ---- the surface under the front axle, rear axle and centre of mass
  const front = surface.contact(car.x + p.cgToFront * cos, car.y + p.cgToFront * sin, car.yaw, car.hints[0]);
  const rear = surface.contact(car.x - p.cgToRear * cos, car.y - p.cgToRear * sin, car.yaw, car.hints[1]);
  const centre = surface.contact(car.x, car.y, car.yaw, car.hints[2]);
  car.hints = [front.hint, rear.hint, centre.hint];

  // slope of the road along the car (nose up positive) and across it (left up positive)
  const slopeAlong = centre.gradX * cos + centre.gradY * sin;
  const slopeAcross = -centre.gradX * sin + centre.gradY * cos;
  car.z = centre.z;
  car.pitch = Math.atan(slopeAlong);
  car.roll = Math.atan(slopeAcross);

  // ---- normal loads
  const speed = Math.hypot(car.vx, car.vy);
  const downforce = 0.5 * AIR_DENSITY * p.downforceArea * car.vx * car.vx;
  // gravity's component into the road, plus the push of a dip (or lift of a crest)
  const tilt = 1 / Math.sqrt(1 + slopeAlong * slopeAlong + slopeAcross * slopeAcross);
  const pressed = Math.max(0, m * (GRAVITY * tilt + speed * speed * centre.verticalCurvature));
  // the road pushes up with `pressed` plus the downforce, the air pushes down with
  // the downforce: what's left is the push the car feels out of the road
  car.az = pressed / m;
  // weight shifts to the rear under acceleration and to the front under braking
  const transfer = (m * car.ax * p.cgHeight) / L;
  const loadFront = Math.max(0, (pressed * p.cgToRear) / L - transfer + downforce * p.downforceFront);
  const loadRear = Math.max(0, (pressed * p.cgToFront) / L + transfer + downforce * (1 - p.downforceFront));
  car.loadFront = loadFront;
  car.loadRear = loadRear;
  car.gripFront = front.grip * p.tyreFront.gripScale;
  car.gripRear = rear.grip * p.tyreRear.gripScale;

  // ---- tyre slip angles (speed floored so they stay finite near standstill)
  const vxSafe = Math.max(car.vx, 1.0);
  const slipFront = delta - Math.atan2(car.vy + p.cgToFront * car.yawRate, vxSafe);
  const slipRear = -Math.atan2(car.vy - p.cgToRear * car.yawRate, vxSafe);
  car.slipFront = slipFront;
  car.slipRear = slipRear;

  // ---- driving and braking force requested from each axle
  let driveRear = 0, brakeFront = 0, brakeRear = 0;
  if (input.force >= 0) {
    driveRear = Math.min(input.force, p.maxDriveForce, p.power / Math.max(car.vx, 1));
  } else if (car.vx > 0.05) {
    const brake = Math.min(-input.force, p.maxBrakeForce);
    brakeFront = -brake * p.brakeBiasFront;
    brakeRear = -brake * (1 - p.brakeBiasFront);
  }

  // ---- tyre forces within each axle's grip limit (wheel frame: x along the wheel)
  // most force each axle can produce: grip × load, less some grip per newton the
  // more the load exceeds the axle's static load (tyre load sensitivity)
  const staticFront = (m * GRAVITY * p.cgToRear) / L, staticRear = (m * GRAVITY * p.cgToFront) / L;
  const sensitivity = (load: number, nominal: number) =>
    Math.max(0.5, 1 - p.loadSensitivity * (load / nominal - 1));
  const limitFront = car.gripFront * loadFront * sensitivity(loadFront, staticFront);
  const limitRear = car.gripRear * loadRear * sensitivity(loadRear, staticRear);
  const tf = combineForces(brakeFront, limitFront * lateralForceFactor(slipFront, p.tyreFront), limitFront);
  // the rear keeps its cornering grip whether driving or braking (traction and
  // stability control), so the car runs wide rather than spinning when overdriven
  const tr = combineForces(
    driveRear + brakeRear,
    limitRear * lateralForceFactor(slipRear, p.tyreRear),
    limitRear,
    "lateral",
  );

  // ---- resistances and gravity along the road, in the car frame
  const drag = 0.5 * AIR_DENSITY * p.dragArea * car.vx * Math.abs(car.vx);
  const rolling = car.vx > 0.05 ? p.rollingResistance * (loadFront + loadRear) : 0;
  const gravityX = -m * GRAVITY * slopeAlong * tilt;
  const gravityY = -m * GRAVITY * slopeAcross * tilt;

  // ---- sum forces and moments (front wheel forces rotated by the steering angle)
  const cd = Math.cos(delta), sd = Math.sin(delta);
  const fx = tr.fx + tf.fx * cd - tf.fy * sd - drag - rolling;
  const fy = tr.fy + tf.fx * sd + tf.fy * cd;
  const mz = p.cgToFront * (tf.fx * sd + tf.fy * cd) - p.cgToRear * tr.fy;

  car.ax = fx / m;
  car.ay = fy / m;

  // ---- integrate velocities (car frame, which itself rotates at yawRate)
  car.vx += (car.ax + gravityX / m + car.vy * car.yawRate) * dt;
  car.vy += (car.ay + gravityY / m - car.vx * car.yawRate) * dt;
  car.yawRate += (mz / p.yawInertia) * dt;

  // brakes and resistance stop the car; they don't push it backwards, and once
  // stopped with the brakes on it stays put
  if (car.vx < 0.05 && input.force < 0) {
    car.vx = 0;
    car.vy = 0;
    car.yawRate = 0;
  } else if (car.vx < 0 && input.force <= 0) {
    car.vx = 0;
  }

  // at low speed, blend towards rolling without slip: the car turns at the rate
  // the steering geometry dictates and the rear axle doesn't slide sideways
  if (car.vx < LOW_SPEED) {
    const w = Math.max(0, Math.min(1, (car.vx - STOP_SPEED) / (LOW_SPEED - STOP_SPEED)));
    const yawRateRolling = (car.vx * Math.tan(delta)) / L;
    car.yawRate = w * car.yawRate + (1 - w) * yawRateRolling;
    car.vy = w * car.vy + (1 - w) * yawRateRolling * p.cgToRear;
  }

  // ---- integrate position and heading with the new velocities
  const c2 = Math.cos(car.yaw), s2 = Math.sin(car.yaw);
  car.x += (car.vx * c2 - car.vy * s2) * dt;
  car.y += (car.vx * s2 + car.vy * c2) * dt;
  car.yaw = wrapAngle(car.yaw + car.yawRate * dt);
}
