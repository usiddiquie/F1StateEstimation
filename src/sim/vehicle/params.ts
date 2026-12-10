/**
 * Physical description of the car. SI units: metres, kilograms, seconds, newtons,
 * watts, radians.
 *
 * The defaults describe a GT-style race car: about 1300 kg, 330 kW, rear-wheel
 * drive, with modest downforce. They don't model any particular real car.
 */
export interface VehicleParams {
  /** mass [kg] */
  mass: number;
  /** yaw moment of inertia about the vertical axis [kg m²] */
  yawInertia: number;
  /** distance from the centre of mass forward to the front axle [m] */
  cgToFront: number;
  /** distance from the centre of mass back to the rear axle [m] */
  cgToRear: number;
  /** height of the centre of mass above the road [m] */
  cgHeight: number;
  /** body length and width, for collisions and drawing [m] */
  length: number;
  width: number;
  /** distance between the left and right wheels' centres [m] */
  trackWidth: number;

  /** largest steering angle at the front wheels [rad] */
  maxSteer: number;
  /** fastest the front wheels can turn [rad/s] */
  maxSteerRate: number;
  /** time constant of the steering actuator [s] */
  steerLag: number;

  /** engine power at the wheels [W] */
  power: number;
  /** most drive force the drivetrain can deliver, at low speed [N] */
  maxDriveForce: number;
  /** most total braking force [N] */
  maxBrakeForce: number;
  /** share of braking force on the front axle (0..1) */
  brakeBiasFront: number;

  /** drag coefficient × frontal area [m²] */
  dragArea: number;
  /** lift coefficient × area, as downforce (positive pushes the car down) [m²] */
  downforceArea: number;
  /** share of downforce on the front axle (0..1) */
  downforceFront: number;
  /** rolling resistance coefficient (force / normal load) */
  rollingResistance: number;

  /**
   * Tyre load sensitivity: how much grip per newton falls as the load on a tyre
   * rises above its static load. 0 means grip is exactly proportional to load.
   */
  loadSensitivity: number;
  /** front and rear tyres; see tyre.ts */
  tyreFront: TyreParams;
  tyreRear: TyreParams;
}

/**
 * Tyre lateral force curve (Pacejka "magic formula" constants: B stiffness,
 * C shape, E curvature near the peak) and a grip multiplier relative to the road's
 * grip coefficient.
 */
export interface TyreParams {
  B: number;
  C: number;
  E: number;
  gripScale: number;
}

export const AIR_DENSITY = 1.2; // [kg/m³]
export const GRAVITY = 9.81; // [m/s²]

export const DEFAULT_CAR: VehicleParams = {
  mass: 1300,
  yawInertia: 1900,
  cgToFront: 1.15,
  cgToRear: 1.45,
  cgHeight: 0.45,
  length: 4.5,
  width: 1.95,
  trackWidth: 1.65,

  maxSteer: 0.45,
  maxSteerRate: 1.5,
  steerLag: 0.04,

  power: 330_000,
  maxDriveForce: 9000,
  maxBrakeForce: 22_000,
  brakeBiasFront: 0.62,

  dragArea: 0.9,
  downforceArea: 1.2,
  downforceFront: 0.45,
  rollingResistance: 0.012,

  // Real tyres grip less per newton as they are loaded harder. Without this, the
  // weight shifting forward under hard braking leaves the rear far too weak and
  // the car snaps into a spin at high speed.
  loadSensitivity: 0.2,

  // Peak lateral force at about 6° of slip, falling off gently beyond it. The rear
  // tyres are a little stiffer and grippier: with identical tyres a single-track
  // model steers neutrally and drive force on the rear tips it into oversteer.
  // This makes it understeer mildly, which is how race cars are usually set up.
  tyreFront: { B: 10, C: 1.9, E: 0.97, gripScale: 1.0 },
  tyreRear: { B: 12, C: 1.9, E: 0.97, gripScale: 1.08 },
};

export function wheelbase(p: VehicleParams): number {
  return p.cgToFront + p.cgToRear;
}
