import type { TyreParams } from "./params";

/**
 * Lateral force of one axle's tyres, as a fraction of the most they can grip.
 *
 * Pacejka's "magic formula": rises almost linearly for small slip angles, peaks
 * (at about 6° with the default constants), then falls off slightly as the tyre
 * slides. Multiply by grip coefficient × normal load to get newtons.
 *
 * @param slipAngle angle between where the tyre points and where it is moving
 *   [rad]; positive slip gives positive (leftward) force
 */
export function lateralForceFactor(slipAngle: number, tyre: TyreParams): number {
  const { B, C, E } = tyre;
  const Ba = B * slipAngle;
  return Math.sin(C * Math.atan(Ba - E * (Ba - Math.atan(Ba))));
}

/**
 * Combine the driving/braking force and the lateral force an axle wants, within
 * its friction ellipse (here a circle): together they can't exceed grip × load.
 *
 * Longitudinal force gets priority and is clipped to the limit (as if the car had
 * perfect traction control and ABS); the lateral force gets what is left. So
 * braking hard in a corner costs cornering grip, which is what makes a car run
 * wide when it arrives too fast.
 */
export function combineForces(
  longitudinal: number,
  lateral: number,
  limit: number,
): { fx: number; fy: number } {
  if (limit <= 0) return { fx: 0, fy: 0 };
  const fx = Math.max(-limit * 0.98, Math.min(limit * 0.98, longitudinal));
  const lateralLimit = Math.sqrt(limit * limit - fx * fx);
  const fy = Math.max(-lateralLimit, Math.min(lateralLimit, lateral));
  return { fx, fy };
}
