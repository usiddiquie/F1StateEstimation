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
 * `priority` says which force gets served first when they don't both fit:
 * - "longitudinal": the driving/braking force is clipped to the limit and the
 *   lateral force gets what is left. Used for braking, as if the car had perfect
 *   ABS: braking hard in a corner costs cornering grip, so a car that arrives too
 *   fast runs wide.
 * - "lateral": cornering is served first and the driving force gets what is left,
 *   as traction control does by cutting power when the rear starts to slide.
 */
export function combineForces(
  longitudinal: number,
  lateral: number,
  limit: number,
  priority: "longitudinal" | "lateral" = "longitudinal",
): { fx: number; fy: number } {
  if (limit <= 0) return { fx: 0, fy: 0 };
  const cap = limit * 0.98;
  if (priority === "longitudinal") {
    const fx = Math.max(-cap, Math.min(cap, longitudinal));
    const lateralLimit = Math.sqrt(limit * limit - fx * fx);
    return { fx, fy: Math.max(-lateralLimit, Math.min(lateralLimit, lateral)) };
  }
  const fy = Math.max(-limit, Math.min(limit, lateral));
  const longLimit = Math.min(cap, Math.sqrt(limit * limit - fy * fy));
  return { fx: Math.max(-longLimit, Math.min(longLimit, longitudinal)), fy };
}
