import { DeadReckoning } from "./deadReckoning";
import { Ekf } from "./ekf";
import type { Estimator, FilterContext } from "./estimator";
import { ParticleFilter } from "./particleFilter";
import { Ukf } from "./ukf";

/** A kind of filter that can be run. */
export interface EstimatorKind {
  id: string;
  name: string;
  /** for its marker, ellipse and plot lines */
  color: string;
  /** whether it uses the lidar (and so reports its matching: see LidarMatching) */
  lidar?: boolean;
  create(ctx: FilterContext): Estimator;
}

/** Every filter there is, in the order they appear in the panel. */
export const ESTIMATOR_KINDS: EstimatorKind[] = [
  { id: "deadReckoning", name: "dead reckoning", color: "#7b5ea7", create: (ctx) => new DeadReckoning(ctx) },
  { id: "ekf", name: "EKF", color: "#2a9d8f", lidar: true, create: (ctx) => new Ekf(ctx) },
  { id: "ukf", name: "UKF", color: "#c2549d", lidar: true, create: (ctx) => new Ukf(ctx) },
  { id: "pf", name: "particle filter", color: "#3d7fd9", lidar: true, create: (ctx) => new ParticleFilter(ctx) },
];

/** The kind of filter called `id`. */
export function estimatorKind(id: string): EstimatorKind {
  const kind = ESTIMATOR_KINDS.find((k) => k.id === id);
  if (!kind) throw new Error(`no filter called ${id}`);
  return kind;
}
