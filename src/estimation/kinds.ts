import { DeadReckoning } from "./deadReckoning";
import { Ekf } from "./ekf";
import type { Estimator, FilterContext } from "./estimator";
import { ParticleFilter } from "./particleFilter";
import { Ukf } from "./ukf";

/** A kind of filter that can be run. */
export interface EstimatorKind {
  id: string;
  name: string;
  /** what it is, in a line, for the control panel */
  summary: string;
  /** for its marker, ellipse and plot lines */
  color: string;
  /** whether it uses the lidar (and so reports its matching: see LidarMatching) */
  lidar?: boolean;
  /**
   * whether its errors are drawn at true scale even when the others are
   * magnified: dead reckoning drifts by metres, plenty to see as it is
   */
  trueScale?: boolean;
  create(ctx: FilterContext): Estimator;
}

/** Every filter there is, in the order they appear in the panel. */
export const ESTIMATOR_KINDS: EstimatorKind[] = [
  {
    id: "deadReckoning", name: "dead reckoning",
    summary: "integrates the IMU and wheel speeds; nothing corrects it, so it drifts",
    color: "#7b5ea7", trueScale: true, create: (ctx) => new DeadReckoning(ctx),
  },
  {
    id: "ekf", name: "EKF",
    summary: "a Gaussian, through models linearised at the estimate; corrected by each lidar scan",
    color: "#2a9d8f", lidar: true, create: (ctx) => new Ekf(ctx),
  },
  {
    id: "ukf", name: "UKF",
    summary: "a Gaussian, carried by sigma points through the models as they are; corrected by each lidar scan",
    color: "#c2549d", lidar: true, create: (ctx) => new Ukf(ctx),
  },
  {
    id: "pf", name: "particle filter",
    summary: "a cloud of guesses, weighted by how well each explains a lidar scan, then resampled",
    color: "#3d7fd9", lidar: true, create: (ctx) => new ParticleFilter(ctx),
  },
];

/** The kind of filter called `id`. */
export function estimatorKind(id: string): EstimatorKind {
  const kind = ESTIMATOR_KINDS.find((k) => k.id === id);
  if (!kind) throw new Error(`no filter called ${id}`);
  return kind;
}
