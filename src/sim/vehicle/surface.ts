import { LAYOUT } from "../layout";
import { roadHeightAt, type Track } from "../track";

/** What the car needs to know about the ground under one point. */
export interface Contact {
  /** surface height [m] */
  z: number;
  /** surface slope dz/dx and dz/dy in the world frame (x east, y north) */
  gradX: number;
  gradY: number;
  /**
   * how the slope changes along the direction of travel, d(grade)/ds [1/m]:
   * positive in a dip (the car is pressed down), negative over a crest (it goes light)
   */
  verticalCurvature: number;
  /** grip coefficient of the surface here */
  grip: number;
  /** true if this point is on the tarmac */
  onRoad: boolean;
}

/** The ground the car drives on. */
export interface Surface {
  /**
   * Contact at (x, y) for a car heading `heading`. `hint` is a value the surface
   * can use to speed up the next query (for the track: distance along the lap);
   * pass back what the previous call returned in `hint`.
   */
  contact(x: number, y: number, heading: number, hint: number): Contact & { hint: number };
}

/** A flat test pad with uniform grip. */
export class FlatSurface implements Surface {
  grip: number;

  constructor(grip = 1.0) {
    this.grip = grip;
  }

  contact(_x: number, _y: number, _heading: number, hint: number) {
    return { z: 0, gradX: 0, gradY: 0, verticalCurvature: 0, grip: this.grip, onRoad: true, hint };
  }
}

/**
 * The race track: tarmac between the road edges, grass beyond them.
 *
 * Grip is set from outside (`roadGrip`), so conditions can change during a run;
 * the grass always has `grassFactor` of the road's grip.
 */
export class TrackSurface implements Surface {
  roadGrip = 1.0;
  grassFactor = 0.55;
  private readonly track: Track;

  constructor(track: Track) {
    this.track = track;
  }

  contact(x: number, y: number, heading: number, hint: number) {
    const pr = this.track.projectFrom(x, y, hint);
    const p = this.track.at(pr.s);
    const onRoad = pr.lateral <= p.widthLeft && pr.lateral >= -p.widthRight;
    const tx = Math.cos(p.heading), ty = Math.sin(p.heading);
    // across the road the surface rises to the left by tan(bank); beyond the edges
    // the ground is level with the edge (see Ground), so only the grade remains
    const across = onRoad ? Math.tan(p.bank) : 0;
    const gradX = p.grade * tx - across * ty;
    const gradY = p.grade * ty + across * tx;
    const edge = Math.max(-p.widthRight, Math.min(p.widthLeft, pr.lateral));
    const z = roadHeightAt(p, edge) - (onRoad ? 0 : LAYOUT.groundSink);
    // grade change per metre along the track, seen along the car's own direction
    const h = 1.0;
    const dGrade = (this.track.at(pr.s + h).grade - this.track.at(pr.s - h).grade) / (2 * h);
    const along = Math.cos(heading - p.heading);
    return {
      z, gradX, gradY,
      verticalCurvature: dGrade * along * along,
      grip: this.roadGrip * (onRoad ? 1 : this.grassFactor),
      onRoad,
      hint: pr.s,
    };
  }
}
