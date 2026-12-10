import type { WallTag } from "../barriers";
import { LAYOUT } from "../layout";
import type { SegmentIndex } from "../segmentIndex";
import type { CarState } from "./car";
import type { VehicleParams } from "./params";

const RESTITUTION = 0.2; // share of the impact speed returned as bounce
const WALL_FRICTION = 0.5; // sliding friction against the wall

/**
 * Keep the car out of the walls.
 *
 * The car's outline is checked at its four corners and the middle of each side.
 * Any point that has gone into a wall is pushed back out along the wall normal,
 * and an impulse at that point stops it moving further in (with a little bounce)
 * and resists sliding along the wall. Because the impulse acts at the point of
 * contact, a glancing hit also spins the car.
 *
 * Returns the number of points in contact this step.
 */
export function resolveWallContacts(car: CarState, p: VehicleParams, walls: SegmentIndex<WallTag>): number {
  const front = p.cgToFront + (p.length - p.cgToFront - p.cgToRear) / 2;
  const back = -(p.cgToRear + (p.length - p.cgToFront - p.cgToRear) / 2);
  const half = p.width / 2;
  // outline points in the car frame (x forward, y left)
  const points: [number, number][] = [
    [front, half], [front, -half], [back, half], [back, -half],
    [front, 0], [back, 0], [(front + back) / 2, half], [(front + back) / 2, -half],
  ];
  const faceOffset = LAYOUT.barrierThickness / 2;
  let contacts = 0;

  for (const [bx, by] of points) {
    const cos = Math.cos(car.yaw), sin = Math.sin(car.yaw);
    // the point and its offset from the centre of mass, in the world frame
    const rx = bx * cos - by * sin, ry = bx * sin + by * cos;
    const px = car.x + rx, py = car.y + ry;
    const hit = walls.nearest(px, py, faceOffset + 1.0);
    if (!hit) continue;
    const { nx, ny } = hit.segment.tag;
    const sg = hit.segment;
    // how far the point is from the wall's centre line, measured towards the road
    const ux = px - (sg.ax + hit.u * (sg.bx - sg.ax)), uy = py - (sg.ay + hit.u * (sg.by - sg.ay));
    const towardsRoad = ux * nx + uy * ny;
    const depth = faceOffset - towardsRoad;
    if (depth <= 0) continue;
    contacts++;

    // push out of the wall
    car.x += nx * depth;
    car.y += ny * depth;

    // velocity of the contact point in the world frame
    const vwx = car.vx * cos - car.vy * sin, vwy = car.vx * sin + car.vy * cos;
    const cvx = vwx - car.yawRate * ry, cvy = vwy + car.yawRate * rx;
    const vn = cvx * nx + cvy * ny;
    if (vn >= 0) continue; // already moving away from the wall

    // impulse along the normal that removes the inward speed (plus bounce)
    const rCrossN = rx * ny - ry * nx;
    const jn = (-(1 + RESTITUTION) * vn) / (1 / p.mass + (rCrossN * rCrossN) / p.yawInertia);
    // friction impulse along the wall, at most WALL_FRICTION × the normal impulse
    const tx = -ny, ty = nx;
    const vt = cvx * tx + cvy * ty;
    const rCrossT = rx * ty - ry * tx;
    const jtStop = -vt / (1 / p.mass + (rCrossT * rCrossT) / p.yawInertia);
    const jt = Math.max(-WALL_FRICTION * jn, Math.min(WALL_FRICTION * jn, jtStop));

    const jx = jn * nx + jt * tx, jy = jn * ny + jt * ty;
    const nvx = vwx + jx / p.mass, nvy = vwy + jy / p.mass;
    car.yawRate += (rx * jy - ry * jx) / p.yawInertia;
    // back to the car frame
    car.vx = nvx * cos + nvy * sin;
    car.vy = -nvx * sin + nvy * cos;
  }
  return contacts;
}
