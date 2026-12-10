/** Wrap an angle to (-π, π]. */
export function wrapAngle(a: number): number {
  const t = (a + Math.PI) % (2 * Math.PI);
  return (t <= 0 ? t + 2 * Math.PI : t) - Math.PI;
}

/** Shortest signed difference b - a, in (-π, π]. */
export function angleDiff(a: number, b: number): number {
  return wrapAngle(b - a);
}
