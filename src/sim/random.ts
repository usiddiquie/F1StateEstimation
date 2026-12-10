/**
 * Seeded random numbers, so a run with the same seed gets the same sensor noise
 * and can be repeated exactly (Math.random can't be seeded).
 *
 * mulberry32: a small, fast generator with good enough statistics for noise.
 */
export class Random {
  private state: number;

  constructor(seed: number) {
    this.state = seed >>> 0;
  }

  /** Uniform in [0, 1). */
  uniform(): number {
    let t = (this.state = (this.state + 0x6d2b79f5) >>> 0);
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  }

  /** Normally distributed with mean 0 and standard deviation `sigma` (Box–Muller). */
  gaussian(sigma = 1): number {
    const u = 1 - this.uniform(); // in (0, 1], so the log is finite
    return sigma * Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * this.uniform());
  }
}
