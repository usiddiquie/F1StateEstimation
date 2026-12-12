/** What the bake script and its workers send each other. */

export interface BakeSettings {
  /** unit vector towards the sun, three.js axes */
  sun: [number, number, number];
  /** shadow rays per sample: a grid this many on a side, over the sample's footprint */
  sunGrid: number;
  /** angular radius of the sun's disc as baked, which softens shadow edges [rad] */
  sunSpread: number;
  /** sky rays per sample: rings × sectors, one in each */
  skyRings: number;
  skySectors: number;
  /** how far away something still blocks the sky [m] */
  skyRange: number;
  /** rays start this far off the surface, along its normal [m] */
  bias: number;
}

export interface Job {
  id: number;
  /** sample number of the first sample: seeds its random numbers */
  firstId: number;
  /** per sample: position, unit normal, footprint (how wide an area it stands for) [m] */
  samples: Float32Array;
}
