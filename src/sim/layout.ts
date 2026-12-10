/**
 * Dimensions of everything built around the road. The road itself comes from the
 * track JSON; these numbers are our own choices, since the data has no run-off
 * or barrier information. All in metres.
 */
export const LAYOUT = {
  /** gap between the road edge and the face of the barrier */
  barrierGap: 4,
  /** barrier wall thickness */
  barrierThickness: 0.5,
  /** barrier height above the ground */
  barrierHeight: 1.0,
  /** how far the barrier footing reaches below the ground surface, so no gap shows */
  barrierFooting: 0.3,
  /**
   * The platform mesh sits this far below the road and run-off strip, where they
   * cover it, so the surfaces never flicker (see Ground.meshHeight). The ground
   * surface itself, which the car drives on, is flush with the road edge.
   */
  groundSink: 0.1,
  /** flat ground beyond the barrier before it starts blending into the natural terrain */
  flatMargin: 8,
  /** distance over which the ground blends from road level to natural terrain */
  blendWidth: 60,
  /** the platform extends this far beyond the track's bounding box */
  platformMargin: 150,
  /** depth of the platform below its lowest ground point */
  platformDepth: 25,
} as const;
