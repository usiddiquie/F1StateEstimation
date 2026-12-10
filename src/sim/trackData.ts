/**
 * Shape of public/tracks/<id>.json, as written by track-builder/build_track.py.
 *
 * Frame: x = east, y = north, z = height above sea level, all in metres.
 * Angles in radians. See track-builder/README.md for how the data is produced.
 */

export interface CenterlineJSON {
  x: number[];
  y: number[];
  z: number[];
  /** direction of travel, anticlockwise from east */
  heading: number[];
  /** curvature 1/R, positive = turning left */
  kappa: number[];
  /** camber, positive = left edge higher */
  bank: number[];
  /** dz/ds, positive = uphill */
  grade: number[];
  widthLeft: number[];
  widthRight: number[];
}

export interface RacingLineJSON {
  ds: number;
  length: number;
  x: number[];
  y: number[];
  z: number[];
  heading: number[];
  kappa: number[];
}

export interface CornerJSON {
  name: string;
  /** distance along the centreline from the start line [m] */
  s: number;
}

export interface TerrainJSON {
  /** position of the south-west grid point */
  x0: number;
  y0: number;
  step: number;
  nx: number;
  ny: number;
  /** heights, row by row starting from the south: z[j * nx + i] */
  z: number[];
}

export interface TrackJSON {
  id: string;
  name: string;
  source: { layout: string; elevation: string };
  origin: { lat: number; lon: number };
  /** lap length along the centreline [m] */
  length: number;
  /** centreline sample spacing [m] */
  ds: number;
  centerline: CenterlineJSON;
  racingLine: RacingLineJSON;
  corners: CornerJSON[];
  terrain: TerrainJSON;
}
