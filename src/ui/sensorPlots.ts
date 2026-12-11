import type { Simulation } from "../sim/simulation";
import type { PlotPanel } from "./plotPanel";
import { StripChart } from "./stripChart";

const DEG = 180 / Math.PI;
const TRUTH = "#2b2f33";
const MEASURED = "#e4572e";
const TARGET = "#8fa6bd";

/**
 * Adds the sensor plots to the panel, as two groups.
 *
 * IMU: all six values it measures, each as the sensor reports it (orange) and the
 * truth (black). Axes are fixed to the car: x forward, y left, z up.
 * - accelerometer x, y, z: speeding up or braking, cornering, and the road
 *   holding the car up (about +9.81 m/s² on the flat);
 * - gyroscope about x, y, z: roll rate (tipping side to side), pitch rate (nose
 *   tipping up or down) and yaw rate (turning left or right). The car model has
 *   no body roll, so roll and pitch rates only come from the road's tilt
 *   changing under the car, and are small.
 * The gap between orange and black is bias plus noise. Biases are small next to
 * these ranges (the panel lists their values), but they add up when a filter
 * integrates the readings over time.
 *
 * driving: speed (the four wheel speed sensors averaged, the truth, and the
 * controller's target) and distance from the racing line.
 */
export function addSensorPlots(panel: PlotPanel, sim: Simulation): void {
  const pair = (title: string) =>
    new StripChart(title, [
      { name: "sensor", color: MEASURED },
      { name: "true", color: TRUTH, width: 1.5 },
    ]);
  const accel = [pair("accel x, forward m/s²"), pair("accel y, sideways m/s²"), pair("accel z, up m/s²")];
  const gyro = [pair("roll rate (about x) °/s"), pair("pitch rate (about y) °/s"), pair("yaw rate (about z) °/s")];
  const speed = new StripChart("speed km/h", [
    { name: "target", color: TARGET, width: 1.5 },
    { name: "wheel sensors", color: MEASURED },
    { name: "true", color: TRUTH, width: 1.5 },
  ]);
  const offLine = new StripChart("off racing line m", [{ name: "true", color: TRUTH, width: 1.5 }]);
  panel.addGroup("IMU", [...accel, ...gyro]);
  panel.addGroup("driving", [speed, offLine]);

  sim.sensors.subscribe((e) => {
    if (e.kind === "imu") {
      const r = e.reading;
      for (let i = 0; i < 3; i++) {
        accel[i].push(0, r.t, r.accel[i]);
        accel[i].push(1, r.t, r.truth.accel[i]);
        gyro[i].push(0, r.t, r.gyro[i] * DEG);
        gyro[i].push(1, r.t, r.truth.gyro[i] * DEG);
      }
    } else if (e.kind === "wheelSpeeds") {
      const r = e.reading, d = sim.diagnostics;
      const mean = (r.speeds[0] + r.speeds[1] + r.speeds[2] + r.speeds[3]) / 4;
      if (d) speed.push(0, r.t, d.targetSpeed * 3.6);
      speed.push(1, r.t, mean * 3.6);
      speed.push(2, r.t, sim.car.vx * 3.6);
      if (d) offLine.push(0, r.t, d.lateralError);
    }
  });
}
