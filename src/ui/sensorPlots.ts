import type { Simulation } from "../sim/simulation";
import { StripChart } from "./stripChart";

const DEG = 180 / Math.PI;
const TRUTH = "#2b2f33";
const MEASURED = "#e4572e";
const TARGET = "#8fa6bd";

/**
 * Live plots (top left) of what the sensors report against the truth, over
 * the last 10 s of simulated time:
 * - speed: true forward speed, the average of the four wheel speed sensors, and
 *   the controller's target;
 * - sideways acceleration: true, and as the accelerometer measures it;
 * - yaw rate: true, and as the gyroscope measures it;
 * - the yaw gyroscope's error (measured minus true) and its current bias: the
 *   bias is far too small to see on the yaw rate plot, but it is what a filter
 *   has to estimate, since integrated over a lap it adds up to a large heading
 *   error;
 * - distance from the racing line.
 */
export class SensorPlots {
  readonly element: HTMLElement;
  private readonly charts: StripChart[];
  private readonly sim: Simulation;

  constructor(container: HTMLElement, sim: Simulation) {
    this.sim = sim;
    const speed = new StripChart("speed km/h", [
      { name: "target", color: TARGET, width: 1.5 },
      { name: "wheel sensors", color: MEASURED },
      { name: "true", color: TRUTH, width: 1.5 },
    ]);
    const lateral = new StripChart("sideways accel m/s²", [
      { name: "accelerometer", color: MEASURED },
      { name: "true", color: TRUTH, width: 1.5 },
    ]);
    const yaw = new StripChart("yaw rate °/s", [
      { name: "gyroscope", color: MEASURED },
      { name: "true", color: TRUTH, width: 1.5 },
    ]);
    const gyroError = new StripChart("yaw gyro error °/s", [
      { name: "measured − true", color: MEASURED },
      { name: "bias", color: TRUTH, width: 1.5 },
    ]);
    const error = new StripChart("off racing line m", [{ name: "true", color: TRUTH, width: 1.5 }]);
    this.charts = [speed, lateral, yaw, gyroError, error];

    this.element = document.createElement("div");
    this.element.className = "plots";
    for (const c of this.charts) this.element.appendChild(c.element);
    container.appendChild(this.element);

    sim.sensors.subscribe((e) => {
      if (e.kind === "imu") {
        const r = e.reading;
        lateral.push(0, r.t, r.accel[1]);
        lateral.push(1, r.t, r.truth.accel[1]);
        yaw.push(0, r.t, r.gyro[2] * DEG);
        yaw.push(1, r.t, r.truth.gyro[2] * DEG);
        gyroError.push(0, r.t, (r.gyro[2] - r.truth.gyro[2]) * DEG);
        gyroError.push(1, r.t, this.sim.sensors.imu.biases.gyro[2] * DEG);
      } else if (e.kind === "wheelSpeeds") {
        const r = e.reading, d = this.sim.diagnostics;
        const mean = (r.speeds[0] + r.speeds[1] + r.speeds[2] + r.speeds[3]) / 4;
        if (d) speed.push(0, r.t, d.targetSpeed * 3.6);
        speed.push(1, r.t, mean * 3.6);
        speed.push(2, r.t, this.sim.car.vx * 3.6);
        if (d) error.push(0, r.t, d.lateralError);
      }
    });
  }

  get visible(): boolean {
    return this.element.style.display !== "none";
  }
  set visible(v: boolean) {
    this.element.style.display = v ? "" : "none";
  }

  clear(): void {
    for (const c of this.charts) c.clear();
  }

  draw(): void {
    if (!this.visible) return;
    for (const c of this.charts) c.draw(this.sim.time);
  }
}
