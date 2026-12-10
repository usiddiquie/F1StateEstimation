import type GUI from "lil-gui";
import type { LidarView } from "../render/lidarView";
import { DEFAULT_IMU_NOISE } from "../sim/sensors/imu";
import { DEFAULT_LIDAR_NOISE } from "../sim/sensors/lidar";
import type { SensorSuite } from "../sim/sensors/sensorSuite";
import { DEFAULT_WHEEL_SPEED_NOISE } from "../sim/sensors/wheelSpeeds";

const DEG = 180 / Math.PI;

/**
 * The "Sensors" folder of the control panel: what to draw, and how noisy each
 * sensor is. Noise changes take effect on the next reading. Bias and scale-error
 * sizes only apply when new ones are drawn ("new biases"), as when a real car is
 * switched off and on. "reset" puts every noise setting back to its default and
 * draws new biases of the default size.
 */
export function addSensorControls(gui: GUI, sensors: SensorSuite, lidarView: LidarView, plots: { visible: boolean }): GUI {
  const folder = gui.addFolder("Sensors");
  folder.add(lidarView, "showHits").name("show lidar hits");
  folder.add(lidarView, "showBeams").name("show lidar beams");
  folder.add(plots, "visible").name("show plots");

  const imu = sensors.imu.noise, wheels = sensors.wheelSpeeds.noise, lidar = sensors.lidar.noise;
  // the panel works in friendlier units (°/s, %), shown to the sliders' steps;
  // the sensors in SI units
  const r2 = (v: number) => Math.round(v * 100) / 100;
  const fromSensors = () => ({
    accelNoise: r2(imu.accelNoise),
    accelBias: r2(imu.accelBias),
    gyroNoise: r2(imu.gyroNoise * DEG),
    gyroBias: r2(imu.gyroBias * DEG),
    wheelNoise: r2(wheels.noise),
    wheelScale: r2(wheels.scaleError * 100),
    lidarNoise: r2(lidar.rangeNoise),
    dropout: r2(lidar.dropout * 100),
  });
  const ui = fromSensors();
  const redraw = () => {
    sensors.imu.drawBiases();
    sensors.wheelSpeeds.drawScaleErrors();
  };
  const noise = folder.addFolder("Noise");
  noise.add(ui, "accelNoise", 0, 0.5, 0.01).name("accel noise m/s²").onChange((v: number) => (imu.accelNoise = v));
  noise.add(ui, "accelBias", 0, 0.5, 0.01).name("accel bias m/s²").onChange((v: number) => (imu.accelBias = v));
  noise.add(ui, "gyroNoise", 0, 1, 0.01).name("gyro noise °/s").onChange((v: number) => (imu.gyroNoise = v / DEG));
  noise.add(ui, "gyroBias", 0, 2, 0.01).name("gyro bias °/s").onChange((v: number) => (imu.gyroBias = v / DEG));
  noise.add(ui, "wheelNoise", 0, 0.5, 0.01).name("wheel speed noise m/s").onChange((v: number) => (wheels.noise = v));
  noise.add(ui, "wheelScale", 0, 3, 0.1).name("tyre radius error %").onChange((v: number) => (wheels.scaleError = v / 100));
  noise.add(ui, "lidarNoise", 0, 0.5, 0.01).name("lidar range noise m").onChange((v: number) => (lidar.rangeNoise = v));
  noise.add(ui, "dropout", 0, 50, 1).name("lidar dropout %").onChange((v: number) => (lidar.dropout = v / 100));
  noise.add({ redraw }, "redraw").name("new biases");
  noise.add({
    reset: () => {
      Object.assign(imu, DEFAULT_IMU_NOISE);
      Object.assign(wheels, DEFAULT_WHEEL_SPEED_NOISE);
      Object.assign(lidar, DEFAULT_LIDAR_NOISE);
      Object.assign(ui, fromSensors());
      for (const c of noise.controllers) c.updateDisplay();
      redraw();
    },
  }, "reset").name("reset");
  noise.close();
  return folder;
}
