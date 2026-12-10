import type GUI from "lil-gui";
import type { LidarView } from "../render/lidarView";
import type { SensorSuite } from "../sim/sensors/sensorSuite";

const DEG = 180 / Math.PI;

/**
 * The "Sensors" folder of the control panel: what to draw, and how noisy each
 * sensor is. Noise changes take effect on the next reading. Bias and scale-error
 * sizes only apply when new ones are drawn ("new biases"), as when a real car is
 * switched off and on.
 */
export function addSensorControls(gui: GUI, sensors: SensorSuite, lidarView: LidarView, plots: { visible: boolean }): GUI {
  const folder = gui.addFolder("Sensors");
  folder.add(lidarView, "showHits").name("show lidar hits");
  folder.add(lidarView, "showBeams").name("show lidar beams");
  folder.add(plots, "visible").name("show plots");

  const imu = sensors.imu.noise, wheels = sensors.wheelSpeeds.noise, lidar = sensors.lidar.noise;
  // the panel works in friendlier units (°/s, %); the sensors in SI units
  const ui = {
    accelNoise: imu.accelNoise,
    accelBias: imu.accelBias,
    gyroNoise: imu.gyroNoise * DEG,
    gyroBias: imu.gyroBias * DEG,
    wheelNoise: wheels.noise,
    wheelScale: wheels.scaleError * 100,
    lidarNoise: lidar.rangeNoise,
    dropout: lidar.dropout * 100,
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
  noise.add({
    redraw: () => {
      sensors.imu.drawBiases();
      sensors.wheelSpeeds.drawScaleErrors();
    },
  }, "redraw").name("new biases");
  noise.close();
  return folder;
}
