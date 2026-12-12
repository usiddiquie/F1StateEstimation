import type GUI from "lil-gui";
import { DEFAULT_IMU_NOISE } from "../sim/sensors/imu";
import { DEFAULT_LIDAR_CONFIG, DEFAULT_LIDAR_NOISE, MAX_LIDAR_BEAMS } from "../sim/sensors/lidar";
import type { SensorSuite } from "../sim/sensors/sensorSuite";
import { DEFAULT_WHEEL_SPEED_NOISE } from "../sim/sensors/wheelSpeeds";
import type { LidarPlot } from "./lidarPlot";

const DEG = 180 / Math.PI;

/**
 * The "Sensors" folder of the control panel.
 *
 * Each sensor has two kinds of error:
 * - noise: a fresh random amount on every reading. Its slider is the size
 *   (standard deviation) of that randomness, and changes take effect at once.
 * - bias (IMU) or scale error (wheel speeds): a fixed offset per axis or wheel,
 *   unknown to whoever reads the sensor. Real sensors get a new one each time
 *   they are switched on. Its slider is the *spread* the offsets are drawn from;
 *   the offsets themselves are listed under "current biases" and only change
 *   when new ones are drawn ("switch sensors off and on"). IMU biases also drift
 *   slowly, so their listed values creep.
 *
 * The lidar's "rays per scan" takes effect from its next scan. Its latest scan
 * is plotted on the left (see LidarPlot), out to "lidar plot: range"; the
 * "lidar" button at the top left shows and hides it.
 *
 * "reset noise" puts every slider back to its default (rays included) and draws
 * new biases.
 */
export function addSensorControls(gui: GUI, sensors: SensorSuite, lidarPlot: LidarPlot): GUI {
  const folder = gui.addFolder("Sensors");
  folder.add(lidarPlot, "showBeams").name("lidar plot: beams");
  folder.add(lidarPlot, "range", 10, sensors.lidar.config.maxRange, 5).name("lidar plot: range m");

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
  const sliders: { updateDisplay(): void }[] = [];

  // ---- IMU
  const imuFolder = folder.addFolder("IMU");
  sliders.push(
    imuFolder.add(ui, "accelNoise", 0, 0.5, 0.01).name("accel noise m/s²").onChange((v: number) => (imu.accelNoise = v)),
    imuFolder.add(ui, "accelBias", 0, 0.5, 0.01).name("accel bias spread m/s²").onChange((v: number) => (imu.accelBias = v)),
    imuFolder.add(ui, "gyroNoise", 0, 1, 0.01).name("gyro noise °/s").onChange((v: number) => (imu.gyroNoise = v / DEG)),
    imuFolder.add(ui, "gyroBias", 0, 2, 0.01).name("gyro bias spread °/s").onChange((v: number) => (imu.gyroBias = v / DEG)),
  );
  // the biases in force right now: read-only, refreshed continuously (they drift)
  const biases = sensors.imu.biases;
  const current = {
    get accelX() { return biases.accel[0]; },
    get accelY() { return biases.accel[1]; },
    get accelZ() { return biases.accel[2]; },
    get roll() { return biases.gyro[0] * DEG; },
    get pitch() { return biases.gyro[1] * DEG; },
    get yaw() { return biases.gyro[2] * DEG; },
  };
  const imuBiases = imuFolder.addFolder("current biases");
  const readout = <T extends object>(f: GUI, obj: T, key: keyof T & string, name: string, decimals: number) =>
    f.add(obj, key).name(name).decimals(decimals).disable().listen();
  readout(imuBiases, current, "accelX", "accel x m/s²", 3);
  readout(imuBiases, current, "accelY", "accel y m/s²", 3);
  readout(imuBiases, current, "accelZ", "accel z m/s²", 3);
  readout(imuBiases, current, "roll", "roll rate °/s", 3);
  readout(imuBiases, current, "pitch", "pitch rate °/s", 3);
  readout(imuBiases, current, "yaw", "yaw rate °/s", 3);

  // ---- wheel speeds
  const wheelFolder = folder.addFolder("Wheel speeds");
  sliders.push(
    wheelFolder.add(ui, "wheelNoise", 0, 0.5, 0.01).name("noise m/s").onChange((v: number) => (wheels.noise = v)),
    wheelFolder.add(ui, "wheelScale", 0, 3, 0.1).name("tyre size error spread %").onChange((v: number) => (wheels.scaleError = v / 100)),
  );
  const scale = sensors.wheelSpeeds.scaleErrors;
  const tyres = {
    get fl() { return (scale[0] - 1) * 100; },
    get fr() { return (scale[1] - 1) * 100; },
    get rl() { return (scale[2] - 1) * 100; },
    get rr() { return (scale[3] - 1) * 100; },
  };
  const tyreErrors = wheelFolder.addFolder("current tyre size errors");
  readout(tyreErrors, tyres, "fl", "front left %", 2);
  readout(tyreErrors, tyres, "fr", "front right %", 2);
  readout(tyreErrors, tyres, "rl", "rear left %", 2);
  readout(tyreErrors, tyres, "rr", "rear right %", 2);

  // ---- lidar
  const lidarFolder = folder.addFolder("Lidar");
  const lidarConfig = sensors.lidar.config;
  sliders.push(
    // takes effect from the next scan
    lidarFolder.add(lidarConfig, "beams", 4, MAX_LIDAR_BEAMS, 4).name("rays per scan"),
    lidarFolder.add(ui, "lidarNoise", 0, 0.5, 0.01).name("range noise m").onChange((v: number) => (lidar.rangeNoise = v)),
    lidarFolder.add(ui, "dropout", 0, 50, 1).name("dropped beams %").onChange((v: number) => (lidar.dropout = v / 100)),
  );

  // ---- actions
  const powerCycle = () => {
    sensors.imu.drawBiases();
    sensors.wheelSpeeds.drawScaleErrors();
  };
  folder.add({ powerCycle }, "powerCycle").name("switch sensors off and on (new biases)");
  folder.add({
    reset: () => {
      Object.assign(imu, DEFAULT_IMU_NOISE);
      Object.assign(wheels, DEFAULT_WHEEL_SPEED_NOISE);
      Object.assign(lidar, DEFAULT_LIDAR_NOISE);
      lidarConfig.beams = DEFAULT_LIDAR_CONFIG.beams;
      Object.assign(ui, fromSensors());
      for (const s of sliders) s.updateDisplay();
      powerCycle();
    },
  }, "reset").name("reset noise");

  for (const f of [imuFolder, wheelFolder, lidarFolder, folder]) f.close();
  return folder;
}
