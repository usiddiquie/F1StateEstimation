import { estimatorKind } from "../estimation/kinds";
import type { FilterSnapshot } from "../estimation/snapshot";
import type { Simulation } from "../sim/simulation";

/** Formats seconds as m:ss.sss. */
export function formatLapTime(t: number): string {
  const m = Math.floor(t / 60);
  return `${m}:${(t - 60 * m).toFixed(3).padStart(6, "0")}`;
}

/** How far back the share of lidar scans each filter took in is counted [s of simulated time]. */
const SCAN_WINDOW = 2;

/**
 * Text readout in the corner of the screen: speed, lap times, how far the car
 * is from the racing line, and how each filter is doing: its errors, and what
 * share of the lidar scans it has kept up with lately (a filter in a web
 * worker skips the scans that come while it is still busy; see WorkerBank).
 */
export class Hud {
  readonly element: HTMLElement;
  /** each filter's lidar scan counts over the last SCAN_WINDOW seconds */
  private readonly scanHistory = new Map<string, { t: number; taken: number; skipped: number }[]>();

  constructor(container: HTMLElement) {
    this.element = document.createElement("pre");
    this.element.className = "hud";
    container.appendChild(this.element);
  }

  update(sim: Simulation, snapshots: ReadonlyMap<string, FilterSnapshot>, timeScale: number, paused: boolean): void {
    const d = sim.diagnostics;
    const kmh = (v: number) => (v * 3.6).toFixed(0).padStart(3);
    const laps = sim.laps;
    const last = laps.at(-1);
    const best = laps.length ? Math.min(...laps.map((l) => l.time)) : null;
    const lapNow = sim.currentLapTime;
    const lines = [
      `speed     ${kmh(sim.car.vx)} km/h   target ${d ? kmh(d.targetSpeed) : "  –"} km/h`,
      `off line  ${d ? d.lateralError.toFixed(2).padStart(6) : "     –"} m`,
      "",
      `lap ${String(laps.length + 1).padStart(2)}    ${lapNow === null ? "out lap" : formatLapTime(lapNow)}`,
      `last      ${last ? formatLapTime(last.time) : "–"}`,
      `best      ${best === null ? "–" : formatLapTime(best)}`,
      `planned   ${formatLapTime(sim.profile.lapTime)}`,
    ];
    if (last) {
      lines.push(
        "",
        `last lap  max off line ${last.maxLateralError.toFixed(1)} m`,
        `          off road ${(last.offRoadShare * 100).toFixed(0)} %, recoveries ${last.recoveries}`,
      );
    }
    if (snapshots.size) {
      lines.push("", "estimate errors     position  heading   scans");
      for (const shot of snapshots.values()) {
        const e = shot.error;
        const kind = estimatorKind(shot.id);
        const share = this.scanShare(sim.time, shot);
        lines.push(`${kind.name.padEnd(18)} ${e ? e.position.toFixed(1).padStart(7) : "      –"} m ` +
          `${e ? ((e.heading * 180) / Math.PI).toFixed(1).padStart(6) : "     –"}°  ` +
          `${kind.lidar && share !== null ? (share * 100).toFixed(0).padStart(4) + " %" : "     –"}`);
      }
    }
    lines.push("", paused ? "paused" : `time ×${timeScale}`);
    this.element.textContent = lines.join("\n");
  }

  /** The share of the lidar scans in the last SCAN_WINDOW seconds that the filter took in, or null if there were none. */
  private scanShare(t: number, shot: FilterSnapshot): number | null {
    const { taken, skipped } = shot.lidarScans;
    let history = this.scanHistory.get(shot.id);
    const last = history?.at(-1);
    // counts going down: the filter started again
    if (!history || (last && (taken < last.taken || skipped < last.skipped || t < last.t))) {
      this.scanHistory.set(shot.id, (history = []));
    }
    history.push({ t, taken, skipped });
    while (history.length > 2 && history[1].t <= t - SCAN_WINDOW) history.shift();
    const dTaken = taken - history[0].taken, dSkipped = skipped - history[0].skipped;
    return dTaken + dSkipped > 0 ? dTaken / (dTaken + dSkipped) : null;
  }
}
