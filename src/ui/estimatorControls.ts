import type GUI from "lil-gui";
import { ESTIMATOR_KINDS, type FilterBank } from "../estimation/filterBank";
import { SURPRISE_COLORS, type EkfLidarView } from "../render/ekfLidarView";
import type { EstimatesView } from "../render/estimatesView";

/** What the beam colours mean, shown under the beams checkbox. */
function beamLegend(): HTMLElement {
  const el = document.createElement("div");
  el.className = "beam-legend";
  const key = (color: string, text: string) =>
    `<span><i style="background:${color}"></i>${text}</span>`;
  el.innerHTML =
    "colour: how far the reading was from what the EKF expected<br>" +
    key(SURPRISE_COLORS.expected, "as expected") +
    key(SURPRISE_COLORS.unusual, "2σ") +
    key(SURPRISE_COLORS.rare, "3σ") +
    key(SURPRISE_COLORS.rejected, "rejected") +
    "<br>tick: where it expected the wall<br>" +
    "drawn from where it was at the last scan (up to 0.1 s ago)";
  return el;
}

/**
 * The "Estimation" folder of the control panel: which filters run, and what of
 * theirs is drawn. Turning a filter on starts it from a fresh guess at where
 * the car is now.
 */
export function addEstimatorControls(gui: GUI, bank: FilterBank, view: EstimatesView, ekfLidar: EkfLidarView): GUI {
  const folder = gui.addFolder("Estimation");
  for (const kind of ESTIMATOR_KINDS) {
    const on = { value: bank.entries.has(kind.id) };
    folder.add(on, "value").name(kind.name).onChange((v: boolean) => bank.enable(kind.id, v));
  }
  folder.add(view, "showGhosts").name("show estimated cars");
  folder.add(view, "showTrails").name("show trails");
  folder.add(view, "showUncertainty").name("show uncertainty");
  const magnify = { value: view.magnify };
  folder.add(magnify, "value", { "×1": 1, "×10": 10, "×100": 100 }).name("magnify errors")
    .onChange((k: number) => {
      view.magnify = k;
      ekfLidar.magnify = k;
    });
  // only what is drawn: the plots always show the filters' raw estimates
  folder.add(view, "smoothing", 0, 2, 0.1).name("display smoothing s");
  const beams = folder.add(ekfLidar, "show").name("show beams the EKF used");
  const legend = beamLegend();
  beams.domElement.after(legend);
  const showLegend = (v: boolean) => (legend.style.display = v ? "" : "none");
  beams.onChange(showLegend);
  showLegend(ekfLidar.show);
  folder.add({ restart: () => bank.reset() }, "restart").name("restart filters here");
  return folder;
}
