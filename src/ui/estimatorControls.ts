import type GUI from "lil-gui";
import { ESTIMATOR_KINDS } from "../estimation/filterBank";
import type { FilterFeed } from "../estimation/snapshot";
import { SURPRISE_COLORS, type BeamMatchView } from "../render/beamMatchView";
import type { EstimatesView } from "../render/estimatesView";

/** What the beam colours mean, shown under the beams checkbox. */
function beamLegend(): HTMLElement {
  const el = document.createElement("div");
  el.className = "beam-legend";
  const key = (color: string, text: string) =>
    `<span><i style="background:${color}"></i>${text}</span>`;
  el.innerHTML =
    "colour: how far the reading was from what the filter expected<br>" +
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
export function addEstimatorControls(gui: GUI, feed: FilterFeed, view: EstimatesView, beamViews: BeamMatchView[]): GUI {
  const folder = gui.addFolder("Estimation");
  for (const kind of ESTIMATOR_KINDS) {
    const on = { value: feed.isRunning(kind.id) };
    folder.add(on, "value").name(kind.name).onChange((v: boolean) => feed.enable(kind.id, v));
  }
  folder.add(view, "showMarkers").name("show estimated positions");
  folder.add(view, "showUncertainty").name("show uncertainty");
  folder.add(view, "showSigmaPoints").name("show UKF sigma points");
  folder.add(view, "showParticles").name("show particles");
  // the filters' errors are millimetres: drawn as they are, nothing would show
  const magnify = { on: view.magnify > 1 };
  folder.add(magnify, "on").name("magnify errors ×100")
    .onChange((on: boolean) => {
      view.magnify = on ? 100 : 1;
      for (const b of beamViews) b.magnify = view.magnify;
    });
  // only what is drawn: the plots always show the filters' raw estimates
  folder.add(view, "smoothing", 0, 2, 0.1).name("display smoothing s");
  const legend = beamLegend();
  const showLegend = () => (legend.style.display = beamViews.some((b) => b.show) ? "" : "none");
  for (const b of beamViews) {
    const name = ESTIMATOR_KINDS.find((k) => k.id === b.filterId)?.name ?? b.filterId;
    // the legend follows the last checkbox
    folder.add(b, "show").name(`show beams the ${name} used`).onChange(showLegend).domElement.after(legend);
  }
  showLegend();
  folder.add({ restart: () => feed.reset() }, "restart").name("restart filters here");
  return folder;
}
