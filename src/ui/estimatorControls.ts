import type GUI from "lil-gui";
import { ESTIMATOR_KINDS } from "../estimation/kinds";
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
 * A switch beside `folder`'s title that turns a filter on and off, in the
 * filter's colour. It sits next to the title rather than in it (the title is a
 * button, which can't hold another control), so flicking it neither opens nor
 * closes the folder, and it shows whether the filter runs with the folder shut.
 */
function filterSwitch(folder: GUI, name: string, color: string, get: () => boolean, set: (on: boolean) => void): void {
  const input = document.createElement("input");
  input.type = "checkbox";
  input.className = "filter-switch";
  input.setAttribute("role", "switch");
  input.setAttribute("aria-label", `run ${name}`);
  input.style.setProperty("--on", color);
  input.checked = get();
  input.addEventListener("change", () => set(input.checked));
  folder.domElement.classList.add("filter-folder");
  folder.domElement.appendChild(input);
}

/** A line of muted text at the top of `folder`. */
function note(folder: GUI, text: string): void {
  const el = document.createElement("div");
  el.className = "filter-note";
  el.textContent = text;
  folder.$children.prepend(el);
}

/**
 * The "Estimation" folder of the control panel: a folder for each filter, with
 * a switch beside its title that runs it or not, and in it what is drawn of
 * that filter alone; then what is drawn of them all. Turning a filter on starts
 * it from a fresh guess at where the car is now.
 */
export function addEstimatorControls(gui: GUI, feed: FilterFeed, view: EstimatesView, beamViews: BeamMatchView[]): GUI {
  const folder = gui.addFolder("Estimation");
  for (const kind of ESTIMATOR_KINDS) {
    const sub = folder.addFolder(kind.name);
    filterSwitch(sub, kind.name, kind.color, () => feed.isRunning(kind.id), (on) => feed.enable(kind.id, on));
    note(sub, kind.summary);
    if (kind.id === "ukf") sub.add(view, "showSigmaPoints").name("show sigma points");
    if (kind.id === "pf") sub.add(view, "showParticles").name("show particles");
    const beams = beamViews.find((b) => b.filterId === kind.id);
    if (beams) {
      const legend = beamLegend();
      const showLegend = () => (legend.style.display = beams.show ? "" : "none");
      sub.add(beams, "show").name("show the beams it used").onChange(showLegend).domElement.after(legend);
      showLegend();
    }
    sub.close();
  }
  folder.add(view, "showMarkers").name("show estimated positions");
  folder.add(view, "showUncertainty").name("show uncertainty");
  // the lidar filters' errors are millimetres: drawn as they are, nothing would
  // show. Dead reckoning's are metres, so it is always drawn as it is.
  const magnify = { on: view.magnify > 1 };
  folder.add(magnify, "on").name("magnify lidar filter errors ×100")
    .onChange((on: boolean) => {
      view.magnify = on ? 100 : 1;
      for (const b of beamViews) b.magnify = view.magnify;
    });
  // only what is drawn: the plots always show the filters' raw estimates
  folder.add(view, "smoothing", 0, 2, 0.1).name("display smoothing s");
  folder.add({ restart: () => feed.reset() }, "restart").name("restart filters here");
  return folder;
}
