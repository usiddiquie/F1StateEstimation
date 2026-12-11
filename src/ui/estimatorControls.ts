import type GUI from "lil-gui";
import { ESTIMATOR_KINDS, type FilterBank } from "../estimation/filterBank";
import type { EkfLidarView } from "../render/ekfLidarView";
import type { EstimatesView } from "../render/estimatesView";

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
  folder.add(view, "showUncertainty").name("show 3σ ellipses");
  folder.add(ekfLidar, "show").name("show EKF beam matches");
  folder.add({ restart: () => bank.reset() }, "restart").name("restart filters here");
  return folder;
}
