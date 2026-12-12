import type { StripChart } from "./stripChart";

/**
 * The live plots, at the top of the left column (see Dock): named groups of
 * charts, each shown or hidden with its button above them. Shown groups are
 * listed in the order they were added; hidden ones aren't drawn.
 */
export class PlotPanel {
  readonly element: HTMLElement;
  private readonly groups = new Map<string, StripChart[]>();
  private readonly shown = new Set<string>();
  private readonly now: () => number;

  /** `now`: the simulated time, for the charts' right-hand edge */
  constructor(container: HTMLElement, now: () => number) {
    this.now = now;
    this.element = document.createElement("div");
    this.element.className = "plots";
    container.appendChild(this.element);
  }

  addGroup(name: string, charts: StripChart[]): void {
    this.groups.set(name, charts);
    for (const c of charts) {
      c.element.style.display = "none";
      this.element.appendChild(c.element);
    }
    this.element.style.display = "none";
  }

  /** the groups' names, in the order they were added */
  get groupNames(): string[] {
    return [...this.groups.keys()];
  }

  isShown(name: string): boolean {
    return this.shown.has(name);
  }

  setShown(name: string, show: boolean): void {
    if (show) this.shown.add(name);
    else this.shown.delete(name);
    for (const c of this.groups.get(name) ?? []) c.element.style.display = show ? "" : "none";
    this.element.style.display = this.shown.size ? "" : "none";
  }

  clear(): void {
    for (const charts of this.groups.values()) for (const c of charts) c.clear();
  }

  draw(): void {
    for (const name of this.shown) for (const c of this.groups.get(name)!) c.draw(this.now());
  }
}
