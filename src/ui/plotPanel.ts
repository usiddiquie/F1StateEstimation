import type { StripChart } from "./stripChart";

/**
 * The live plots in the top left: named groups of charts, one group showing at
 * a time (chosen in the panel), or none.
 */
export class PlotPanel {
  readonly element: HTMLElement;
  private readonly groups = new Map<string, StripChart[]>();
  private shown = "none";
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
    if (this.shown === "none") this.show = name;
  }

  /** the groups' names, then "none" */
  get names(): string[] {
    return [...this.groups.keys(), "none"];
  }

  get show(): string {
    return this.shown;
  }
  set show(name: string) {
    this.shown = name;
    for (const [n, charts] of this.groups) for (const c of charts) c.element.style.display = n === name ? "" : "none";
  }

  clear(): void {
    for (const charts of this.groups.values()) for (const c of charts) c.clear();
  }

  draw(): void {
    for (const c of this.groups.get(this.shown) ?? []) c.draw(this.now());
  }
}
