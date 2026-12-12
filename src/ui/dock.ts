/**
 * The left of the screen: rows of buttons at the top that choose what shows,
 * then the panels under them, top to bottom (the live plots, the lidar plot,
 * the HUD).
 *
 * The panels share one container that stops at the bottom of the screen, so
 * when they don't fit they scroll together.
 */
export class Dock {
  readonly element: HTMLElement;
  private readonly panels: HTMLElement;
  private readonly buttons: HTMLElement;
  private readonly refreshers: (() => void)[] = [];

  constructor(container: HTMLElement) {
    this.element = document.createElement("div");
    this.element.className = "dock";
    this.panels = document.createElement("div");
    this.panels.className = "dock-panels";
    this.buttons = document.createElement("div");
    this.buttons.className = "dock-buttons";
    this.element.append(this.buttons, this.panels);
    container.appendChild(this.element);
  }

  /** where panels put their elements, top to bottom in the order they're added */
  get container(): HTMLElement {
    return this.panels;
  }

  /** A new row of buttons, under the others, headed `label`. */
  row(label: string): HTMLElement {
    const row = document.createElement("div");
    row.className = "dock-row";
    const head = document.createElement("span");
    head.textContent = label;
    row.appendChild(head);
    this.buttons.appendChild(row);
    return row;
  }

  /** A button in `row`, named `name`, that shows and hides `element`. */
  toggleElement(row: HTMLElement, name: string, element: HTMLElement, shown = true): void {
    this.toggle(row, name, () => element.style.display !== "none", (v) => (element.style.display = v ? "" : "none"));
    if (!shown) element.style.display = "none";
    this.refresh();
  }

  /** A button in `row`, named `name`, that switches something on and off through `get` and `set`. */
  toggle(row: HTMLElement, name: string, get: () => boolean, set: (on: boolean) => void): void {
    const button = this.button(row, name);
    const refresh = () => mark(button, get());
    button.addEventListener("click", () => {
      set(!get());
      refresh();
    });
    this.refreshers.push(refresh);
    refresh();
  }

  /** Bring every button up to date, after something other than a button changed what it shows. */
  refresh(): void {
    for (const r of this.refreshers) r();
  }

  private button(row: HTMLElement, name: string): HTMLButtonElement {
    const button = document.createElement("button");
    button.textContent = name;
    row.appendChild(button);
    return button;
  }
}

function mark(button: HTMLElement, on: boolean): void {
  button.classList.toggle("on", on);
  button.setAttribute("aria-pressed", String(on));
}
