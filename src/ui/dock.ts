/**
 * The bottom-left corner: widgets side by side (such as the HUD and the lidar
 * plot), with a row of buttons under them that show and hide each one.
 *
 * Its height is published as the CSS variable --dock-height, so the live plots
 * in the top left can stop above it whatever is showing.
 */
export class Dock {
  readonly element: HTMLElement;
  private readonly widgets: HTMLElement;
  private readonly buttons: HTMLElement;

  constructor(container: HTMLElement) {
    this.element = document.createElement("div");
    this.element.className = "dock";
    this.widgets = document.createElement("div");
    this.widgets.className = "dock-widgets";
    this.buttons = document.createElement("div");
    this.buttons.className = "dock-buttons";
    this.element.append(this.widgets, this.buttons);
    container.appendChild(this.element);

    const root = document.documentElement;
    new ResizeObserver(() => root.style.setProperty("--dock-height", `${this.element.offsetHeight}px`))
      .observe(this.element);
  }

  /** where widgets put their elements; add each with `add` too, for its button */
  get container(): HTMLElement {
    return this.widgets;
  }

  /** Give `element`, already in the container, a button named `name` that shows and hides it. */
  add(name: string, element: HTMLElement, shown = true): void {
    const button = document.createElement("button");
    button.textContent = name;
    const set = (v: boolean) => {
      element.style.display = v ? "" : "none";
      button.classList.toggle("on", v);
      button.setAttribute("aria-pressed", String(v));
    };
    button.addEventListener("click", () => set(element.style.display === "none"));
    set(shown);
    this.buttons.appendChild(button);
  }
}
