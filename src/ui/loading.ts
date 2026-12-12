/**
 * The loading screen: written into index.html, so it shows before any script
 * has downloaded, and taken through the start-up steps from here.
 *
 * Most of the start-up is work on the main thread (reading the track,
 * building the scene), during which the page can't redraw. So each step waits
 * for the next paint before going on: the step's text shows while its work
 * runs. The spinner turns by a CSS transform, which the browser can animate
 * even while the main thread is busy.
 */
export class LoadingScreen {
  private readonly element: HTMLElement | null;
  private readonly text: HTMLElement | null;
  private readonly bar: HTMLElement | null;
  private readonly total: number;
  private done = 0;

  /** `total`: how many steps there will be, for the progress bar */
  constructor(total: number) {
    this.element = document.getElementById("loading");
    this.text = this.element?.querySelector(".loading-step") ?? null;
    this.bar = this.element?.querySelector(".loading-bar i") ?? null;
    this.total = total;
  }

  /** Show `text` as what is happening now, and wait until it is on screen. */
  async step(text: string): Promise<void> {
    if (this.text) this.text.textContent = text;
    if (this.bar) this.bar.style.transform = `scaleX(${this.done / this.total})`;
    this.done++;
    await nextPaint();
  }

  /** Fade the screen out, once the scene's first frame has been drawn. */
  async finish(): Promise<void> {
    const el = this.element;
    if (!el) return;
    if (this.bar) this.bar.style.transform = "scaleX(1)";
    // the first frame is drawn in the next animation frame; then one more, so it's on screen
    await nextPaint();
    await nextPaint();
    el.classList.add("loading-done");
    const remove = () => el.remove();
    // its own fade only: the progress bar's transition bubbles up here too
    el.addEventListener("transitionend", (e) => {
      if (e.target === el) remove();
    });
    setTimeout(remove, 1000); // in case there is no transition (reduced motion)
  }

  /** Say that start-up failed, and why. */
  fail(error: unknown): void {
    this.element?.classList.add("loading-failed");
    if (this.text) {
      const why = error instanceof Error ? error.message : String(error);
      this.text.textContent = `couldn't start: ${why}`;
    }
  }
}

/**
 * Resolves once the page has had a chance to paint. A hidden tab gets no
 * animation frames, so it gives up waiting after a moment rather than
 * holding the start-up until the tab is shown.
 */
function nextPaint(): Promise<void> {
  return new Promise((resolve) => {
    const fallback = setTimeout(resolve, 100);
    requestAnimationFrame(() =>
      setTimeout(() => {
        clearTimeout(fallback);
        resolve();
      }, 0),
    );
  });
}
