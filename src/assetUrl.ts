/**
 * The URL of `path`, a file in public/, wherever the site is served from:
 * at the root in development, under a folder when built with --base (as on
 * usamas.com/F1StateEstimation/). Outside Vite (the bake script under Node)
 * there is no base, so the root.
 */
export function assetUrl(path: string): string {
  return (import.meta.env?.BASE_URL ?? "/") + path;
}
