// renderer/components/chrome.ts
import type { Theme } from "@mui/material/styles";

type ChromeResolver = (theme: Theme, base: string) => string;

let resolver: ChromeResolver = (_theme, base) => base;

/** The app may provide its own "chrome" color (e.g. slightly lighter/darker than the background). */
export function setChromeColorResolver(fn: ChromeResolver): void {
  resolver = fn;
}

export const getChromeColor: ChromeResolver = (theme, base) => resolver(theme, base);
