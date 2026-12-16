import { useEffect, useState } from "react";
import type { TWindowControlsApi, TWindowState } from "../shared";

declare global {
  interface Window {
    windowControls?: TWindowControlsApi;
  }
}

/** Returns the current window state or null if not available (e.g. headless/browser mode). */
export function useWindowState(): TWindowState | null {
  const [state, setState] = useState<TWindowState | null>(null);

  useEffect(() => {
    const api = window.windowControls;
    if (!api) return undefined;
    let active = true;
    api
      .getState()
      .then((s) => {
        if (active) setState(s);
      })
      .catch((error) => console.error("Failed to get window state", error));
    const unsubscribe = api.onStateChanged((s) => setState(s));
    return (): void => {
      active = false;
      unsubscribe();
    };
  }, []);

  return state;
}
