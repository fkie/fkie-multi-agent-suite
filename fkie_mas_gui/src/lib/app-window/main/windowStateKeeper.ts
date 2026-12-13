import { type BrowserWindow, screen } from "electron";
import type { StoredWindow, WindowPrefsStore } from "./windowPrefs";

/** Initial state for creating a BrowserWindow. */
export interface WindowStateRun {
  x: number | undefined;
  y: number | undefined;
  width: number;
  height: number;
  maximized: boolean;
  /** Start tracking (move/resize/maximize) and restore the maximized state. */
  track: (win: BrowserWindow) => void;
}

const MIN_VISIBLE_WIDTH = 100;
const MIN_VISIBLE_HEIGHT = 50;

/** Check that the window is at least partly visible on one of the connected displays. */
function isOnAnyDisplay(b: StoredWindow): boolean {
  return screen.getAllDisplays().some(({ workArea: a }) => {
    const w = Math.min(b.x + b.width, a.x + a.width) - Math.max(b.x, a.x);
    const h = Math.min(b.y + b.height, a.y + a.height) - Math.max(b.y, a.y);
    return w >= MIN_VISIBLE_WIDTH && h >= MIN_VISIBLE_HEIGHT;
  });
}

/** Restore and track the geometry of a window. Call after app is ready. */
export function createWindowStateKeeper(store: WindowPrefsStore, windowName: string): WindowStateRun {
  const saved = store.getWindow(windowName);
  const visibleSaved = saved && isOnAnyDisplay(saved) ? saved : undefined;
  const { workAreaSize } = screen.getPrimaryDisplay();

  const track = (win: BrowserWindow): void => {
    const capture = (): void => {
      if (win.isDestroyed()) return;
      // getNormalBounds returns the restored size, even if the window is maximized
      const b = win.getNormalBounds();
      store.setWindow(windowName, {
        x: b.x,
        y: b.y,
        width: b.width,
        height: b.height,
        maximized: win.isMaximized(),
      });
    };

    if (saved?.maximized) win.maximize();

    win.on("resize", capture);
    win.on("move", capture);
    win.on("maximize", capture);
    win.on("unmaximize", capture);
    win.on("close", () => {
      capture();
      store.flush();
    });
    // window may be closed with destroy() (no "close" event) -> write last known state
    win.on("closed", () => store.flush());
  };

  return {
    x: visibleSaved?.x,
    y: visibleSaved?.y,
    width: saved?.width ?? Math.round(workAreaSize.width / 2),
    height: saved?.height ?? Math.round(workAreaSize.height / 2),
    maximized: saved?.maximized ?? false,
    track,
  };
}
