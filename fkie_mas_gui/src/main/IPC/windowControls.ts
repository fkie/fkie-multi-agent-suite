import fs from "node:fs";
import path from "node:path";
import { app, BrowserWindow, IpcMainInvokeEvent, ipcMain, screen } from "electron";
import log from "electron-log";
import { TWindowState, WindowControlEvents } from "@/types";

export interface WindowPrefs {
  frame: boolean;
}

/** Geometry of a window as stored in the prefs file. */
type TStoredWindow = {
  x: number;
  y: number;
  width: number;
  height: number;
  maximized: boolean;
};

type TPrefsFile = {
  frame: boolean;
  windows: Record<string, TStoredWindow>;
};

/** Initial state for creating a BrowserWindow. */
export interface TWindowStateRun {
  x: number | undefined;
  y: number | undefined;
  width: number;
  height: number;
  maximized: boolean;
  /** Start tracking (move/resize/maximize) and restore the maximized state. */
  track: (win: BrowserWindow) => void;
}

const SAVE_DELAY_MS = 500;
const MIN_VISIBLE_WIDTH = 100;
const MIN_VISIBLE_HEIGHT = 50;

let prefsCache: TPrefsFile | null = null;
let startupPrefs: WindowPrefs | null = null;
let saveTimer: NodeJS.Timeout | null = null;
let handlersRegistered = false;

const prefsFile = (): string => path.join(app.getPath("userData"), "window-prefs.json");

const isNum = (value: unknown): value is number => typeof value === "number" && Number.isFinite(value);

function toStoredWindow(value: unknown): TStoredWindow | null {
  if (!value || typeof value !== "object") return null;
  const v = value as Record<string, unknown>;
  if (!isNum(v.x) || !isNum(v.y) || !isNum(v.width) || !isNum(v.height)) return null;
  if (v.width < 200 || v.height < 100) return null;
  return { x: v.x, y: v.y, width: v.width, height: v.height, maximized: v.maximized === true };
}

/** Load prefs once from disk (synchronously) and keep them in memory. */
function loadPrefs(): TPrefsFile {
  if (prefsCache) return prefsCache;
  const result: TPrefsFile = { frame: false, windows: {} };
  try {
    const parsed = JSON.parse(fs.readFileSync(prefsFile(), "utf-8"));
    result.frame = parsed?.frame === true;
    if (parsed?.windows && typeof parsed.windows === "object") {
      for (const [name, value] of Object.entries(parsed.windows)) {
        const stored = toStoredWindow(value);
        if (stored) result.windows[name] = stored;
      }
    }
  } catch {
    // file missing or invalid -> use defaults
  }
  prefsCache = result;
  return result;
}

/** Write prefs immediately (atomic: temp file + rename). */
function flushPrefs(): void {
  if (saveTimer) {
    clearTimeout(saveTimer);
    saveTimer = null;
  }
  if (!prefsCache) return;
  try {
    const file = prefsFile();
    const tmp = `${file}.tmp`;
    fs.mkdirSync(path.dirname(file), { recursive: true });
    fs.writeFileSync(tmp, JSON.stringify(prefsCache, null, 2), "utf-8");
    fs.renameSync(tmp, file);
  } catch (error) {
    log.error("Failed to write window prefs:", error);
  }
}

/** Debounced write, used for frequent events like resize/move. */
function scheduleSave(): void {
  if (saveTimer) clearTimeout(saveTimer);
  saveTimer = setTimeout(flushPrefs, SAVE_DELAY_MS);
}

/** Prefs as they were at app start. `frame` cannot be changed at runtime. */
export function getStartupWindowPrefs(): WindowPrefs {
  if (!startupPrefs) startupPrefs = { frame: loadPrefs().frame };
  return startupPrefs;
}

/** Check that the window is at least partly visible on one of the connected displays. */
function isOnAnyDisplay(b: TStoredWindow): boolean {
  return screen.getAllDisplays().some(({ workArea: a }) => {
    const w = Math.min(b.x + b.width, a.x + a.width) - Math.max(b.x, a.x);
    const h = Math.min(b.y + b.height, a.y + a.height) - Math.max(b.y, a.y);
    return w >= MIN_VISIBLE_WIDTH && h >= MIN_VISIBLE_HEIGHT;
  });
}

/**
 * Restore and track the geometry of a window. Call after app is ready.
 * Usage: const state = windowStateKeeper("main"); new BrowserWindow({...state}); state.track(win);
 */
export function windowStateKeeper(windowName: string): TWindowStateRun {
  const prefs = loadPrefs();
  const saved = prefs.windows[windowName];
  const visible = saved && isOnAnyDisplay(saved);
  const { workAreaSize } = screen.getPrimaryDisplay();

  const track = (win: BrowserWindow): void => {
    const capture = (): void => {
      if (win.isDestroyed()) return;
      // getNormalBounds returns the restored size, even if the window is maximized
      const b = win.getNormalBounds();
      loadPrefs().windows[windowName] = {
        x: b.x,
        y: b.y,
        width: b.width,
        height: b.height,
        maximized: win.isMaximized(),
      };
      scheduleSave();
    };

    if (saved?.maximized) win.maximize();

    win.on("resize", capture);
    win.on("move", capture);
    win.on("maximize", capture);
    win.on("unmaximize", capture);
    win.on("close", () => {
      capture();
      flushPrefs();
    });
    // window may be closed with destroy() (no "close" event) -> write last known state
    win.on("closed", flushPrefs);
  };

  return {
    x: visible ? saved.x : undefined,
    y: visible ? saved.y : undefined,
    width: saved?.width ?? Math.round(workAreaSize.width / 2),
    height: saved?.height ?? Math.round(workAreaSize.height / 2),
    maximized: saved?.maximized ?? false,
    track,
  };
}

function getState(win: BrowserWindow): TWindowState {
  const { frame } = getStartupWindowPrefs();
  return {
    frame: frame,
    maximized: win.isMaximized(),
    alwaysOnTop: win.isAlwaysOnTop(),
  };
}

function pushState(win: BrowserWindow): void {
  if (win.isDestroyed() || win.webContents.isDestroyed()) return;
  win.webContents.send(WindowControlEvents.stateChanged, getState(win));
}

/** Call once after app is ready. */
export function registerWindowControls(): void {
  if (handlersRegistered) return;
  handlersRegistered = true;

  const winOf = (e: IpcMainInvokeEvent): BrowserWindow | null => BrowserWindow.fromWebContents(e.sender);

  ipcMain.handle(WindowControlEvents.getState, (e) => {
    const win = winOf(e);
    return win ? getState(win) : null;
  });
  ipcMain.handle(WindowControlEvents.minimize, (e) => winOf(e)?.minimize());
  ipcMain.handle(WindowControlEvents.toggleMaximize, (e) => {
    const win = winOf(e);
    if (!win) return;
    if (win.isMaximized()) win.unmaximize();
    else win.maximize();
  });
  // goes through the existing "close" handler (ShutdownManager)
  ipcMain.handle(WindowControlEvents.close, (e) => winOf(e)?.close());
  ipcMain.handle(WindowControlEvents.setAlwaysOnTop, (e, flag: boolean) => {
    const win = winOf(e);
    if (!win) return;
    win.setAlwaysOnTop(flag === true);
    pushState(win);
  });
  ipcMain.handle(WindowControlEvents.setFrame, (_e, flag: boolean) => {
    const prefs = loadPrefs();
    const next = flag === true;
    if (next !== prefs.frame) {
      log.info(`Window frame preference changed to ${next} (applied on next start)`);
      prefs.frame = next;
      flushPrefs();
    }
  });

  // make sure pending changes are written on quit
  app.on("will-quit", flushPrefs);

  // forward window state changes to the renderer
  app.on("browser-window-created", (_event, win) => {
    const push = (): void => pushState(win);
    win.on("maximize", push);
    win.on("unmaximize", push);
    win.on("enter-full-screen", push);
    win.on("leave-full-screen", push);
    win.on("always-on-top-changed", push);
  });
}
