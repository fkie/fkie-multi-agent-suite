import { BrowserWindow, type BrowserWindowConstructorOptions } from "electron";
import type { WindowPrefs } from "../shared";
import { deriveWindowNames } from "./names";
import { registerWindowControls } from "./windowControls";
import { WindowPrefsStore } from "./windowPrefs";
import { createWindowStateKeeper, type WindowStateRun } from "./windowStateKeeper";

export interface WindowsSetupOptions {
  /** Used to derive the prefs file name, e.g. "mas" -> mas-window-prefs.json */
  appName: string;
  /** Absolute path of the preload script used for all windows */
  preloadPath: string;
}

export interface AppWindowOptions {
  /** Key under which the window geometry is stored */
  stateName: string;
  /** Window icon (path from the `?asset` import) */
  icon: BrowserWindowConstructorOptions["icon"];
  /** Default: true. Only set to false if the window really needs it. */
  sandbox?: boolean;
  /** Default: true */
  transparent?: boolean;
  /** Minimize instead of show on "ready-to-show" */
  startMinimized?: boolean;
  /** Called on "close". Call event.preventDefault() to keep the window open. */
  onClose?: (event: Electron.Event) => void;
  /** Called after the window was closed/destroyed */
  onClosed?: () => void;
}

export interface WindowsSetup {
  readonly preloadPath: string;
  /** Prefs as they were at app start (`frame` cannot be changed at runtime) */
  getStartupPrefs: () => WindowPrefs;
  stateKeeper: (windowName: string) => WindowStateRun;
  /**
   * Create a BrowserWindow with the common settings: frame preference, restored geometry,
   * secure webPreferences, show on ready-to-show. The caller loads the content.
   */
  createWindow: (options: AppWindowOptions) => BrowserWindow;
  /** Register the IPC handlers (call once after app.whenReady) */
  registerIpc: () => void;
}

/** Does not touch electron's app on creation, so it can be called at module level. */
export function setupWindows({ appName, preloadPath }: WindowsSetupOptions): WindowsSetup {
  const store = new WindowPrefsStore(deriveWindowNames(appName));
  let ipcRegistered = false;

  const createWindow = (options: AppWindowOptions): BrowserWindow => {
    const { frame } = store.startupPrefs();
    const state = createWindowStateKeeper(store, options.stateName);

    const win = new BrowserWindow({
      autoHideMenuBar: true,
      show: false,
      frame,
      transparent: options.transparent ?? true,
      x: state.x,
      y: state.y,
      width: state.width,
      height: state.height,
      icon: options.icon,
      webPreferences: {
        sandbox: options.sandbox ?? true,
        nodeIntegration: false,
        contextIsolation: true,
        preload: preloadPath,
      },
    });

    // track geometry (move/resize/maximize) and restore the maximized state
    state.track(win);

    win.once("ready-to-show", () => {
      if (options.startMinimized) win.minimize();
      else win.show();
    });

    if (options.onClose) win.on("close", options.onClose);
    if (options.onClosed) win.on("closed", options.onClosed);

    return win;
  };

  return {
    preloadPath,
    getStartupPrefs: () => store.startupPrefs(),
    stateKeeper: (windowName) => createWindowStateKeeper(store, windowName),
    createWindow,
    registerIpc: () => {
      if (ipcRegistered) return;
      ipcRegistered = true;
      registerWindowControls(store);
    },
  };
}
