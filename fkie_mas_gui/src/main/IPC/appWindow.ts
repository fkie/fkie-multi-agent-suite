import { join } from "node:path";
import { BrowserWindow, BrowserWindowConstructorOptions } from "electron";
import { getStartupWindowPrefs, windowStateKeeper } from "./windowControls";

export interface TAppWindowOptions {
  /** Key under which the window geometry is stored */
  stateName: string;
  /** Window icon (path from the `?asset` import) */
  icon: BrowserWindowConstructorOptions["icon"];
  /** Default: true. Only set to false if the window really needs it. */
  sandbox?: boolean;
  /** Called on "close". Call event.preventDefault() to keep the window open. */
  onClose?: (event: Electron.Event) => void;
  /** Called after the window was closed/destroyed */
  onClosed?: () => void;
}

/**
 * Create a BrowserWindow with the common settings of the app:
 * frame preference, restored geometry, secure webPreferences, show on ready-to-show.
 * The caller is responsible for loading the content (e.g. with openUrl()).
 */
export function createAppWindow(options: TAppWindowOptions): BrowserWindow {
  const { frame } = getStartupWindowPrefs();
  const state = windowStateKeeper(options.stateName);

  const win = new BrowserWindow({
    autoHideMenuBar: true,
    show: false,
    frame: frame,
    transparent: true,
    x: state.x,
    y: state.y,
    width: state.width,
    height: state.height,
    icon: options.icon,
    webPreferences: {
      sandbox: options.sandbox ?? true,
      nodeIntegration: false,
      contextIsolation: true,
      preload: join(__dirname, "../preload/index.js"),
    },
  });

  // track geometry (move/resize/maximize) and restore the maximized state
  state.track(win);

  win.once("ready-to-show", () => {
    if (process.env.START_MINIMIZED) {
      win.minimize();
    } else {
      win.show();
    }
  });

  if (options.onClose) win.on("close", options.onClose);
  if (options.onClosed) win.on("closed", options.onClosed);

  return win;
}
