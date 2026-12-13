import { app, BrowserWindow, type IpcMainInvokeEvent, ipcMain } from "electron";
import log from "electron-log";
import { type TWindowState, WindowControlEvents } from "../shared";
import type { WindowPrefsStore } from "./windowPrefs";

function getState(store: WindowPrefsStore, win: BrowserWindow): TWindowState {
  return {
    frame: store.startupPrefs().frame,
    maximized: win.isMaximized(),
    alwaysOnTop: win.isAlwaysOnTop(),
  };
}

function pushState(store: WindowPrefsStore, win: BrowserWindow): void {
  if (win.isDestroyed() || win.webContents.isDestroyed()) return;
  win.webContents.send(WindowControlEvents.stateChanged, getState(store, win));
}

/** Register the IPC handlers. Call once after app is ready. */
export function registerWindowControls(store: WindowPrefsStore): void {
  const winOf = (e: IpcMainInvokeEvent): BrowserWindow | null => BrowserWindow.fromWebContents(e.sender);

  ipcMain.handle(WindowControlEvents.getState, (e) => {
    const win = winOf(e);
    return win ? getState(store, win) : null;
  });
  ipcMain.handle(WindowControlEvents.minimize, (e) => winOf(e)?.minimize());
  ipcMain.handle(WindowControlEvents.toggleMaximize, (e) => {
    const win = winOf(e);
    if (!win) return;
    if (win.isMaximized()) win.unmaximize();
    else win.maximize();
  });
  // goes through the "close" listeners of the window (e.g. a shutdown dialog)
  ipcMain.handle(WindowControlEvents.close, (e) => winOf(e)?.close());
  ipcMain.handle(WindowControlEvents.setAlwaysOnTop, (e, flag: boolean) => {
    const win = winOf(e);
    if (!win) return;
    win.setAlwaysOnTop(flag === true);
    pushState(store, win);
  });
  ipcMain.handle(WindowControlEvents.setFrame, (_e, flag: boolean) => {
    const next = flag === true;
    if (store.setFrame(next)) log.info(`Window frame preference changed to ${next} (applied on next start)`);
  });

  // make sure pending changes are written on quit
  app.on("will-quit", () => store.flush());

  // forward window state changes to the renderer
  app.on("browser-window-created", (_event, win) => {
    const push = (): void => pushState(store, win);
    win.on("maximize", push);
    win.on("unmaximize", push);
    win.on("enter-full-screen", push);
    win.on("leave-full-screen", push);
    win.on("always-on-top-changed", push);
  });
}
