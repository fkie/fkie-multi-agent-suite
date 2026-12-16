import { contextBridge, type IpcRendererEvent, ipcRenderer } from "electron";
import { type TWindowControlsApi, type TWindowState, WindowControlEvents } from "../shared";

/** Expose window.windowControls. Call inside the contextIsolated branch. */
export function exposeWindowControls(): void {
  const api = {
    getState: () => ipcRenderer.invoke(WindowControlEvents.getState),
    minimize: () => ipcRenderer.invoke(WindowControlEvents.minimize),
    toggleMaximize: () => ipcRenderer.invoke(WindowControlEvents.toggleMaximize),
    close: () => ipcRenderer.invoke(WindowControlEvents.close),
    setAlwaysOnTop: (flag: boolean) => ipcRenderer.invoke(WindowControlEvents.setAlwaysOnTop, flag),
    setFrame: (flag: boolean) => ipcRenderer.invoke(WindowControlEvents.setFrame, flag),
    onStateChanged: (cb: (state: TWindowState) => void) => {
      const listener = (_e: IpcRendererEvent, state: TWindowState): void => cb(state);
      ipcRenderer.on(WindowControlEvents.stateChanged, listener);
      return (): void => {
        ipcRenderer.removeListener(WindowControlEvents.stateChanged, listener);
      };
    },
  } satisfies TWindowControlsApi;

  contextBridge.exposeInMainWorld("windowControls", api);
}
