import { contextBridge, ipcRenderer } from "electron";
import { DialogManagerEvents, type TDialogManagerApi } from "../shared";

/** Expose window.dialogManager. Call inside the contextIsolated branch. */
export function exposeDialogManager(): void {
  const api = {
    openFile: (defaultPath: string) => ipcRenderer.invoke(DialogManagerEvents.openFile, defaultPath),
    openDirectory: (defaultPath: string) => ipcRenderer.invoke(DialogManagerEvents.openDirectory, defaultPath),
    readTextFile: (filePath: string) => ipcRenderer.invoke(DialogManagerEvents.readTextFile, filePath),
    listDirectory: (dirPath: string, extension: string) =>
      ipcRenderer.invoke(DialogManagerEvents.listDirectory, dirPath, extension),
    openYamlFile: () => ipcRenderer.invoke(DialogManagerEvents.openYamlFile),
  } satisfies TDialogManagerApi;

  contextBridge.exposeInMainWorld("dialogManager", api);
}
