// preload/index.ts
import { contextBridge, type IpcRendererEvent, ipcRenderer } from "electron";
import type { StorageChangeEvent, StoreName, StoreRecord, TStorageApi } from "../shared/types";
import { StorageEvents } from "../shared/types";

/** Expose window.storageApi. Call inside the contextIsolated branch. */
export function exposeStorageApi(): void {
  const api = {
    getAll: (store: StoreName) => ipcRenderer.invoke(StorageEvents.getAll, store),
    putMany: (store: StoreName, records: StoreRecord[], originId: string) =>
      ipcRenderer.invoke(StorageEvents.putMany, store, records, originId),
    deleteMany: (store: StoreName, keys: string[], originId: string) =>
      ipcRenderer.invoke(StorageEvents.deleteMany, store, keys, originId),
    deleteByNamespace: (namespace: string, originId: string) =>
      ipcRenderer.invoke(StorageEvents.deleteByNamespace, namespace, originId),
    clear: (store: StoreName, originId: string) => ipcRenderer.invoke(StorageEvents.clear, store, originId),
    onChanged: (callback: (event: StorageChangeEvent) => void) => {
      const listener = (_e: IpcRendererEvent, event: StorageChangeEvent): void => callback(event);
      ipcRenderer.on(StorageEvents.onChanged, listener);
      return (): void => {
        ipcRenderer.removeListener(StorageEvents.onChanged, listener);
      };
    },
  } satisfies TStorageApi;

  contextBridge.exposeInMainWorld("storageApi", api);
}
