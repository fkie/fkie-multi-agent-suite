// main/setup.ts
import { deriveNames, StorageNames } from "../shared/names";
import { registerStorageHandlers, resolveConfigDir, StorageManager } from "./StorageManager";

export interface StorageSetup {
  names: StorageNames;
  configDir: string;
  manager: StorageManager;
  /** Register the IPC handlers (call after app.whenReady) */
  registerIpc: () => void;
}

/** Call after app.setPath("userData", ...) because the config dir may depend on it. */
export function setupStorage(appName: string): StorageSetup {
  const names = deriveNames(appName);
  const configDir = resolveConfigDir(names);
  const manager = new StorageManager(configDir, names);
  return { names, configDir, manager, registerIpc: () => registerStorageHandlers(manager) };
}
