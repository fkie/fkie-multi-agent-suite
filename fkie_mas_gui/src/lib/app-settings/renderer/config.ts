// renderer/config.ts
import { deriveNames, StorageNames } from "../shared/names";

export interface PersistenceConfig {
  appName: string;
  /** Written into export files (replaces window.APP_VERSION) */
  appVersion?: string;
  /** Optional one-time migrations of old data */
  legacy?: { indexedDbName?: string; localStorageSettingsKey?: string };
}

export interface ResolvedPersistenceConfig extends PersistenceConfig {
  names: StorageNames;
}

let current: ResolvedPersistenceConfig | null = null;

/** Call once before the first render. */
export function configurePersistence(config: PersistenceConfig): void {
  current = { ...config, names: deriveNames(config.appName) };
}

export function getPersistenceConfig(): ResolvedPersistenceConfig {
  if (!current) throw new Error("configurePersistence() must be called before the first render");
  return current;
}
