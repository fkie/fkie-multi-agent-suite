import type { JSONValue } from "./JsonObject";

export const STORE = {
  SETTINGS: "settings",
  STATE: "state",
} as const;

export type StoreName = (typeof STORE)[keyof typeof STORE];
export const STORE_NAMES: readonly StoreName[] = [STORE.SETTINGS, STORE.STATE];

export interface StoreRecord {
  key: string;
  value: JSONValue;
  namespace?: string;
  version?: number | string;
  updatedAt: number;
}

/** Emitted after a write. `originId` identifies the client that wrote. */
export interface StorageChangeEvent {
  store: StoreName;
  originId: string;
}

export const StorageEvents = {
  getAll: "storage:get-all",
  putMany: "storage:put-many",
  deleteMany: "storage:delete-many",
  deleteByNamespace: "storage:delete-by-namespace",
  clear: "storage:clear",
  onChanged: "storage:on-changed",
};

export type TStorageApi = {
  getAll: (store: StoreName) => Promise<StoreRecord[]>;
  putMany: (store: StoreName, records: StoreRecord[], originId: string) => Promise<void>;
  deleteMany: (store: StoreName, keys: string[], originId: string) => Promise<void>;
  deleteByNamespace: (namespace: string, originId: string) => Promise<void>;
  clear: (store: StoreName, originId: string) => Promise<void>;
  onChanged: (callback: (event: StorageChangeEvent) => void) => () => void;
};
