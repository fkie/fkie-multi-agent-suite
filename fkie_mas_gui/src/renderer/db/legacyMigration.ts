import { openDB } from "idb";
import { STORE, STORE_NAMES, StoreName, StoreRecord } from "@/types";
import type { IStorageBackend } from "./storageBackend";

const LEGACY_DB_NAME = "AppDB";
const MIGRATED_FLAG = "__meta:idb-migrated";

async function readLegacyDb(): Promise<Record<StoreName, StoreRecord[]> | null> {
  if (typeof indexedDB === "undefined" || !indexedDB.databases) return null;
  const databases = await indexedDB.databases();
  if (!databases.some((d) => d.name === LEGACY_DB_NAME)) return null;

  const db = await openDB(LEGACY_DB_NAME); // no version: never triggers an upgrade
  try {
    const result: Record<StoreName, StoreRecord[]> = { settings: [], state: [] };
    for (const store of STORE_NAMES) {
      if (!db.objectStoreNames.contains(store)) continue;
      const all = (await db.getAll(store)) as StoreRecord[];
      result[store] = all.filter((r) => r && typeof r.key === "string" && r.value !== undefined);
    }
    return result;
  } finally {
    db.close();
  }
}

/**
 * One-time copy of the old IndexedDB data into the file store (Electron renderer only).
 * Keys that already exist in the files (e.g. a pre-configured file) are NOT overwritten.
 * The IndexedDB is kept untouched as a backup.
 */
export async function migrateFromIndexedDb(backend: IStorageBackend): Promise<void> {
  if (backend.kind !== "ipc") return; // browser clients use export/import

  try {
    const settings = await backend.getAll(STORE.SETTINGS);
    if (settings.some((r) => r.key === MIGRATED_FLAG)) return;

    const legacy = await readLegacyDb();
    if (legacy) {
      for (const store of STORE_NAMES) {
        const existing = new Set((store === STORE.SETTINGS ? settings : await backend.getAll(store)).map((r) => r.key));
        const missing = legacy[store].filter((r) => !existing.has(r.key));
        if (missing.length > 0) await backend.putMany(store, missing);
        console.info(`[Migration] ${store}: ${missing.length} records copied from IndexedDB`);
      }
    }
    await backend.putMany(STORE.SETTINGS, [{ key: MIGRATED_FLAG, value: Date.now(), updatedAt: Date.now() }]);
  } catch (error) {
    // no flag is written: the migration is retried on the next start
    console.error("[Migration] IndexedDB migration failed:", error);
  }
}
