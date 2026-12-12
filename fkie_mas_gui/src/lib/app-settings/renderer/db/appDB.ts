import { JSONValue, STORE, StoreName, StoreRecord } from "../../shared/types";
import { getPersistenceConfig } from "../config";
import { migrateFromIndexedDb } from "./legacyMigration";
import { createStorageBackend, IStorageBackend } from "./storageBackend";

export type { StoreName, StoreRecord };
export { STORE };

/* ================ Handle ================ */

export interface AppDB {
  readonly backend: IStorageBackend;
}

/* ================ Transformer (Encryption-ready) ================ */

export interface ITransformer {
  serialize: (value: JSONValue) => JSONValue | Promise<JSONValue>;
  deserialize: (value: JSONValue) => JSONValue | Promise<JSONValue>;
}

export const identityTransformer: ITransformer = {
  serialize: (v) => v,
  deserialize: (v) => v,
};

/* ================ Singleton ================ */

// Cache the promise: parallel callers share one backend and one migration run
let dbPromise: Promise<AppDB> | null = null;

export function initDB(): Promise<AppDB> {
  if (!dbPromise) {
    const cfg = getPersistenceConfig();
    const backend = createStorageBackend(cfg.names);
    dbPromise = migrateFromIndexedDb(backend, cfg.legacy?.indexedDbName).then(() => ({ backend }));
  }
  return dbPromise;
}

/* ================ Generic CRUD ================ */

export async function dbGetAll(
  db: AppDB,
  store: StoreName,
  transformer: ITransformer = identityTransformer
): Promise<StoreRecord[]> {
  const raw = await db.backend.getAll(store);
  return Promise.all(
    raw.map(async (record) => ({ ...record, value: (await transformer.deserialize(record.value)) as JSONValue }))
  );
}

/**
 * Reads ONE record, but fetches the whole store first (O(n) over IPC/HTTP).
 * Do not use in hot paths; read once with dbGetAll() and look up in memory instead.
 */
export async function dbGet(
  db: AppDB,
  store: StoreName,
  key: string,
  transformer: ITransformer = identityTransformer
): Promise<StoreRecord | undefined> {
  const record = (await db.backend.getAll(store)).find((r) => r.key === key);
  if (!record) return undefined;
  return { ...record, value: (await transformer.deserialize(record.value)) as JSONValue };
}

export async function dbPutMany(
  db: AppDB,
  store: StoreName,
  records: StoreRecord[],
  transformer: ITransformer = identityTransformer
): Promise<void> {
  if (records.length === 0) return;
  const serialized = await Promise.all(
    records.map(async (record) => ({ ...record, value: (await transformer.serialize(record.value)) as JSONValue }))
  );
  await db.backend.putMany(store, serialized);
}

export async function dbPut(
  db: AppDB,
  store: StoreName,
  record: StoreRecord,
  transformer: ITransformer = identityTransformer
): Promise<void> {
  await dbPutMany(db, store, [record], transformer);
}

export async function dbDeleteMany(db: AppDB, store: StoreName, keys: string[]): Promise<void> {
  if (keys.length > 0) await db.backend.deleteMany(store, keys);
}

export async function dbDelete(db: AppDB, store: StoreName, key: string): Promise<void> {
  await dbDeleteMany(db, store, [key]);
}

/** Removes all records except internal "__meta:" records. */
export async function dbClear(db: AppDB, store: StoreName): Promise<void> {
  await db.backend.clear(store);
}

/* ================ Namespace Queries (state store only) ================ */

export async function dbGetByNamespace(
  db: AppDB,
  namespace: string,
  transformer: ITransformer = identityTransformer
): Promise<StoreRecord[]> {
  return (await dbGetAll(db, STORE.STATE, transformer)).filter((r) => r.namespace === namespace);
}

export async function dbDeleteByNamespace(db: AppDB, namespace: string): Promise<void> {
  await db.backend.deleteByNamespace(namespace);
}

/* ================ Change notifications (other windows / clients) ================ */

export function dbSubscribe(db: AppDB, store: StoreName, listener: () => void): () => void {
  return db.backend.subscribe((event) => {
    if (event.store === store) listener();
  });
}
