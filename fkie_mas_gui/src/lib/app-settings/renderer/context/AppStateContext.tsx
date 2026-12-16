import React, { createContext, useCallback, useEffect, useMemo, useRef, useState } from "react";
import { JSONValue } from "../../shared/types";
import { getPersistenceConfig } from "../config";
import {
  AppDB,
  dbClear,
  dbDelete,
  dbDeleteByNamespace,
  dbGetAll,
  dbPut,
  dbSubscribe,
  ITransformer,
  identityTransformer,
  initDB,
  STORE,
} from "../db/appDB";
import {
  DebounceManager,
  exportFromStore,
  ImportResult,
  importToStore,
  MigrationEntry,
  migrateLocalStorageEntries,
} from "../db/persistanceCore";

/* ======================== Constants =========================== */

export const APP_STATE_VERSION = 1;

/* ======================== Types =========================== */

export interface AppStateEntry {
  value: JSONValue;
  version?: number | string;
}

export interface IAppStateContext {
  isReady: boolean;
  get: (namespace: string, key: string) => JSONValue | undefined;
  getRecord: (namespace: string, key: string) => AppStateEntry | undefined;
  set: (namespace: string, key: string, value: JSONValue, version?: number | string) => void;
  setDebounced: (namespace: string, key: string, value: JSONValue, delayMs?: number, version?: number | string) => void;
  remove: (namespace: string, key: string) => void;
  removeNamespace: (namespace: string) => Promise<void>;
  clearAll: () => Promise<void>;
  getNamespace: (namespace: string) => Record<string, JSONValue>;
  getAllNamespaces: () => string[];
  exportState: (namespace?: string) => Promise<string>;
  importState: (json: string, options?: { replace?: boolean; namespace?: string }) => Promise<ImportResult>;
  registerMigrations: (entries: MigrationEntry[]) => void;
  migrateFromLocalStorage: () => Promise<{ migrated: string[]; failed: string[] }>;
}

/* ======================== Helpers =========================== */

type StateMap = Record<string, AppStateEntry>;

function compositeKey(namespace: string, key: string): string {
  return `${namespace}:${key}`;
}

function parseCompositeKey(ck: string): { namespace: string; key: string } {
  const i = ck.indexOf(":");
  return i === -1 ? { namespace: "", key: ck } : { namespace: ck.slice(0, i), key: ck.slice(i + 1) };
}

async function loadState(db: AppDB, tx: ITransformer): Promise<StateMap> {
  const loaded: StateMap = {};
  for (const rec of await dbGetAll(db, STORE.STATE, tx)) {
    if (rec.key.startsWith("__meta:")) continue;
    loaded[rec.key] = { value: rec.value, version: rec.version };
  }
  return loaded;
}

/** Run a persistence task in the background and log failures instead of losing them. */
function background(task: Promise<unknown>, what: string): void {
  task.catch((error) => console.error(`[AppStateContext] ${what} failed:`, error));
}

/* ======================== Provider =========================== */

export const AppStateContext = createContext<IAppStateContext | null>(null);

interface Props {
  children: React.ReactNode;
  transformer?: ITransformer;
  migrations?: MigrationEntry[];
}

export function AppStateProvider({ children, transformer, migrations: initialMigrations }: Props): React.ReactElement {
  const tx = transformer ?? identityTransformer;
  const txRef = useRef(tx);
  txRef.current = tx;

  const [stateMap, setStateMap] = useState<StateMap>({});
  const [isReady, setIsReady] = useState(false);
  const [, setTick] = useState(0);
  const forceUpdate = useCallback(() => setTick((t) => t + 1), []);

  const dbRef = useRef<AppDB | null>(null);
  const debouncer = useRef(new DebounceManager());
  const migrationEntries = useRef<MigrationEntry[]>(initialMigrations ?? []);

  // Track which localStorage keys have been migrated (prevents re-migration)
  const migratedKeys = useRef<Set<string>>(new Set());

  /* ================ Pending Migrations Runner ================ */

  /**
   * Runs the migration for all registered entries that have not been processed yet (one-shot).
   * Safe to call multiple times.
   */
  async function runPendingMigrations(): Promise<boolean> {
    const db = dbRef.current;
    if (!db) return false;

    const pending = migrationEntries.current.filter((entry) => !migratedKeys.current.has(entry.localStorageKey));
    if (pending.length === 0) return false;

    const { migrated, skipped, failed } = await migrateLocalStorageEntries(db, STORE.STATE, pending, txRef.current);
    if (migrated.length > 0 || failed.length > 0) {
      console.info("[AppStateContext] Migration results:", { migrated, skipped, failed });
    }

    // Mark all pending entries as processed (migrated, skipped, or failed)
    for (const entry of pending) migratedKeys.current.add(entry.localStorageKey);
    const processedKeys = new Set(pending.map((e) => e.localStorageKey));
    migrationEntries.current = migrationEntries.current.filter((entry) => !processedKeys.has(entry.localStorageKey));

    if (migrated.length > 0) {
      setStateMap(await loadState(db, txRef.current));
      forceUpdate();
      return true;
    }
    return false;
  }

  /* ================ Init ================ */

  useEffect(() => {
    let cancelled = false;
    let unsubscribe: (() => void) | undefined;

    (async () => {
      let loaded: StateMap = {};
      try {
        const db = await initDB();
        if (cancelled) return;
        dbRef.current = db;

        // Run any migrations that were passed as props
        await runPendingMigrations();

        loaded = await loadState(db, txRef.current);
        if (cancelled) return;

        // changes made by other windows / browser clients
        unsubscribe = dbSubscribe(db, STORE.STATE, () => {
          loadState(db, txRef.current)
            .then((state) => {
              if (cancelled) return;
              setStateMap(state);
              forceUpdate();
            })
            .catch((error) => console.error("[AppStateContext] Reload failed:", error));
        });
      } catch (error) {
        // Do not block the UI: continue with an empty state (changes are not persisted)
        console.error("[AppStateContext] Initialization failed, using empty state:", error);
        dbRef.current = null;
      }

      if (!cancelled) {
        setStateMap(loaded);
        setIsReady(true);
      }
    })();

    return () => {
      cancelled = true;
      unsubscribe?.();
    };
  }, []);

  /* ================ API ================ */

  const get = useCallback(
    (namespace: string, key: string): JSONValue | undefined => stateMap[compositeKey(namespace, key)]?.value,
    [stateMap]
  );

  const getRecord = useCallback(
    (namespace: string, key: string): AppStateEntry | undefined => stateMap[compositeKey(namespace, key)],
    [stateMap]
  );

  const getNamespace = useCallback(
    (namespace: string): Record<string, JSONValue> => {
      const prefix = `${namespace}:`;
      const result: Record<string, JSONValue> = {};
      for (const [ck, entry] of Object.entries(stateMap)) {
        if (ck.startsWith(prefix)) result[ck.slice(prefix.length)] = entry.value;
      }
      return result;
    },
    [stateMap]
  );

  const getAllNamespaces = useCallback((): string[] => {
    const ns = new Set<string>();
    for (const ck of Object.keys(stateMap)) {
      const { namespace } = parseCompositeKey(ck);
      if (namespace && namespace !== "__meta") ns.add(namespace);
    }
    return [...ns].sort();
  }, [stateMap]);

  const set = useCallback(
    (namespace: string, key: string, value: JSONValue, version?: number | string): void => {
      const ck = compositeKey(namespace, key);
      const v = version ?? APP_STATE_VERSION;
      // A pending debounced write must not overwrite this value later
      debouncer.current.cancel(ck);
      setStateMap((prev) => ({ ...prev, [ck]: { value, version: v } }));
      forceUpdate();

      if (dbRef.current) {
        background(
          dbPut(
            dbRef.current,
            STORE.STATE,
            { key: ck, namespace, value, version: v, updatedAt: Date.now() },
            txRef.current
          ),
          "Persisting state"
        );
      }
    },
    [forceUpdate]
  );

  const setDebounced = useCallback(
    (namespace: string, key: string, value: JSONValue, delayMs = 300, version?: number | string): void => {
      const ck = compositeKey(namespace, key);
      // Same version as in set(): otherwise useAppState sees a version mismatch and migrates in a loop
      const v = version ?? APP_STATE_VERSION;
      setStateMap((prev) => ({ ...prev, [ck]: { value, version: v } }));
      forceUpdate();

      debouncer.current.schedule(
        ck,
        () => {
          if (!dbRef.current) return;
          background(
            dbPut(
              dbRef.current,
              STORE.STATE,
              { key: ck, namespace, value, version: v, updatedAt: Date.now() },
              txRef.current
            ),
            "Persisting state"
          );
        },
        delayMs
      );
    },
    [forceUpdate]
  );

  const remove = useCallback(
    (namespace: string, key: string): void => {
      const ck = compositeKey(namespace, key);
      debouncer.current.cancel(ck); // otherwise the pending write brings the entry back
      setStateMap((prev) => {
        const next = { ...prev };
        delete next[ck];
        return next;
      });
      forceUpdate();
      if (dbRef.current) background(dbDelete(dbRef.current, STORE.STATE, ck), "Removing state");
    },
    [forceUpdate]
  );

  const removeNamespace = useCallback(
    async (namespace: string): Promise<void> => {
      debouncer.current.cancelMatching((k) => k.startsWith(prefix));
      const prefix = `${namespace}:`;
      setStateMap((prev) => {
        const next: StateMap = {};
        for (const [k, v] of Object.entries(prev)) {
          if (!k.startsWith(prefix)) next[k] = v;
        }
        return next;
      });
      forceUpdate();
      if (dbRef.current) await dbDeleteByNamespace(dbRef.current, namespace);
    },
    [forceUpdate]
  );

  const clearAll = useCallback(async (): Promise<void> => {
    debouncer.current.cancelMatching(() => true);
    setStateMap({});
    forceUpdate();
    if (dbRef.current) await dbClear(dbRef.current, STORE.STATE);
  }, [forceUpdate]);

  const exportState = useCallback(
    async (namespace?: string): Promise<string> => {
      if (!dbRef.current) {
        const data: Record<string, JSONValue> = {};
        for (const [k, entry] of Object.entries(stateMap)) data[k] = entry.value;
        return JSON.stringify(
          {
            _meta: {
              type: "state",
              version: APP_STATE_VERSION,
              exportedAt: new Date().toISOString(),
              appVersion: getPersistenceConfig().appVersion ?? "unknown",
            },
            data,
          },
          null,
          2
        );
      }
      return exportFromStore(
        dbRef.current,
        STORE.STATE,
        APP_STATE_VERSION,
        txRef.current,
        namespace ? (r) => r.namespace === namespace : (r) => !r.key.startsWith("__meta:")
      );
    },
    [stateMap]
  );

  const importState = useCallback(
    async (json: string, options?: { replace?: boolean; namespace?: string }): Promise<ImportResult> => {
      if (!dbRef.current) throw new Error("Storage not ready");

      const importPrefix = options?.namespace ? `${options.namespace}:` : "";
      debouncer.current.cancelMatching((k) => k.startsWith(importPrefix));
      const result = await importToStore(dbRef.current, STORE.STATE, json, {
        replace: options?.replace,
        version: APP_STATE_VERSION,
        namespace: options?.namespace,
        transformer: txRef.current,
      });

      setStateMap(await loadState(dbRef.current, txRef.current));
      forceUpdate();
      return result;
    },
    [forceUpdate]
  );

  /* ================ Register Migrations (runtime) ================ */

  const registerMigrations = useCallback((entries: MigrationEntry[]): void => {
    const newEntries = entries.filter((e) => !migratedKeys.current.has(e.localStorageKey));
    if (newEntries.length === 0) return;

    migrationEntries.current = [...migrationEntries.current, ...newEntries];

    // Immediately run migration for newly registered entries
    if (dbRef.current) background(runPendingMigrations(), "Migration");
  }, []);

  /* ================ Manual Migration Trigger ================ */

  const migrateFromLocalStorage = useCallback(async (): Promise<{ migrated: string[]; failed: string[] }> => {
    if (!dbRef.current) return { migrated: [], failed: ["Storage not initialized"] };

    // Reset tracking to force re-attempt
    migratedKeys.current.clear();

    const result = await migrateLocalStorageEntries(
      dbRef.current,
      STORE.STATE,
      migrationEntries.current,
      txRef.current
    );
    for (const entry of migrationEntries.current) migratedKeys.current.add(entry.localStorageKey);

    setStateMap(await loadState(dbRef.current, txRef.current));
    forceUpdate();
    return result;
  }, [forceUpdate]);

  /* ================ Cleanup ================ */

  useEffect(
    () => () => {
      debouncer.current.flush();
    },
    []
  );

  /* ================ Context ================ */

  const ctx = useMemo<IAppStateContext>(
    () => ({
      isReady,
      get,
      getRecord,
      set,
      setDebounced,
      remove,
      removeNamespace,
      clearAll,
      getNamespace,
      getAllNamespaces,
      exportState,
      importState,
      registerMigrations,
      migrateFromLocalStorage,
    }),
    [
      isReady,
      get,
      getRecord,
      set,
      setDebounced,
      remove,
      removeNamespace,
      clearAll,
      getNamespace,
      getAllNamespaces,
      exportState,
      importState,
      registerMigrations,
      migrateFromLocalStorage,
    ]
  );

  return <AppStateContext.Provider value={ctx}>{children}</AppStateContext.Provider>;
}

export default AppStateProvider;
