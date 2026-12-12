import React, { createContext, useCallback, useEffect, useMemo, useRef, useState } from "react";
import { JSONObject, JSONValue } from "../../shared/types";
import { getPersistenceConfig } from "../config";
import {
  AppDB,
  dbDelete,
  dbDeleteMany,
  dbGetAll,
  dbPut,
  dbPutMany,
  dbSubscribe,
  ITransformer,
  identityTransformer,
  initDB,
  STORE,
  StoreRecord,
} from "../db/appDB";
import {
  DebounceManager,
  defaultMigrationParser,
  exportFromStore,
  ImportResult,
  importToStore,
} from "../db/persistanceCore";
import { validateValue } from "./validateValue";

/* ======================== Constants =========================== */

export const SETTINGS_VERSION = 1;

/* ======================== Settings Definitions =========================== */

/** IDs of custom renderers that are registered in GuiPanel */
export type SettingsRendererId = "theme" | "themeFolder";

export interface ISettingsParam {
  label?: string;
  default: JSONValue;
  type: string;
  placeholder?: string;
  options?: string | JSONValue[];
  freeSolo?: boolean;
  readOnly?: boolean;
  description?: string;
  group?: string;
  min?: number;
  max?: number;
  step?: number;
  /** Additional search terms for the filter (useful for custom renderers) */
  keywords?: string[];
  cb?: (get: (attr: string) => JSONValue | undefined, set: (attr: string, val: JSONValue) => void) => void;
  validate?: (value: JSONValue) => JSONValue;
  isValid?: (value: JSONValue) => boolean;
}

/* ======================== Context Interface =========================== */

export interface ISettingsContext {
  changed: number;
  isReady: boolean;
  get: (key: string) => JSONValue | undefined;
  getDefault: (key: string) => JSONValue | undefined;
  set: (key: string, value: JSONValue) => void;
  setDebounced: (key: string, value: JSONValue, delayMs?: number) => void;
  resetToDefault: (key: string) => void;
  resetAll: () => Promise<void>;
  getParamList: () => { name: string; param: ISettingsParam }[];
  getChangedCount: () => number;
  exportSettings: () => Promise<string>;
  importSettings: (json: string) => Promise<ImportResult>;
}

/* ======================== Validation =========================== */

export type SettingsDefinitions = Record<string, ISettingsParam>;

const META_PREFIX = "__meta:";
const META_MIGRATED = "__meta:migrated";

const isDefault = (defs: SettingsDefinitions, key: string, value: JSONValue): boolean =>
  JSON.stringify(value) === JSON.stringify(defs[key]?.default);

/** Records -> config object (unknown keys and meta records are dropped). */
function toConfig(records: StoreRecord[], defs: SettingsDefinitions): JSONObject {
  const loaded: JSONObject = {};
  for (const rec of records) {
    if (rec.key.startsWith(META_PREFIX) || !(rec.key in defs)) continue;
    loaded[rec.key] = rec.value;
  }
  return loaded;
}

async function loadConfig(db: AppDB, tx: ITransformer, defs: SettingsDefinitions): Promise<JSONObject> {
  return toConfig(await dbGetAll(db, STORE.SETTINGS, tx), defs);
}

function computeChanges(prev: JSONObject, next: JSONObject): string[] {
  const keys = new Set([...Object.keys(prev), ...Object.keys(next)]);
  const changed: string[] = [];
  for (const k of keys) {
    if (JSON.stringify(prev[k]) !== JSON.stringify(next[k])) changed.push(k);
  }
  return changed;
}

/** One-time import of the old localStorage config, then the meta flag is written. */
async function migrateLegacyLocalStorage(db: AppDB, tx: ITransformer, defs: SettingsDefinitions): Promise<void> {
  const lsKey = getPersistenceConfig().legacy?.localStorageSettingsKey;
  const rawEntry = lsKey ? window.localStorage.getItem(lsKey) : null;
  if (lsKey && rawEntry) {
    const parsed = defaultMigrationParser(rawEntry);
    if (parsed && typeof parsed === "object" && !Array.isArray(parsed)) {
      const records: StoreRecord[] = [];
      for (const [k, v] of Object.entries(parsed as JSONObject)) {
        if (!(k in defs) || v === null || v === undefined) continue;
        const validated = validateValue(v, defs[k]);
        if (validated === undefined || isDefault(defs, k, validated)) continue;
        records.push({ key: k, value: validated, version: SETTINGS_VERSION, updatedAt: Date.now() });
      }
      if (records.length > 0) await dbPutMany(db, STORE.SETTINGS, records, tx);
      window.localStorage.removeItem(lsKey);
    }
  }
  await dbPut(db, STORE.SETTINGS, { key: META_MIGRATED, value: Date.now(), updatedAt: Date.now() });
}

export const SettingsContext = createContext<ISettingsContext | null>(null);

interface Props {
  children: React.ReactNode;
  /** App specific definitions. Must be a stable reference (module constant). */
  definitions: SettingsDefinitions;
  transformer?: ITransformer;
}

export function SettingsProvider({ children, definitions, transformer }: Props): React.ReactElement {
  const tx = transformer ?? identityTransformer;
  const txRef = useRef(tx);
  txRef.current = tx;

  const [config, setConfig] = useState<JSONObject>({});
  // Always the latest config, also between two renders: consecutive set() calls in one tick must not lose updates
  const configRef = useRef<JSONObject>({});
  const [isReady, setIsReady] = useState(false);
  const [changed, setChanged] = useState(0);
  const forceUpdate = useCallback(() => setChanged((c) => c + 1), []);

  const dbRef = useRef<AppDB | null>(null);
  const debouncer = useRef(new DebounceManager());

  const applyConfig = useCallback(
    (next: JSONObject): void => {
      configRef.current = next;
      setConfig(next);
      forceUpdate();
    },
    [forceUpdate]
  );

  /* ================ Init ================ */

  useEffect(() => {
    let cancelled = false;
    let unsubscribe: (() => void) | undefined;

    (async () => {
      let loaded: JSONObject = {};
      try {
        const db = await initDB();
        if (cancelled) return;
        dbRef.current = db;

        // One read is enough: the records also tell whether the legacy migration was already done
        let records = await dbGetAll(db, STORE.SETTINGS, txRef.current);
        if (!records.some((r) => r.key === META_MIGRATED)) {
          await migrateLegacyLocalStorage(db, txRef.current, definitions);
          records = await dbGetAll(db, STORE.SETTINGS, txRef.current);
        }
        if (cancelled) return;
        loaded = toConfig(records, definitions);

        // changes made by other windows / browser clients
        unsubscribe = dbSubscribe(db, STORE.SETTINGS, () => {
          loadConfig(db, txRef.current, definitions)
            .then((reloaded) => {
              if (!cancelled) applyConfig(reloaded);
            })
            .catch((error) => console.error("[SettingsContext] Reload failed:", error));
        });
      } catch (error) {
        // Do not block the UI: continue with defaults (changes are not persisted)
        console.error("[SettingsContext] Initialization failed, using defaults:", error);
        dbRef.current = null;
      }

      if (!cancelled) {
        applyConfig(loaded);
        setIsReady(true);
      }
    })();

    return () => {
      cancelled = true;
      unsubscribe?.();
    };
  }, [definitions, applyConfig]);

  /* ================ Persist helpers ================ */

  const persist = useCallback(async (next: JSONObject, changedKeys: string[]): Promise<void> => {
    const db = dbRef.current;
    if (!db || changedKeys.length === 0) return;

    const toPut: StoreRecord[] = [];
    const toDelete: string[] = [];
    for (const key of changedKeys) {
      if (key in next) {
        toPut.push({ key, value: next[key], version: SETTINGS_VERSION, updatedAt: Date.now() });
      } else {
        toDelete.push(key);
      }
    }

    try {
      await dbPutMany(db, STORE.SETTINGS, toPut, txRef.current);
      await dbDeleteMany(db, STORE.SETTINGS, toDelete);
    } catch (error) {
      console.error("[SettingsContext] Persisting settings failed:", error);
    }
  }, []);

  /**
   * Apply a new config and persist the difference.
   * `forcedKeys`: keys that must be written even if memory is unchanged
   * (a cancelled debounced write may not be on disk yet).
   */
  const commit = useCallback(
    (prev: JSONObject, next: JSONObject, forcedKeys: string[] = []): void => {
      const keys = [...new Set([...computeChanges(prev, next), ...forcedKeys])];
      applyConfig(next);
      void persist(next, keys);
    },
    [applyConfig, persist]
  );

  /* ================ Public API ================ */

  const get = useCallback(
    (key: string): JSONValue | undefined => {
      if (key in config) return config[key];
      if (key in definitions) return definitions[key].default;
      throw new Error(`Setting "${key}" not found.`);
    },
    [config, definitions]
  );

  const getChangedCount = useCallback((): number => Object.keys(config).length, [config]);

  const getDefault = useCallback(
    (key: string): JSONValue | undefined => {
      if (key in definitions) return definitions[key].default;
      throw new Error(`Setting "${key}" not found.`);
    },
    [definitions]
  );

  const set = useCallback(
    (key: string, value: JSONValue): void => {
      const def = definitions[key];
      if (!def) throw new Error(`Setting "${key}" not found.`);

      // Central validation: widgets do not have to validate on their own
      const validated = validateValue(value, def);
      if (validated === undefined) {
        console.warn(`[SettingsContext] Rejected invalid value for "${key}":`, value);
        return;
      }

      // A pending debounced write must not overwrite this value later
      const hadPending = debouncer.current.cancel(key);

      const prev = configRef.current;
      const next: JSONObject = { ...prev, [key]: validated };

      // Run side-effect callbacks
      def.cb?.(
        (attr) => (attr in next ? next[attr] : definitions[attr]?.default),
        (attr, val) => {
          next[attr] = val;
        }
      );

      // Remove defaults
      for (const [k, v] of Object.entries(next)) {
        if (definitions[k] && isDefault(definitions, k, v)) delete next[k];
      }

      commit(prev, next, hadPending ? [key] : []);
    },
    [definitions, commit]
  );

  const setDebounced = useCallback(
    (key: string, value: JSONValue, delayMs = 300): void => {
      const def = definitions[key];
      if (!def) throw new Error(`Setting "${key}" not found.`);

      const validated = validateValue(value, def);
      if (validated === undefined) {
        console.warn(`[SettingsContext] Rejected invalid value for "${key}":`, value);
        return;
      }

      const next: JSONObject = { ...configRef.current, [key]: validated };
      if (isDefault(definitions, key, validated)) delete next[key];
      applyConfig(next);

      debouncer.current.schedule(
        key,
        () => {
          const db = dbRef.current;
          if (!db) return;
          const write = isDefault(definitions, key, validated)
            ? dbDelete(db, STORE.SETTINGS, key)
            : dbPut(
                db,
                STORE.SETTINGS,
                { key, value: validated, version: SETTINGS_VERSION, updatedAt: Date.now() },
                txRef.current
              );
          write.catch((error) => console.error("[SettingsContext] Persisting setting failed:", error));
        },
        delayMs
      );
    },
    [definitions, applyConfig]
  );

  const resetToDefault = useCallback(
    (key: string): void => {
      const def = definitions[key];
      if (!def) throw new Error(`Setting "${key}" not found.`);

      const hadPending = debouncer.current.cancel(key);
      const prev = configRef.current;
      const next = { ...prev };
      delete next[key];

      // Run callback with default
      def.cb?.(
        (attr) => (attr in next ? next[attr] : definitions[attr]?.default),
        (attr, val) => {
          if (!isDefault(definitions, attr, val)) next[attr] = val;
          else delete next[attr];
        }
      );

      commit(prev, next, hadPending ? [key] : []);
    },
    [definitions, commit]
  );

  const resetAll = useCallback(async (): Promise<void> => {
    debouncer.current.cancelMatching(() => true);
    if (dbRef.current) {
      // Keep meta keys
      const all = await dbGetAll(dbRef.current, STORE.SETTINGS);
      const toDelete = all.filter((r) => !r.key.startsWith(META_PREFIX)).map((r) => r.key);
      if (toDelete.length > 0) await dbDeleteMany(dbRef.current, STORE.SETTINGS, toDelete);
    }
    applyConfig({});
  }, [applyConfig]);

  const exportSettings = useCallback(async (): Promise<string> => {
    if (!dbRef.current) {
      return JSON.stringify(
        {
          _meta: {
            type: "settings",
            version: SETTINGS_VERSION,
            exportedAt: new Date().toISOString(),
            appVersion: getPersistenceConfig().appVersion ?? "unknown",
          },
          data: configRef.current,
        },
        null,
        2
      );
    }
    return exportFromStore(
      dbRef.current,
      STORE.SETTINGS,
      SETTINGS_VERSION,
      txRef.current,
      (r) => !r.key.startsWith(META_PREFIX)
    );
  }, []);

  const importSettings = useCallback(
    async (json: string): Promise<ImportResult> => {
      if (!dbRef.current) throw new Error("DB not ready");

      // Pending writes would overwrite the imported values
      debouncer.current.cancelMatching(() => true);

      const result = await importToStore(dbRef.current, STORE.SETTINGS, json, {
        replace: true,
        version: SETTINGS_VERSION,
        transformer: txRef.current,
        validate: (key, value) => {
          if (!(key in definitions)) return undefined;
          const validated = validateValue(value, definitions[key]);
          if (validated === undefined || isDefault(definitions, key, validated)) return undefined;
          return validated;
        },
      });

      applyConfig(await loadConfig(dbRef.current, txRef.current, definitions));
      return result;
    },
    [definitions, applyConfig]
  );

  const getParamList = useCallback(
    () => Object.keys(definitions).map((name) => ({ name, param: definitions[name] })),
    [definitions]
  );

  /* ================ Memo ================ */

  const ctx = useMemo<ISettingsContext>(
    () => ({
      changed,
      isReady,
      get,
      getDefault,
      set,
      setDebounced,
      resetToDefault,
      resetAll,
      getParamList,
      getChangedCount,
      exportSettings,
      importSettings,
    }),
    [
      changed,
      isReady,
      get,
      getDefault,
      set,
      setDebounced,
      resetToDefault,
      resetAll,
      getParamList,
      getChangedCount,
      exportSettings,
      importSettings,
    ]
  );

  /* ================ Cleanup ================ */

  useEffect(
    () => () => {
      debouncer.current.flush();
    },
    []
  );

  return <SettingsContext.Provider value={ctx}>{children}</SettingsContext.Provider>;
}

export default SettingsProvider;
