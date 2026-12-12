import React, { createContext, useCallback, useEffect, useMemo, useRef, useState } from "react";
import { JSONObject, JSONValue } from "../../shared/types";
import { getPersistenceConfig } from "../config";
import {
  AppDB,
  dbDelete,
  dbDeleteMany,
  dbGet,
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
  MIN_VERSION_DAEMON: string;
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

function validateValue(value: JSONValue, def: ISettingsParam): JSONValue | undefined {
  switch (def.type) {
    case "number":
    case "numberX": {
      const n = Number(value);
      if (Number.isNaN(n)) return undefined;
      if (def.min !== undefined && n < def.min) return undefined;
      if (def.max !== undefined && n > def.max) return undefined;
      return n;
    }
    case "boolean":
      if (typeof value === "boolean") return value;
      if (value === "true") return true;
      if (value === "false") return false;
      return undefined;
    case "string":
      if (typeof value !== "string") return undefined;
      if (def.options && !def.freeSolo && !(def.options as JSONValue[]).includes(value)) return undefined;
      break;
    case "string[]":
      if (!Array.isArray(value) || !value.every((v) => typeof v === "string")) return undefined;
      break;
    case "none":
    case "button":
      break;
  }

  let result = value;
  if (def.validate) result = def.validate(value);
  if (def.isValid && !def.isValid(result)) return undefined;
  return result;
}

function computeChanges(prev: JSONObject, next: JSONObject): string[] {
  const keys = new Set([...Object.keys(prev), ...Object.keys(next)]);
  const changed: string[] = [];
  for (const k of keys) {
    if (JSON.stringify(prev[k]) !== JSON.stringify(next[k])) changed.push(k);
  }
  return changed;
}

export type SettingsDefinitions = Record<string, ISettingsParam>;

export interface SettingsProviderProps {
  children: React.ReactNode;
  /** App specific definitions. Must be a stable reference (module constant). */
  definitions: SettingsDefinitions;
  /** Format version stored with each record */
  version?: number;
  transformer?: ITransformer;
}

// former module functions get the definitions as parameter
const isDefault = (defs: SettingsDefinitions, key: string, value: JSONValue): boolean =>
  JSON.stringify(value) === JSON.stringify(defs[key]?.default);

/* ======================== Provider =========================== */

async function loadConfig(db: AppDB, tx: ITransformer, defs: SettingsDefinitions): Promise<JSONObject> {
  const loaded: JSONObject = {};
  for (const rec of await dbGetAll(db, STORE.SETTINGS, tx)) {
    if (rec.key.startsWith("__meta:") || !(rec.key in defs)) continue;
    loaded[rec.key] = rec.value;
  }
  return loaded;
}

export const SettingsContext = createContext<ISettingsContext | null>(null);

interface Props {
  children: React.ReactNode;
  /** App specific definitions. Must be a stable reference (module constant). */
  definitions: SettingsDefinitions;
  transformer?: ITransformer;
}

export function SettingsProvider({ children, definitions, transformer }: Props): React.ReactElement {
  const MIN_VERSION_DAEMON = "5.13.0";
  const tx = transformer ?? identityTransformer;
  const txRef = useRef(tx);
  txRef.current = tx;

  const [config, setConfig] = useState<JSONObject>({});
  const [isReady, setIsReady] = useState(false);
  const [changed, setChanged] = useState(0);
  const forceUpdate = useCallback(() => setChanged((c) => c + 1), []);

  const dbRef = useRef<AppDB | null>(null);
  const debouncer = useRef(new DebounceManager());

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

        // Auto-migrate localStorage
        const meta = await dbGet(db, STORE.SETTINGS, "__meta:migrated");
        if (!meta) {
          const lsKey = getPersistenceConfig().legacy?.localStorageSettingsKey;
          const rawEntry = lsKey ? window.localStorage.getItem(lsKey) : null;
          if (rawEntry) {
            const parsed = defaultMigrationParser(rawEntry);
            if (parsed && typeof parsed === "object" && !Array.isArray(parsed)) {
              const bulk = parsed as JSONObject;
              const records: StoreRecord[] = [];
              for (const [k, v] of Object.entries(bulk)) {
                if (!(k in definitions) || v === null || v === undefined) continue;
                const validated = validateValue(v, definitions[k]);
                if (validated === undefined || isDefault(definitions, k, validated)) continue;
                records.push({ key: k, value: validated, version: SETTINGS_VERSION, updatedAt: Date.now() });
              }
              if (records.length > 0) await dbPutMany(db, STORE.SETTINGS, records, txRef.current);
              if (lsKey) window.localStorage.removeItem(lsKey);
            }
          }
          await dbPut(db, STORE.SETTINGS, { key: "__meta:migrated", value: Date.now(), updatedAt: Date.now() });
        }

        loaded = await loadConfig(db, txRef.current, definitions);
        if (cancelled) return;

        // changes made by other windows / browser clients
        unsubscribe = dbSubscribe(db, STORE.SETTINGS, () => {
          loadConfig(db, txRef.current, definitions)
            .then((config) => {
              if (cancelled) return;
              setConfig(config);
              forceUpdate();
            })
            .catch((error) => console.error("[SettingsContext] Reload failed:", error));
        });
      } catch (error) {
        // Do not block the UI: continue with defaults (changes are not persisted)
        console.error("[SettingsContext] Initialization failed, using defaults:", error);
        dbRef.current = null;
      }

      if (!cancelled) {
        setConfig(loaded);
        setIsReady(true);
      }
    })();

    return () => {
      cancelled = true;
      unsubscribe?.();
    };
  }, [forceUpdate, definitions]);

  /* ================ Persist helpers ================ */

  async function persist(newConfig: JSONObject, changedKeys: string[]): Promise<void> {
    const db = dbRef.current;
    if (!db || changedKeys.length === 0) return;

    const toPut: StoreRecord[] = [];
    const toDelete: string[] = [];
    for (const key of changedKeys) {
      if (key in newConfig) {
        toPut.push({ key, value: newConfig[key], version: SETTINGS_VERSION, updatedAt: Date.now() });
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
  }

  /* ================ Public API ================ */

  const get = useCallback(
    (key: string): JSONValue | undefined => {
      if (key in config) return config[key];
      if (key in definitions) return definitions[key].default;
      throw new Error(`Setting "${key}" not found.`);
    },
    [config, definitions]
  );

  const getChangedCount = useCallback((): number => {
    return Object.keys(config).length;
  }, [config]);

  const getDefault = useCallback(
    (key: string): JSONValue | undefined => {
      if (key in definitions) return definitions[key].default;
      throw new Error(`Setting "${key}" not found.`);
    },
    [definitions]
  );

  const set = useCallback(
    (key: string, value: JSONValue): void => {
      if (!definitions[key]) throw new Error(`Setting "${key}" not found.`);

      const next: JSONObject = { ...config, [key]: value };

      // Run side-effect callbacks
      definitions[key].cb?.(
        (attr) => (attr in next ? next[attr] : definitions[attr]?.default),
        (attr, val) => {
          next[attr] = val;
        }
      );

      // Remove defaults
      for (const [k, v] of Object.entries(next)) {
        if (definitions[k] && isDefault(definitions, k, v)) delete next[k];
      }

      const changed = computeChanges(config, next);
      setConfig(next);
      forceUpdate();
      void persist(next, changed);
    },
    [config, forceUpdate, definitions]
  );

  const setDebounced = useCallback(
    (key: string, value: JSONValue, delayMs = 300): void => {
      if (!definitions[key]) throw new Error(`Setting "${key}" not found.`);

      setConfig((prev) => {
        const next = { ...prev, [key]: value };
        if (isDefault(definitions, key, value)) delete next[key];
        return next;
      });
      forceUpdate();

      debouncer.current.schedule(
        key,
        () => {
          const db = dbRef.current;
          if (!db) return;
          const write = isDefault(definitions, key, value)
            ? dbDelete(db, STORE.SETTINGS, key)
            : dbPut(
                db,
                STORE.SETTINGS,
                { key, value, version: SETTINGS_VERSION, updatedAt: Date.now() },
                txRef.current
              );
          write.catch((error) => console.error("[SettingsContext] Persisting setting failed:", error));
        },
        delayMs
      );
    },
    [forceUpdate, definitions]
  );

  const resetToDefault = useCallback(
    (key: string): void => {
      if (!definitions[key]) throw new Error(`Setting "${key}" not found.`);

      const next = { ...config };
      delete next[key];

      // Run callback with default
      definitions[key].cb?.(
        (attr) => (attr in next ? next[attr] : definitions[attr]?.default),
        (attr, val) => {
          if (!isDefault(definitions, attr, val)) next[attr] = val;
          else delete next[attr];
        }
      );

      const changed = computeChanges(config, next);
      setConfig(next);
      forceUpdate();
      void persist(next, changed);
    },
    [config, forceUpdate, definitions]
  );

  const resetAll = useCallback(async (): Promise<void> => {
    if (dbRef.current) {
      // Keep meta keys
      const all = await dbGetAll(dbRef.current, STORE.SETTINGS);
      const toDelete = all.filter((r) => !r.key.startsWith("__meta:")).map((r) => r.key);
      if (toDelete.length > 0) await dbDeleteMany(dbRef.current, STORE.SETTINGS, toDelete);
    }
    setConfig({});
    forceUpdate();
  }, [forceUpdate]);

  const exportSettings = useCallback(async (): Promise<string> => {
    if (!dbRef.current)
      return JSON.stringify(
        {
          _meta: {
            type: "settings",
            version: SETTINGS_VERSION,
            exportedAt: new Date().toISOString(),
            appVersion: getPersistenceConfig().appVersion,
          },
          data: config,
        },
        null,
        2
      );
    return exportFromStore(
      dbRef.current,
      STORE.SETTINGS,
      SETTINGS_VERSION,
      txRef.current,
      (r) => !r.key.startsWith("__meta:")
    );
  }, [config]);

  const importSettings = useCallback(
    async (json: string): Promise<ImportResult> => {
      if (!dbRef.current) throw new Error("DB not ready");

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

      // Reload
      // Reload
      const loaded = await loadConfig(dbRef.current, txRef.current, definitions);
      setConfig(loaded);
      forceUpdate();

      return result;
    },
    [forceUpdate, definitions]
  );

  const getParamList = useCallback(
    () => Object.keys(definitions).map((name) => ({ name, param: definitions[name] })),
    [definitions]
  );

  /* ================ Memo ================ */

  const ctx = useMemo<ISettingsContext>(
    () => ({
      MIN_VERSION_DAEMON,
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
