import React, { createContext, useCallback, useEffect, useMemo, useRef, useState } from "react";
import type { JSONObject, JSONValue } from "../../shared";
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
import { computeChanges, DefResolver, isDefaultValue, sameValue, sanitizeConfig } from "./configModel";
import { HISTORY_LENGTH, historyKey, META_PREFIX, makeKey, parseStoredKey } from "./keys";
import type { ISettingsParam, PluginParams, SettingListItem, SettingScope, SettingsDefinitions } from "./settingsTypes";
import { validateValue } from "./validateValue";

export { makeKey, parseKey } from "./keys";
export type { ISettingsParam, PluginParams, SettingListItem, SettingScope, SettingsDefinitions } from "./settingsTypes";

export const SETTINGS_VERSION = 1;
/** Pass this as scope to a callback get/set to address a global (non plugin) setting. */
export const GLOBAL_SCOPE = null;

const META_MIGRATED = "__meta:migrated";

export interface ISettingsContext {
  /** Counter, incremented on every change of a global setting */
  changed: number;
  /** Counter, incremented on every change of a plugin setting or a plugin registration */
  changedPlugin: number;
  isReady: boolean;
  pluginParams: PluginParams;
  get: (attribute: string, pluginId?: string) => JSONValue | undefined;
  getDefault: (attribute: string, pluginId?: string) => JSONValue | undefined;
  set: (attribute: string, value: JSONValue, pluginId?: string) => void;
  /** Updates the UI immediately, persists after a delay (default 300 ms) */
  setDebounced: (attribute: string, value: JSONValue, delayMs?: number, pluginId?: string) => void;
  resetToDefault: (attribute: string, pluginId?: string) => void;
  /** Without pluginId: everything (global values, plugin values and histories) */
  resetAll: (pluginId?: string) => Promise<void>;
  getParamList: (pluginId?: string) => SettingListItem[];
  getChangedCount: (pluginId?: string) => number;
  addHistory: (attribute: string, value: JSONValue, pluginId?: string) => void;
  remHistory: (attribute: string, value: JSONValue, pluginId?: string) => void;
  getHistory: (attribute: string, pluginId?: string) => JSONValue[];
  addPluginParameters: (pluginId: string, parameters: SettingsDefinitions) => void;
  removePluginParameters: (pluginId: string, purgeValues?: boolean) => Promise<void>;
  getPluginParameters: (pluginId: string) => SettingsDefinitions;
  exportSettings: () => Promise<string>;
  importSettings: (json: string) => Promise<ImportResult>;
}

const notFound = (attribute: string, pluginId?: string): Error =>
  new Error(`Setting "${attribute}"${pluginId ? ` of plugin "${pluginId}"` : ""} not found.`);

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
        if (validated === undefined || isDefaultValue(defs[k], validated)) continue;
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
  const txRef = useRef<ITransformer>(transformer ?? identityTransformer);
  txRef.current = transformer ?? identityTransformer;

  const [config, setConfig] = useState<JSONObject>({});
  // Always the latest config, also between two renders: consecutive set() calls in one tick must not lose updates
  const configRef = useRef<JSONObject>({});
  const [pluginParams, setPluginParams] = useState<PluginParams>({});
  const pluginParamsRef = useRef<PluginParams>({});
  const [isReady, setIsReady] = useState(false);
  const [changed, setChanged] = useState(0);
  const [changedPlugin, setChangedPlugin] = useState(0);

  const dbRef = useRef<AppDB | null>(null);
  const debouncer = useRef(new DebounceManager());

  /* ================ internal helpers ================ */

  const resolveDef = useCallback<DefResolver>(
    (attribute, pluginId) => (pluginId ? pluginParamsRef.current[pluginId]?.[attribute] : definitions[attribute]),
    [definitions]
  );

  /** Increment the counters. Without keys both are incremented. */
  const bump = useCallback((keys?: string[]): void => {
    let global = !keys;
    let plugin = !keys;
    for (const key of keys ?? []) {
      if (parseStoredKey(key).pluginId) plugin = true;
      else global = true;
    }
    if (global) setChanged((c) => c + 1);
    if (plugin) setChangedPlugin((c) => c + 1);
  }, []);

  const applyConfig = useCallback(
    (next: JSONObject, keys?: string[]): void => {
      configRef.current = next;
      setConfig(next);
      bump(keys);
    },
    [bump]
  );

  const buildConfig = useCallback(
    (records: StoreRecord[]): JSONObject => {
      const raw: JSONObject = {};
      for (const rec of records) {
        if (!rec.key.startsWith(META_PREFIX)) raw[rec.key] = rec.value;
      }
      return sanitizeConfig(raw, resolveDef);
    },
    [resolveDef]
  );

  const loadConfig = useCallback(
    async (db: AppDB): Promise<JSONObject> => buildConfig(await dbGetAll(db, STORE.SETTINGS, txRef.current)),
    [buildConfig]
  );

  const persist = useCallback(async (next: JSONObject, changedKeys: string[]): Promise<void> => {
    const db = dbRef.current;
    if (!db || changedKeys.length === 0) return;

    const toPut: StoreRecord[] = [];
    const toDelete: string[] = [];
    for (const key of changedKeys) {
      if (key in next) toPut.push({ key, value: next[key], version: SETTINGS_VERSION, updatedAt: Date.now() });
      else toDelete.push(key);
    }
    try {
      await dbPutMany(db, STORE.SETTINGS, toPut, txRef.current);
      await dbDeleteMany(db, STORE.SETTINGS, toDelete);
    } catch (error) {
      console.error("[SettingsContext] Persisting settings failed:", error);
    }
  }, []);

  /**
   * Prune (validate, drop defaults), apply and persist the difference.
   * `forcedKeys`: keys that must be written even if memory is unchanged
   * (a cancelled debounced write may not be on disk yet).
   */
  const commit = useCallback(
    (next: JSONObject, forcedKeys: string[] = []): void => {
      const pruned = sanitizeConfig(next, resolveDef);
      const keys = [...new Set([...computeChanges(configRef.current, pruned), ...forcedKeys])];
      if (keys.length === 0) return;
      applyConfig(pruned, keys);
      void persist(pruned, keys);
    },
    [applyConfig, persist, resolveDef]
  );

  /** Runs the cb of a parameter. A scope that is not given defaults to the scope of the parameter itself. */
  const runCallback = useCallback(
    (def: ISettingsParam, next: JSONObject, ownScope?: string): void => {
      if (!def.cb) return;
      const resolveScope = (scope: SettingScope): string | undefined =>
        scope === undefined ? ownScope : (scope ?? undefined);

      def.cb(
        (attribute, scope) => {
          const sc = resolveScope(scope);
          const key = makeKey(attribute, sc);
          return key in next ? next[key] : resolveDef(attribute, sc)?.default;
        },
        (attribute, value, scope) => {
          next[makeKey(attribute, resolveScope(scope))] = value;
        }
      );
    },
    [resolveDef]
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
        loaded = buildConfig(records);

        // changes made by other windows / browser clients
        unsubscribe = dbSubscribe(db, STORE.SETTINGS, () => {
          loadConfig(db)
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
  }, [definitions, applyConfig, buildConfig, loadConfig]);

  /* ================ Public API ================ */

  const get = useCallback(
    (attribute: string, pluginId?: string): JSONValue | undefined => {
      const key = makeKey(attribute, pluginId);
      if (key in config) return config[key];
      const def = resolveDef(attribute, pluginId);
      if (def) return def.default;
      throw notFound(attribute, pluginId);
    },
    [config, resolveDef]
  );

  const getDefault = useCallback(
    (attribute: string, pluginId?: string): JSONValue | undefined => {
      const def = resolveDef(attribute, pluginId);
      if (def) return def.default;
      throw notFound(attribute, pluginId);
    },
    [resolveDef]
  );

  const set = useCallback(
    (attribute: string, value: JSONValue, pluginId?: string): void => {
      const def = resolveDef(attribute, pluginId);
      if (!def) throw notFound(attribute, pluginId);

      // Central validation: widgets do not have to validate on their own
      const validated = validateValue(value, def);
      if (validated === undefined) {
        console.warn(`[SettingsContext] Rejected invalid value for "${makeKey(attribute, pluginId)}":`, value);
        return;
      }

      const key = makeKey(attribute, pluginId);
      // A pending debounced write must not overwrite this value later
      const hadPending = debouncer.current.cancel(key);
      const next: JSONObject = { ...configRef.current, [key]: validated };
      runCallback(def, next, pluginId);
      commit(next, hadPending ? [key] : []);
    },
    [commit, resolveDef, runCallback]
  );

  const setDebounced = useCallback(
    (attribute: string, value: JSONValue, delayMs = 300, pluginId?: string): void => {
      const def = resolveDef(attribute, pluginId);
      if (!def) throw notFound(attribute, pluginId);

      const validated = validateValue(value, def);
      if (validated === undefined) {
        console.warn(`[SettingsContext] Rejected invalid value for "${makeKey(attribute, pluginId)}":`, value);
        return;
      }

      const key = makeKey(attribute, pluginId);
      const next: JSONObject = { ...configRef.current };
      if (isDefaultValue(def, validated)) delete next[key];
      else next[key] = validated;
      applyConfig(next, [key]);

      debouncer.current.schedule(
        key,
        () => {
          const db = dbRef.current;
          if (!db) return;
          const write = isDefaultValue(def, validated)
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
    [applyConfig, resolveDef]
  );

  const resetToDefault = useCallback(
    (attribute: string, pluginId?: string): void => {
      const def = resolveDef(attribute, pluginId);
      if (!def) throw notFound(attribute, pluginId);

      const key = makeKey(attribute, pluginId);
      const hadPending = debouncer.current.cancel(key);
      const next: JSONObject = { ...configRef.current };
      delete next[key];
      runCallback(def, next, pluginId);
      commit(next, hadPending ? [key] : []);
    },
    [commit, resolveDef, runCallback]
  );

  const resetAll = useCallback(
    async (pluginId?: string): Promise<void> => {
      const db = dbRef.current;

      if (pluginId) {
        debouncer.current.cancelMatching((k) => parseStoredKey(k).pluginId === pluginId);
        const next: JSONObject = {};
        for (const [key, value] of Object.entries(configRef.current)) {
          if (parseStoredKey(key).pluginId !== pluginId) next[key] = value;
        }
        const keys = computeChanges(configRef.current, next);
        applyConfig(next, keys);
        if (db) {
          // delete by the store content: a cancelled debounced write may leave a value that memory no longer has
          const stored = await dbGetAll(db, STORE.SETTINGS);
          const toDelete = stored.filter((r) => parseStoredKey(r.key).pluginId === pluginId).map((r) => r.key);
          await dbDeleteMany(db, STORE.SETTINGS, toDelete);
        }
        setChangedPlugin((c) => c + 1);
        return;
      }

      debouncer.current.cancelMatching(() => true);
      if (db) {
        // Keep meta keys
        const all = await dbGetAll(db, STORE.SETTINGS);
        const toDelete = all.filter((r) => !r.key.startsWith(META_PREFIX)).map((r) => r.key);
        await dbDeleteMany(db, STORE.SETTINGS, toDelete);
      }
      applyConfig({});
    },
    [applyConfig]
  );

  const getChangedCount = useCallback(
    (pluginId?: string): number =>
      Object.keys(config).filter((key) => {
        const parsed = parseStoredKey(key);
        return parsed.kind === "value" && parsed.pluginId === pluginId;
      }).length,
    [config]
  );

  const getParamList = useCallback(
    (pluginId?: string): SettingListItem[] => {
      const source = pluginId ? pluginParams[pluginId] : definitions;
      if (!source) return [];
      return Object.keys(source).map((name) => ({ name, param: source[name] }));
    },
    [pluginParams, definitions]
  );

  /* ================ History ================ */

  const addHistory = useCallback(
    (attribute: string, value: JSONValue, pluginId?: string): void => {
      const def = resolveDef(attribute, pluginId);
      if (!def) throw notFound(attribute, pluginId);
      if (isDefaultValue(def, value)) return;
      const hKey = historyKey(attribute, pluginId);
      const current = (configRef.current[hKey] as JSONValue[] | undefined) ?? [];
      const list = [...current.filter((item) => !sameValue(item, value)), value].slice(-HISTORY_LENGTH);
      commit({ ...configRef.current, [hKey]: list });
    },
    [commit, resolveDef]
  );

  const remHistory = useCallback(
    (attribute: string, value: JSONValue, pluginId?: string): void => {
      const hKey = historyKey(attribute, pluginId);
      const current = configRef.current[hKey] as JSONValue[] | undefined;
      if (!current) return;
      const next: JSONObject = { ...configRef.current };
      const list = current.filter((item) => !sameValue(item, value));
      if (list.length > 0) next[hKey] = list;
      else delete next[hKey];
      commit(next);
    },
    [commit]
  );

  const getHistory = useCallback(
    (attribute: string, pluginId?: string): JSONValue[] =>
      (config[historyKey(attribute, pluginId)] as JSONValue[] | undefined) ?? [],
    [config]
  );

  /* ================ Plugins ================ */

  const addPluginParameters = useCallback(
    (pluginId: string, parameters: SettingsDefinitions): void => {
      const valid: SettingsDefinitions = {};
      for (const [name, param] of Object.entries(parameters)) {
        // ":" is the separator of the storage key
        if (name.includes(":")) {
          console.warn(`[SettingsContext] Ignoring parameter "${name}" of plugin "${pluginId}": ":" is not allowed`);
          continue;
        }
        valid[name] = param;
      }
      pluginParamsRef.current = { ...pluginParamsRef.current, [pluginId]: valid };
      setPluginParams(pluginParamsRef.current);
      // re-validate the values stored for this plugin now that the definitions are known
      commit({ ...configRef.current });
      setChangedPlugin((c) => c + 1);
    },
    [commit]
  );

  const removePluginParameters = useCallback(
    async (pluginId: string, purgeValues = false): Promise<void> => {
      const { [pluginId]: _removed, ...rest } = pluginParamsRef.current;
      pluginParamsRef.current = rest;
      setPluginParams(rest);
      if (purgeValues) await resetAll(pluginId);
      setChangedPlugin((c) => c + 1);
    },
    [resetAll]
  );

  const getPluginParameters = useCallback(
    (pluginId: string): SettingsDefinitions => pluginParams[pluginId] ?? {},
    [pluginParams]
  );

  /* ================ Export / Import ================ */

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
      const db = dbRef.current;
      if (!db) throw new Error("DB not ready");

      // Pending writes would overwrite the imported values
      debouncer.current.cancelMatching(() => true);

      const result = await importToStore(db, STORE.SETTINGS, json, {
        replace: true,
        version: SETTINGS_VERSION,
        transformer: txRef.current,
        validate: (key, value) => {
          const parsed = parseStoredKey(key);
          if (parsed.kind === "meta") return undefined;
          if (parsed.kind === "history") {
            return Array.isArray(value) && value.length > 0 ? value.slice(-HISTORY_LENGTH) : undefined;
          }
          const def = resolveDef(parsed.attribute, parsed.pluginId);
          // keep plugin values without definition, they are validated on registration
          if (!def) return parsed.pluginId ? value : undefined;
          const validated = validateValue(value, def);
          if (validated === undefined || isDefaultValue(def, validated)) return undefined;
          return validated;
        },
      });

      applyConfig(await loadConfig(db));
      return result;
    },
    [applyConfig, loadConfig, resolveDef]
  );

  /* ================ Memo ================ */

  const ctx = useMemo<ISettingsContext>(
    () => ({
      changed,
      changedPlugin,
      isReady,
      pluginParams,
      get,
      getDefault,
      set,
      setDebounced,
      resetToDefault,
      resetAll,
      getParamList,
      getChangedCount,
      addHistory,
      remHistory,
      getHistory,
      addPluginParameters,
      removePluginParameters,
      getPluginParameters,
      exportSettings,
      importSettings,
    }),
    [
      changed,
      changedPlugin,
      isReady,
      pluginParams,
      get,
      getDefault,
      set,
      setDebounced,
      resetToDefault,
      resetAll,
      getParamList,
      getChangedCount,
      addHistory,
      remHistory,
      getHistory,
      addPluginParameters,
      removePluginParameters,
      getPluginParameters,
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
