import { useCallback, useEffect, useMemo, useRef } from "react";
import { JSONValue } from "../../shared";
import { useAppStateContext } from "./useAppStateContext";

/* ======================== Types =========================== */

/**
 * Converts between any type T and JSONValue for IndexedDB persistence.
 * Required when T is not natively JSON-serializable (e.g. Set, Map, Date, class instances).
 *
 * If T is already JSON-compatible (primitives, plain objects, arrays), no serializer is needed.
 *
 * @example
 * const dateSerializer: Serializer<Date> = {
 *   serialize: (d) => d.toISOString(),
 *   deserialize: (raw) => new Date(raw as string),
 * };
 *
 * @example
 * const setSerializer: Serializer<Set<string>> = {
 *   serialize: (s) => [...s],
 *   deserialize: (raw) => new Set(raw as string[]),
 * };
 */
export interface Serializer<T> {
  /** Convert T → JSONValue before writing to DB. */
  serialize: (value: T) => JSONValue;
  /** Convert JSONValue → T after reading from DB. */
  deserialize: (raw: JSONValue) => T;
}

/**
 * Migration function called when the stored version does not match the current version.
 *
 * The input is always the raw JSONValue from the database (before deserialization).
 * The output is the migrated value as T (your application type).
 *
 * If a serializer is provided, the hook will call `serializer.serialize(migratedT)`
 * before persisting the migrated value back to the DB.
 *
 * Return `undefined` to discard the stored value and fall back to `defaultValue`.
 *
 * @param oldValue - The raw JSONValue as stored in IndexedDB.
 * @param oldVersion - The version tag stored alongside the value.
 *                     `undefined` if the entry was stored without a version
 *                     (e.g. migrated from localStorage).
 * @returns The migrated value as T, or undefined to discard.
 *
 * @example
 * migrate: (oldValue, oldVersion) => {
 *   if (oldVersion === 1) {
 *     const old = oldValue as OldFormat;
 *     return { ...old, newField: "default" }; // → CurrentFormat (T)
 *   }
 *   return undefined; // unknown version → use defaultValue
 * }
 */
export type MigrateFn<T> = (oldValue: JSONValue, oldVersion: number | string | undefined) => T | undefined;

/**
 * Setter type that supports both direct values and functional updates,
 * matching the React useState API.
 *
 * Note: because functional updates are detected via `typeof === "function"`,
 * storing a function as T itself is not supported.
 *
 * @example
 * // Direct value
 * set(newItems);
 *
 * @example
 * // Functional update
 * set((prev) => [...prev, newItem]);
 */
export type AppStateSetter<T> = (valueOrUpdater: T | ((prev: T) => T)) => void;

/**
 * Configuration options for useAppState.
 *
 * @template T - The application-level type stored by this hook.
 *               Can be any type; provide a `serializer` if T is not JSON-native.
 */
export interface UseAppStateOptions<T> {
  /**
   * If true, DB writes are debounced.
   * In-memory state and cross-tab sync update immediately;
   * only the IndexedDB write is delayed.
   * Useful for sliders, drag-resize, or other high-frequency updates.
   */
  debounce?: boolean;

  /** Debounce delay in milliseconds. Default: 300. */
  debounceMs?: number;

  /**
   * Current schema version for this entry.
   * When the stored version differs from this value, `migrate` is called.
   * If undefined, no version tracking or migration is performed.
   */
  version?: number | string;

  /**
   * Custom serializer for non-JSON-compatible types.
   * If not provided, T is stored/read via direct cast (must be JSON-compatible).
   */
  serializer?: Serializer<T>;

  /**
   * Migration function for version upgrades.
   * Called when `stored.version !== options.version`.
   *
   * Also called during `importJSON()` if the imported file has a different version.
   *
   * @see MigrateFn
   */
  migrate?: MigrateFn<T>;

  /**
   * Automatically migrate a value from localStorage on first app start.
   * The localStorage entry is removed after successful migration.
   *
   * This registration is idempotent — calling it multiple times with the
   * same key has no additional effect.
   */
  migrateFrom?: {
    /** The localStorage key to read and migrate from. */
    localStorageKey: string;
    /**
     * Optional parser for the raw localStorage string.
     * Default: JSON.parse with automatic detection of the
     * `{ version, value }` wrapper used by the old useLocalStorage hook.
     */
    parse?: (raw: string) => JSONValue | undefined;
  };
}

/**
 * Named (object) shape of the useAppState result.
 *
 * @template T - The application-level type.
 */
export interface UseAppStateReturn<T> {
  /** Current value. Falls back to `defaultValue` if nothing is stored or migration fails. */
  value: T;

  /**
   * Persist a new value. Supports both direct values and functional updates
   * (same API as React's useState setter).
   * Respects debounce and version options.
   *
   * The function identity is stable as long as `namespace` and `key` do not change,
   * so it is safe to use as a `useEffect` dependency.
   *
   * Writes that would store a deep-equal payload are skipped (no-op guard).
   *
   * @example
   * // Direct value
   * set([...items, newItem]);
   *
   * @example
   * // Functional update (receives current value)
   * set((prev) => [...prev, newItem].sort((a, b) => a.name.localeCompare(b.name)));
   */
  set: AppStateSetter<T>;

  /** Remove the stored entry. Next read will return `defaultValue`. */
  remove: () => void;

  /**
   * Export this single entry as a JSON string.
   * Includes metadata (namespace, key, version, timestamp).
   * Can be saved to a file and later imported via `importJSON()`.
   */
  exportJSON: () => string;

  /**
   * Import a value from a JSON string (e.g. from a file).
   * Supports both the wrapped format from `exportJSON()` and raw JSON values.
   *
   * If the imported version differs from the current version,
   * the `migrate` function is called automatically.
   *
   * @returns true on success, false on parse/validation/migration failure.
   */
  importJSON: (json: string) => boolean;
}

/**
 * Hybrid return type of useAppState: usable as a tuple (like React's useState)
 * AND as a named object with the extra helpers.
 *
 * @template T - The application-level type.
 *
 * @example
 * // Tuple destructuring (useState-like)
 * const [overlays, setOverlays] = useAppState<string[]>("map", "overlays", []);
 *
 * @example
 * // Named destructuring (full API)
 * const { value, set, remove, exportJSON, importJSON } =
 *   useAppState<string[]>("map", "overlays", []);
 */
export type UseAppStateResult<T> = readonly [T, AppStateSetter<T>] & UseAppStateReturn<T>;

/* ======================== Helpers =========================== */

/**
 * Deep equality check for JSON-compatible values.
 *
 * Used as a no-op guard before writing to the store: identical payloads would
 * otherwise re-render every consumer of the AppStateContext and can cause
 * "Maximum update depth exceeded" when `set()` is called from inside a useEffect.
 *
 * @param a - First value.
 * @param b - Second value.
 * @returns true if both values are structurally equal.
 */
function isJsonEqual(a: JSONValue | undefined, b: JSONValue | undefined): boolean {
  if (a === b) return true;
  if (a === null || b === null || a === undefined || b === undefined) return false;
  if (typeof a !== typeof b) return false;
  // Primitives of equal type were already handled by the === check above
  if (typeof a !== "object") return false;

  const aIsArray = Array.isArray(a);
  const bIsArray = Array.isArray(b);
  if (aIsArray !== bIsArray) return false;

  if (aIsArray && bIsArray) {
    if (a.length !== b.length) return false;
    return a.every((item, index) => isJsonEqual(item, b[index]));
  }

  const aObj = a as Record<string, JSONValue>;
  const bObj = b as Record<string, JSONValue>;
  const aKeys = Object.keys(aObj);
  const bKeys = Object.keys(bObj);
  if (aKeys.length !== bKeys.length) return false;

  return aKeys.every((k) => Object.hasOwn(bObj, k) && isJsonEqual(aObj[k], bObj[k]));
}

/* ======================== useAppState =========================== */

/**
 * Generic state persistence hook backed by IndexedDB.
 *
 * Features:
 * - **Any type T**: No restriction to JSONValue. Provide a `serializer` for non-JSON types.
 * - **useState-compatible API**: Destructure as tuple `[value, set]` or as object `{ value, set, ... }`.
 * - **Functional updates**: `set((prev) => ...)` works like React's useState.
 * - **Stable setter identity**: `set` only changes when `namespace`/`key` change → safe in effect deps.
 * - **No-op write guard**: Deep-equal payloads are not persisted (prevents render loops).
 * - **Versioned migrations**: Automatically migrates stored data when version changes.
 * - **localStorage migration**: One-time migration from legacy localStorage keys.
 * - **Debounced writes**: Immediate UI updates with batched DB writes.
 * - **Cross-tab sync**: Changes propagate to all open tabs via BroadcastChannel.
 * - **Export/Import**: Per-entry serialization to/from JSON files.
 * - **Encryption-ready**: Uses the transformer layer from AppStateContext.
 *
 * @template T - The application type. Can be anything (classes, Sets, Maps, etc.)
 *
 * @param namespace - Logical group for this entry (e.g. "layout", "provider", "ui").
 * @param key - Unique key within the namespace.
 * @param defaultValue - Fallback when no value is stored or migration fails.
 *                       Only the value from the first render is used (frozen like useState).
 * @param options - Configuration for versioning, serialization, migration, debounce.
 *
 * @example
 * // Tuple usage (like useState)
 * const [activeOverlays, setActiveOverlays] = useAppState<string[]>("map", "overlays", []);
 *
 * @example
 * // Simple JSON-compatible value (no serializer needed)
 * const { value: count, set: setCount } = useAppState<number>("counters", "clicks", 0);
 *
 * @example
 * // Functional update
 * const [items, setItems] = useAppState<Item[]>("data", "items", []);
 * setItems((prev) => [...prev, newItem]);
 *
 * @example
 * // Custom type with serializer
 * interface TagCollection { name: string; tags: Set<string>; }
 * const { value, set } = useAppState<TagCollection>("data", "tags", defaultTags, {
 *   serializer: {
 *     serialize: (v) => ({ name: v.name, tags: [...v.tags] }),
 *     deserialize: (raw) => {
 *       const o = raw as { name: string; tags: string[] };
 *       return { name: o.name, tags: new Set(o.tags) };
 *     },
 *   },
 * });
 *
 * @example
 * // With version migration
 * const { value } = useAppState<ConfigV3>("config", "main", defaultV3, {
 *   version: 3,
 *   migrate: (oldValue, oldVersion) => {
 *     if (oldVersion === 2) return upgradeV2toV3(oldValue);
 *     if (oldVersion === 1) return upgradeV1toV3(oldValue);
 *     return undefined; // discard unknown
 *   },
 * });
 *
 * @example
 * // With localStorage migration + version migration
 * const { value } = useAppState<MyConfig[]>("provider", "configurations", [], {
 *   version: 1,
 *   migrateFrom: { localStorageKey: "Provider:startConfigurations" },
 *   migrate: (oldValue, oldVersion) => {
 *     if (oldVersion === undefined) return oldValue as unknown as MyConfig[];
 *     return [];
 *   },
 * });
 *
 * @example
 * // Debounced for high-frequency updates (slider, resize)
 * const [width, setWidth] = useAppState<number>("ui", "sidebar", 300, {
 *   debounce: true,
 *   debounceMs: 500,
 * });
 */
export function useAppState<T>(
  namespace: string,
  key: string,
  defaultValue: T,
  options?: UseAppStateOptions<T>
): UseAppStateResult<T> {
  const ctx = useAppStateContext();
  if (!ctx) throw new Error("useAppState must be used inside AppStateProvider");

  /* ================ Volatile values kept in refs ================ */
  // The context value changes on every store update. Keeping it in a ref keeps all
  // returned callbacks identity-stable, which is essential when they are used as
  // useEffect dependencies.
  const ctxRef = useRef(ctx);
  ctxRef.current = ctx;

  // Freeze defaultValue like useState does: only the first-render value is used.
  // This prevents new references (e.g. [] or {}) from causing infinite update loops.
  const defaultRef = useRef(defaultValue);

  const serRef = useRef(options?.serializer);
  serRef.current = options?.serializer;

  const migrateRef = useRef(options?.migrate);
  migrateRef.current = options?.migrate;

  const currentVersion = options?.version;
  const versionRef = useRef(currentVersion);
  versionRef.current = currentVersion;

  // Debounce config may change between renders without invalidating callbacks
  const debounceRef = useRef({ enabled: !!options?.debounce, ms: options?.debounceMs });
  debounceRef.current = { enabled: !!options?.debounce, ms: options?.debounceMs };

  // Stable identity for the composite key (avoids unnecessary effect re-runs)
  const compositeKey = `${namespace}:${key}`;

  // Tracks whether migration has been persisted to prevent re-triggering
  const migrationDone = useRef<string | null>(null);

  /* ================ Read Record ================ */

  const record = ctx.getRecord(namespace, key);

  // Extract stable primitives for effect dependencies (avoids object reference issues)
  const recordValue = record?.value;
  const recordVersion = record?.version;
  const hasRecord = record !== undefined;

  /* ================ Determine if migration is needed ================ */

  const needsMigration = hasRecord && currentVersion !== undefined && recordVersion !== currentVersion;

  /* ================ Compute Value ================ */

  // Memoized so the returned reference is stable across renders even when a
  // serializer or migrate function creates new objects on every call.
  const value = useMemo<T>(() => {
    // Nothing stored → default
    if (!hasRecord || recordValue === undefined) return defaultRef.current;

    /** Convert a raw JSONValue into T, falling back to the default on failure. */
    const deserializeRaw = (raw: JSONValue): T => {
      if (!serRef.current) return raw as unknown as T;
      try {
        return serRef.current.deserialize(raw);
      } catch {
        return defaultRef.current;
      }
    };

    // No version tracking or versions match → deserialize directly
    if (!needsMigration) return deserializeRaw(recordValue);

    // Version mismatch → compute migrated value for display
    const migrated = migrateRef.current?.(recordValue, recordVersion);
    if (migrated !== undefined) return migrated;

    // Migration failed or not provided → default
    return defaultRef.current;
  }, [hasRecord, recordValue, recordVersion, needsMigration]);

  // Keep a ref to the current value so functional updates always use the latest
  const valueRef = useRef(value);
  valueRef.current = value;

  // Keep a ref to the last known raw payload for the no-op write guard
  const rawRef = useRef<JSONValue | undefined>(recordValue);
  rawRef.current = recordValue;

  /* ================ Persist Migration (one-time side-effect) ================ */

  useEffect(() => {
    if (!needsMigration) return;

    // Prevent double-migration: track by compositeKey + storedVersion → targetVersion
    const migrationId = `${compositeKey}:${String(recordVersion)}->${String(currentVersion)}`;
    if (migrationDone.current === migrationId) return;
    migrationDone.current = migrationId;

    const migrateFn = migrateRef.current;

    // No migration function or no payload → remove stale entry
    if (!migrateFn || recordValue === undefined) {
      ctxRef.current.remove(namespace, key);
      return;
    }

    const migrated = migrateFn(recordValue, recordVersion);

    if (migrated === undefined) {
      // Migration returned undefined → discard stale entry
      ctxRef.current.remove(namespace, key);
      return;
    }

    // Serialize T → JSONValue and persist with current version
    const serialized = serRef.current ? serRef.current.serialize(migrated) : (migrated as unknown as JSONValue);
    ctxRef.current.set(namespace, key, serialized, currentVersion);

    // Dependencies use primitives only to avoid reference-change loops
  }, [needsMigration, compositeKey, recordVersion, recordValue, currentVersion, namespace, key]);

  /* ================ Write core ================ */

  /**
   * Persist an already serialized payload, skipping redundant writes.
   * Identity depends only on namespace/key.
   */
  const writeRaw = useCallback(
    (json: JSONValue) => {
      // No-op guard: writing a deep-equal payload would re-render all consumers
      if (isJsonEqual(json, rawRef.current)) return;

      // Optimistic update; re-synced from the store on the next render
      rawRef.current = json;

      if (debounceRef.current.enabled) {
        ctxRef.current.setDebounced(namespace, key, json, debounceRef.current.ms);
      } else {
        ctxRef.current.set(namespace, key, json, versionRef.current);
      }
    },
    [namespace, key]
  );

  /* ================ Write (supports functional updates) ================ */

  const set = useCallback<AppStateSetter<T>>(
    (valueOrUpdater) => {
      const newValue: T =
        typeof valueOrUpdater === "function" ? (valueOrUpdater as (prev: T) => T)(valueRef.current) : valueOrUpdater;

      const json = serRef.current ? serRef.current.serialize(newValue) : (newValue as unknown as JSONValue);

      // Early exit keeps valueRef in sync with the store on no-op writes
      if (isJsonEqual(json, rawRef.current)) return;

      // Optimistic update so consecutive set() calls in the same tick chain correctly
      valueRef.current = newValue;

      writeRaw(json);
    },
    [writeRaw]
  );

  const remove = useCallback(() => ctxRef.current.remove(namespace, key), [namespace, key]);

  /* ================ Export ================ */

  const exportJSON = useCallback((): string => {
    const current = valueRef.current;
    const json = serRef.current ? serRef.current.serialize(current) : (current as unknown as JSONValue);

    return JSON.stringify(
      {
        _meta: {
          type: "app-state-entry",
          namespace,
          key,
          version: versionRef.current,
          exportedAt: new Date().toISOString(),
        },
        value: json,
      },
      null,
      2
    );
  }, [namespace, key]);

  /* ================ Import ================ */

  const importJSON = useCallback(
    (input: string): boolean => {
      try {
        const parsed: unknown = JSON.parse(input);
        let rawValue: JSONValue;
        let importVersion: number | string | undefined;

        // Detect wrapped format (from exportJSON) vs raw value.
        // The typeof/null guard is required: `"value" in 5` would throw a TypeError.
        if (parsed !== null && typeof parsed === "object" && "_meta" in parsed && "value" in parsed) {
          const wrapper = parsed as { _meta?: { version?: number | string }; value: JSONValue };
          rawValue = wrapper.value;
          importVersion = wrapper._meta?.version;
        } else {
          rawValue = parsed as JSONValue;
          importVersion = undefined;
        }

        if (rawValue === undefined || rawValue === null) return false;

        const version = versionRef.current;

        // If imported version differs from current, run migration
        if (version !== undefined && importVersion !== version && migrateRef.current) {
          const migrated = migrateRef.current(rawValue, importVersion);
          if (migrated === undefined) return false;
          rawValue = serRef.current ? serRef.current.serialize(migrated) : (migrated as unknown as JSONValue);
        } else if (serRef.current) {
          // No migration needed — validate that deserialization works
          try {
            serRef.current.deserialize(rawValue);
          } catch {
            return false;
          }
        }

        writeRaw(rawValue);
        return true;
      } catch {
        return false;
      }
    },
    [writeRaw]
  );

  /* ================ Hybrid Return (tuple + named object) ================ */

  return useMemo(() => {
    // Build an array so tuple destructuring works, then attach the named API to it
    const api = [value, set] as unknown as [T, AppStateSetter<T>] & UseAppStateReturn<T>;
    api.value = value;
    api.set = set;
    api.remove = remove;
    api.exportJSON = exportJSON;
    api.importJSON = importJSON;
    return api as UseAppStateResult<T>;
  }, [value, set, remove, exportJSON, importJSON]);
}

/* ======================== useAppStateNamespace =========================== */

/**
 * Return value of useAppStateNamespace.
 */
export interface UseAppStateNamespaceReturn {
  /** All entries in the namespace as a flat key → value map. */
  entries: Record<string, JSONValue>;

  /** Set a value by key within this namespace. */
  set: (key: string, value: JSONValue) => void;

  /** Remove a single entry by key. */
  remove: (key: string) => void;

  /** Remove all entries in this namespace. */
  removeAll: () => Promise<void>;

  /**
   * Export the entire namespace as a JSON string.
   * Suitable for saving to a file.
   */
  exportJSON: () => Promise<string>;

  /**
   * Import entries into this namespace from a JSON string.
   * Supports the format produced by `exportJSON()` and raw key-value objects.
   *
   * @param json - The JSON string to import.
   * @param options.replace - If true, clears all existing entries before importing.
   * @returns Count of imported entries and list of skipped keys.
   */
  importJSON: (json: string, options?: { replace?: boolean }) => Promise<{ imported: number; skipped: string[] }>;
}

/**
 * Hook for managing all entries in a namespace as raw JSONValue.
 *
 * Use this for bulk operations (export/import/clear all).
 * For typed access to individual keys, use `useAppState<T>` with a serializer.
 *
 * All returned callbacks are identity-stable as long as `namespace` does not change.
 *
 * Note: `entries` is only reference-stable if `AppStateContext.getNamespace()`
 * returns a memoized object. Otherwise avoid using `entries` directly as a
 * useEffect dependency.
 *
 * @param namespace - The namespace to manage.
 *
 * @example
 * const { entries, set, remove, removeAll, exportJSON, importJSON } =
 *   useAppStateNamespace("publisher-configs");
 *
 * // List all
 * Object.entries(entries).map(([key, config]) => ...);
 *
 * // Export to file
 * const json = await exportJSON();
 *
 * // Import from file (replace existing)
 * const { imported, skipped } = await importJSON(fileContent, { replace: true });
 */
export function useAppStateNamespace(namespace: string): UseAppStateNamespaceReturn {
  const ctx = useAppStateContext();
  if (!ctx) throw new Error("useAppStateNamespace must be used inside AppStateProvider");

  // Keep the volatile context in a ref so the callbacks stay identity-stable
  const ctxRef = useRef(ctx);
  ctxRef.current = ctx;

  const entries = ctx.getNamespace(namespace);

  const set = useCallback((k: string, v: JSONValue) => ctxRef.current.set(namespace, k, v), [namespace]);
  const remove = useCallback((k: string) => ctxRef.current.remove(namespace, k), [namespace]);
  const removeAll = useCallback(() => ctxRef.current.removeNamespace(namespace), [namespace]);
  const exportJSON = useCallback(() => ctxRef.current.exportState(namespace), [namespace]);

  const importJSON = useCallback(
    async (json: string, options?: { replace?: boolean }) => {
      return ctxRef.current.importState(json, { replace: options?.replace, namespace });
    },
    [namespace]
  );

  return useMemo(
    () => ({ entries, set, remove, removeAll, exportJSON, importJSON }),
    [entries, set, remove, removeAll, exportJSON, importJSON]
  );
}
