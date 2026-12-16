import { useCallback, useRef } from "react";
import { JSONValue } from "../../shared";
import { useSettingsContext } from "./useSettingsContext";

export interface UseSettingOptions {
  debounce?: boolean;
  debounceMs?: number;
  /** Namespace of a plugin setting. Omit for global settings. */
  pluginId?: string;
}

/** Either a new value or a functional updater, like React's setState. */
export type SettingUpdater<T> = T | ((prev: T) => T);

function isUpdaterFn<T>(value: SettingUpdater<T>): value is (prev: T) => T {
  // JSONValue can never be a function, so this check is safe
  return typeof value === "function";
}

function isEqual(a: unknown, b: unknown): boolean {
  if (Object.is(a, b)) return true;
  if (typeof a !== "object" || typeof b !== "object" || a === null || b === null) return false;
  return JSON.stringify(a) === JSON.stringify(b);
}

/**
 * Typed access to a single setting.
 * Returns [value, setValue, resetToDefault].
 *
 * setValue accepts a value or an updater: setValue((prev) => prev + 1)
 */
export function useSetting<T extends JSONValue>(
  key: string,
  options?: UseSettingOptions
): [T, (value: SettingUpdater<T>) => void, () => void] {
  const ctx = useSettingsContext();
  const { debounce = false, debounceMs, pluginId } = options ?? {};

  // Keep the context in a ref so the returned callbacks stay stable
  const ctxRef = useRef(ctx);
  ctxRef.current = ctx;

  const value = ctx.get(key, pluginId) as T;

  // "pending" mirrors the value including updates that were not rendered yet,
  // so multiple updater calls within the same tick build on each other
  const lastCtxRef = useRef<T>(value);
  const pendingRef = useRef<T>(value);
  if (!isEqual(lastCtxRef.current, value)) {
    lastCtxRef.current = value;
    pendingRef.current = value;
  }

  const setValue = useCallback(
    (next: SettingUpdater<T>) => {
      const resolved = isUpdaterFn<T>(next) ? next(pendingRef.current) : next;
      pendingRef.current = resolved;
      if (debounce) {
        ctxRef.current.setDebounced(key, resolved, debounceMs, pluginId);
      } else {
        ctxRef.current.set(key, resolved, pluginId);
      }
    },
    [key, pluginId, debounce, debounceMs]
  );

  const reset = useCallback(() => {
    ctxRef.current.resetToDefault(key, pluginId);
    pendingRef.current = ctxRef.current.getDefault(key, pluginId) as T;
  }, [key, pluginId]);

  return [value, setValue, reset];
}

export default useSetting;
