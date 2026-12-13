// renderer/hooks/useSetting.ts
import { useCallback, useContext } from "react";
import type { JSONValue } from "../../shared";
import { type ISettingsContext, SettingsContext } from "../context/SettingsContext";

export interface UseSettingOptions {
  debounce?: boolean;
  debounceMs?: number;
}

function useScopedSetting<T extends JSONValue>(
  pluginId: string | undefined,
  key: string,
  options?: UseSettingOptions
): [T, (value: T) => void, () => void] {
  const ctx = useContext(SettingsContext) as ISettingsContext;
  const value = ctx.get(key, pluginId) as T;

  const setValue = useCallback(
    (v: T) => {
      if (options?.debounce) ctx.setDebounced(key, v, options.debounceMs, pluginId);
      else ctx.set(key, v, pluginId);
    },
    [ctx, pluginId, key, options?.debounce, options?.debounceMs]
  );

  const reset = useCallback(() => ctx.resetToDefault(key, pluginId), [ctx, pluginId, key]);
  return [value, setValue, reset];
}

/** Typed access to a single global setting. Returns [value, setValue, resetToDefault]. */
export function useSetting<T extends JSONValue>(key: string, options?: UseSettingOptions) {
  return useScopedSetting<T>(undefined, key, options);
}

/**
 * Typed access to a single setting of a plugin.
 * The plugin must have registered its parameters (addPluginParameters) before the first render of the caller.
 */
export function usePluginSetting<T extends JSONValue>(pluginId: string, key: string, options?: UseSettingOptions) {
  return useScopedSetting<T>(pluginId, key, options);
}
