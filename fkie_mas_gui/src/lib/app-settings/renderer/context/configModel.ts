import type { JSONObject, JSONValue } from "../../shared";
import { HISTORY_LENGTH, parseStoredKey } from "./keys";
import type { ISettingsParam } from "./settingsTypes";
import { validateValue } from "./validateValue";

export type DefResolver = (attribute: string, pluginId?: string) => ISettingsParam | undefined;

export const sameValue = (a: JSONValue | undefined, b: JSONValue | undefined): boolean =>
  JSON.stringify(a) === JSON.stringify(b);

export const isDefaultValue = (def: ISettingsParam, value: JSONValue | undefined): boolean =>
  sameValue(value, def.default);

/** Keys whose value differs between two snapshots (added, removed or changed). */
export function computeChanges(prev: JSONObject, next: JSONObject): string[] {
  const keys = new Set([...Object.keys(prev), ...Object.keys(next)]);
  const result: string[] = [];
  for (const k of keys) {
    if (!sameValue(prev[k], next[k])) result.push(k);
  }
  return result;
}

/**
 * Validates a complete config snapshot and drops defaults, invalid values, unknown global keys
 * and empty histories. Plugin values without (yet) registered definition are kept untouched:
 * the plugin may register its parameters later.
 */
export function sanitizeConfig(cfg: JSONObject, resolveDef: DefResolver): JSONObject {
  const out: JSONObject = {};
  for (const [key, value] of Object.entries(cfg)) {
    const parsed = parseStoredKey(key);
    if (parsed.kind === "meta") continue;
    if (parsed.kind === "history") {
      if (Array.isArray(value) && value.length > 0) out[key] = value.slice(-HISTORY_LENGTH);
      continue;
    }
    const def = resolveDef(parsed.attribute, parsed.pluginId);
    if (!def) {
      if (parsed.pluginId) out[key] = value;
      continue;
    }
    const validated = validateValue(value, def);
    if (validated === undefined || isDefaultValue(def, validated)) continue;
    out[key] = validated;
  }
  return out;
}
