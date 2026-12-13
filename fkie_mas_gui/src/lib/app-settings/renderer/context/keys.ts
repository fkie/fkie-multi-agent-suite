export const META_PREFIX = "__meta:";
export const HISTORY_PREFIX = "__history:";
export const PLUGIN_PREFIX = "plugin:";
export const HISTORY_LENGTH = 10;
const NS_SEP = ":";

/** Plugin values are stored as "plugin:<pluginId>:<attribute>" */
export function makeKey(attribute: string, pluginId?: string | null): string {
  return pluginId ? `${PLUGIN_PREFIX}${pluginId}${NS_SEP}${attribute}` : attribute;
}

/**
 * Attribute names never contain ":", plugin ids may (e.g. URIs).
 * Therefore the key is split at the LAST separator.
 */
export function parseKey(key: string): { pluginId?: string; attribute: string } {
  if (!key.startsWith(PLUGIN_PREFIX)) return { attribute: key };
  const rest = key.slice(PLUGIN_PREFIX.length);
  const idx = rest.lastIndexOf(NS_SEP);
  if (idx < 0) return { attribute: rest };
  return { pluginId: rest.slice(0, idx), attribute: rest.slice(idx + 1) };
}

export function historyKey(attribute: string, pluginId?: string): string {
  return `${HISTORY_PREFIX}${makeKey(attribute, pluginId)}`;
}

export interface StoredKey {
  kind: "meta" | "history" | "value";
  pluginId?: string;
  attribute: string;
}

/** Classifies any key of the settings store. */
export function parseStoredKey(key: string): StoredKey {
  if (key.startsWith(META_PREFIX)) return { kind: "meta", attribute: key };
  if (key.startsWith(HISTORY_PREFIX)) return { kind: "history", ...parseKey(key.slice(HISTORY_PREFIX.length)) };
  return { kind: "value", ...parseKey(key) };
}
