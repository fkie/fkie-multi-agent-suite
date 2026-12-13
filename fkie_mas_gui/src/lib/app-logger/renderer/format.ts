import type { LogPayload } from "../shared";

/** Compact JSON of a payload. Strings that contain JSON are re-serialized. Never throws. */
export function formatDebugPayload(msg: LogPayload): string {
  let parsed: unknown = msg;
  if (typeof msg === "string") {
    try {
      parsed = JSON.parse(msg);
    } catch {
      parsed = msg;
    }
  }
  try {
    return JSON.stringify(parsed);
  } catch {
    // e.g. circular structures
    return String(parsed);
  }
}

/** Title of a debug interface log entry */
export function formatDebugTitle(uri: string, details?: string, providerName?: string): string {
  return `ws://${providerName ?? "unknown"}?${uri}${details ? ` : ${details}` : ""}`;
}
