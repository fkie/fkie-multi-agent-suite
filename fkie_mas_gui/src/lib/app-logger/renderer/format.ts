import type { LogPayload } from "../shared";

/** JSON.stringify that never throws (e.g. circular structures) and never returns undefined */
function safeStringify(value: unknown): string {
  try {
    return JSON.stringify(value) ?? String(value);
  } catch {
    return String(value);
  }
}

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
  return safeStringify(parsed);
}

/** Details as plain text: strings stay unchanged, objects become JSON. Never throws. */
export function formatDebugDetails(details?: LogPayload): string {
  if (!details) return "";
  return typeof details === "string" ? details : safeStringify(details);
}

/** Title of a debug interface log entry */
export function formatDebugTitle(uri: string, details?: string, providerName?: string): string {
  return `ws://${providerName ?? "unknown"}?${uri}${details ? ` : ${details}` : ""}`;
}

/** Default title of a plugin debug entry: "[uri] provider: message" */
export function formatDebugPluginTitle(uri: string, message: string, providerName?: string): string {
  return `[${uri}] ${providerName ?? "unknown"}: ${message}`;
}

/** Default title of a message debug entry: "[msg] provider (msgId): details" */
export function formatDebugMsgTitle(msgId: string, details: string, providerName?: string): string {
  return `[msg] ${providerName ?? "unknown"} (${msgId})${details ? `: ${details}` : ""}`;
}
