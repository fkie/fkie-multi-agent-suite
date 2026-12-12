import type { JSONValue } from "../../shared";
import type { ISettingsParam } from "./SettingsContext";

/** Accepts finite numbers and numeric strings. "", booleans, arrays and NaN are rejected. */
function toNumber(value: JSONValue): number | undefined {
  if (typeof value === "number") return Number.isFinite(value) ? value : undefined;
  if (typeof value === "string" && value.trim() !== "") {
    const n = Number(value);
    return Number.isFinite(n) ? n : undefined;
  }
  return undefined;
}

/** @returns the (possibly normalized) value, or undefined if the value is invalid for the param */
export function validateValue(value: JSONValue, def: ISettingsParam): JSONValue | undefined {
  switch (def.type) {
    case "number":
    case "numberX": {
      const n = toNumber(value);
      if (n === undefined) return undefined;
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
