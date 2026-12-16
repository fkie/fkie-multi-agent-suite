import type { JSONValue } from "../../shared";
import type { ISettingsParam } from "./settingsTypes";

/** Accepts finite numbers and numeric strings. "", booleans, arrays and NaN are rejected. */
function toNumber(value: JSONValue): number | undefined {
  if (typeof value === "number") return Number.isFinite(value) ? value : undefined;
  if (typeof value === "string" && value.trim() !== "") {
    const n = Number(value);
    return Number.isFinite(n) ? n : undefined;
  }
  return undefined;
}

function optionList(def: ISettingsParam): JSONValue[] | undefined {
  return Array.isArray(def.options) ? def.options : undefined;
}

/** Runs the custom hooks of the param: validate (normalize) first, then isValid. */
function applyCustomValidation(value: JSONValue, def: ISettingsParam): JSONValue | undefined {
  let result = value;
  if (def.validate) result = def.validate(result);
  if (def.isValid && !def.isValid(result)) return undefined;
  return result;
}

/** @returns the (possibly normalized) value, or undefined if the value is invalid for the param */
export function validateValue(value: JSONValue, def: ISettingsParam): JSONValue | undefined {
  switch (def.type) {
    case "number":
    case "numberX":
    case "slider": {
      const n = toNumber(value);
      if (n === undefined) return undefined;
      if (def.min !== undefined && n < def.min) return undefined;
      if (def.max !== undefined && n > def.max) return undefined;
      return applyCustomValidation(n, def);
    }
    case "boolean": {
      let b: boolean | undefined;
      if (typeof value === "boolean") b = value;
      else if (value === "true") b = true;
      else if (value === "false") b = false;
      if (b === undefined) return undefined;
      return applyCustomValidation(b, def);
    }
    case "string": {
      if (typeof value !== "string") return undefined;
      const options = optionList(def);
      if (options && !def.freeSolo && !options.includes(value)) return undefined;
      break;
    }
    case "string[]": {
      if (!Array.isArray(value) || !value.every((v) => typeof v === "string")) return undefined;
      const options = optionList(def);
      if (options && !def.freeSolo && !value.every((v) => options.includes(v))) return undefined;
      break;
    }
    case "number[]":
      if (!Array.isArray(value) || !value.every((v) => typeof v === "number" && Number.isFinite(v))) return undefined;
      break;
    case "boolean[]":
      if (!Array.isArray(value) || !value.every((v) => typeof v === "boolean")) return undefined;
      break;
    default:
      // "none", "button" and unknown types: no type check
      break;
  }
  return applyCustomValidation(value, def);
}
