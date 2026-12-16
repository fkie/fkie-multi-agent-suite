import type { CliArgDefinition, CliArgSource, CliArgsDefinitions, CliArgValue } from "../shared";
import { displayValue } from "./format";

const TRUE_VALUES = new Set(["true", "1", "yes", "on"]);
const FALSE_VALUES = new Set(["false", "0", "no", "off", ""]);
const INT_RE = /^[+-]?\d+$/;

export interface ParseIssue {
  name: string;
  /** "error": the application cannot continue with this value */
  level: "warn" | "error";
  message: string;
}

export interface ParseResult {
  values: Record<string, CliArgValue>;
  sources: Record<string, CliArgSource>;
  issues: ParseIssue[];
  helpRequested: boolean;
}

/**
 * Convert a string (e.g. from an environment variable) to a boolean.
 * Returns undefined if the value is not a known boolean representation.
 */
export function parseBoolean(value: string): boolean | undefined {
  const normalized = value.trim().toLowerCase();
  if (TRUE_VALUES.has(normalized)) return true;
  if (FALSE_VALUES.has(normalized)) return false;
  return undefined;
}

/** Value given on the command line, undefined if the argument is not present. */
function fromArgv(name: string, def: CliArgDefinition, argv: readonly string[]): string | boolean | undefined {
  for (const arg of argv) {
    if (def.switch) {
      if (arg === `--${name}`) return !def.default;
    } else {
      // split at the first "=", the value itself may contain further "="
      const idx = arg.indexOf("=");
      if (idx > 0 && arg.slice(0, idx) === `--${name}`) return arg.slice(idx + 1);
    }
  }
  return undefined;
}

/**
 * Resolve all arguments. Priority: command line, environment variable, default.
 * Pure function: no logging and no exit, the caller decides what to do with the issues.
 */
export function parseArguments(
  definitions: CliArgsDefinitions,
  argv: readonly string[] = process.argv,
  env: NodeJS.ProcessEnv = process.env
): ParseResult {
  const values: Record<string, CliArgValue> = {};
  const sources: Record<string, CliArgSource> = {};
  const issues: ParseIssue[] = [];

  for (const [name, def] of Object.entries(definitions)) {
    let value: CliArgValue;
    let source: CliArgSource;

    const cli = fromArgv(name, def, argv);
    const envValue = def.fromEnv ? env[def.fromEnv] : undefined;
    if (cli !== undefined) {
      value = cli;
      source = "cli";
    } else if (envValue !== undefined && !(def.type === "int" && envValue.trim() === "")) {
      // an empty variable (e.g. ROS_DOMAIN_ID="") is "not set" for numbers
      value = envValue;
      source = "env";
    } else {
      value = def.default;
      source = "default";
    }

    // convert boolean strings (env or "--name=value") to real booleans
    if ((def.switch || def.type === "boolean") && typeof value === "string") {
      const parsed = parseBoolean(value);
      if (parsed === undefined) {
        issues.push({
          name,
          level: "warn",
          message: `${name}: invalid boolean value "${displayValue(value, def)}" (source: ${source}), using default: ${displayValue(def.default, def)}`,
        });
        value = def.default;
        source = "default";
      } else {
        value = parsed;
      }
    }

    if (def.type === "int" && typeof value === "string") {
      const text = value.trim();
      const num = INT_RE.test(text) ? Number.parseInt(text, 10) : Number.NaN;
      if (Number.isSafeInteger(num)) {
        value = num;
      } else {
        issues.push({
          name,
          level: "error",
          message: `${name} was not assigned an integer: ${displayValue(value, def)}`,
        });
        value = def.default;
        source = "default";
      }
    }

    values[name] = value;
    sources[name] = source;
  }

  return { values, sources, issues, helpRequested: argv.includes("--help") };
}
