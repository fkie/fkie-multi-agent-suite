import type { CliArgDefinition, CliArgSource, CliArgsDefinitions, CliArgValue } from "../shared";

const SECRET_MASK = "***";

/** Printable value: secrets are masked (an empty value stays empty, so "not set" is still visible). */
export function displayValue(value: CliArgValue, def: CliArgDefinition): string {
  if (def.secret && value !== undefined && value !== "") return SECRET_MASK;
  return String(value);
}

const usage = (name: string, def: CliArgDefinition): string => ` --${name}${def.switch ? "" : `=[${def.type}]`}`;

/** Lines of the "--help" output */
export function helpLines(definitions: CliArgsDefinitions): string[] {
  const lines: string[] = [];
  for (const [name, def] of Object.entries(definitions)) {
    lines.push(usage(name, def));
    if (def.hint) lines.push(`     ${def.hint}`);
    lines.push(`     Default: ${displayValue(def.default, def)}`);
    if (def.fromEnv) lines.push(`     Env: ${def.fromEnv}`);
  }
  return lines;
}

/** Lines for all arguments whose value differs from the default */
export function changedLines(
  definitions: CliArgsDefinitions,
  values: Record<string, CliArgValue>,
  sources: Record<string, CliArgSource>
): string[] {
  const lines: string[] = [];
  for (const [name, def] of Object.entries(definitions)) {
    if (values[name] === def.default) continue;
    lines.push(
      `${usage(name, def)}: ${displayValue(values[name], def)} (source: ${sources[name]}, default: ${displayValue(def.default, def)})`
    );
  }
  return lines;
}
