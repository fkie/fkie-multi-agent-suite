import { app, ipcMain } from "electron";
import log from "electron-log";
import { CommandLineEvents, TCommandLine } from "@/types";
import CliArgs from "../../renderer/assets/cliArgs.json";

type CliArgType = "boolean" | "string" | "int";

interface CliArgDefinition {
  default: string | boolean | number;
  fromEnv: string;
  switch: boolean;
  type: CliArgType;
  hint: string;
  /** Value is never logged and never sent to a browser */
  secret?: boolean;
}
type CliArgsDefinitionMap = Record<string, CliArgDefinition>;
type ParsedArgumentValue = string | boolean | number | undefined;

type ArgsWithMetaObject = Record<
  string,
  {
    default: ParsedArgumentValue;
    type: CliArgType;
    switch: boolean;
    hint: string;
    fromEnv: string;
    secret: boolean;
  }
>;

const typedCliArgs = CliArgs as CliArgsDefinitionMap;

const TRUE_VALUES = ["true", "1", "yes", "on"];
const FALSE_VALUES = ["false", "0", "no", "off", ""];
const SECRET_MASK = "***";

/** Printable value: secrets are masked (an empty value stays empty, so "not set" is still visible). */
function displayValue(value: ParsedArgumentValue, def: CliArgDefinition): string {
  if (def.secret && value !== undefined && value !== "") return SECRET_MASK;
  return String(value);
}

/**
 * Convert a string (e.g. from an environment variable) to a boolean.
 * Returns undefined if the value is not a known boolean representation.
 */
function parseBoolean(value: string): boolean | undefined {
  const normalized = value.trim().toLowerCase();
  if (TRUE_VALUES.includes(normalized)) return true;
  if (FALSE_VALUES.includes(normalized)) return false;
  return undefined;
}

/**
 * Handler for renderer requests
 */
export default class CommandLine implements TCommandLine {
  parsedArguments: Record<string, ParsedArgumentValue> = {};

  constructor() {
    this.registerHandlers();
    this.registerArguments();
  }

  public registerHandlers: () => void = () => {
    ipcMain.handle(CommandLineEvents.getArgument, (_event, name: string) => {
      return this.getArgument(name);
    });
  };

  public registerArguments(): void {
    const showHelp = process.argv.includes("--help");

    if (showHelp) {
      log.info("Available command line arguments:");
    } else {
      log.info("Program arguments with changed values:");
    }

    for (const [name, value] of Object.entries(typedCliArgs)) {
      let found = false;
      let source: "cli" | "env" | "default" = "default";

      for (const arg of process.argv) {
        if (value.switch) {
          if (arg === `--${name}`) {
            this.parsedArguments[name] = !value.default;
            found = true;
            source = "cli";
            break;
          }
        } else {
          // split at the first "=", the value itself may contain further "="
          const idx = arg.indexOf("=");
          if (idx > 0 && arg.slice(0, idx) === `--${name}`) {
            this.parsedArguments[name] = arg.slice(idx + 1);
            found = true;
            source = "cli";
            break;
          }
        }
      }

      if (!found) {
        let fromEnv = false;

        if (value.fromEnv) {
          const envValue = process.env[value.fromEnv];
          if (envValue !== undefined) {
            this.parsedArguments[name] = envValue;
            fromEnv = true;
            source = "env";
          }
        }

        if (!fromEnv) {
          this.parsedArguments[name] = value.default;
          source = "default";
        }
      }

      // convert boolean strings (env or "--name=value") to real booleans
      const rawValue = this.parsedArguments[name];
      if ((value.switch || value.type === "boolean") && typeof rawValue === "string") {
        const parsed = parseBoolean(rawValue);
        if (parsed === undefined) {
          log.warn(
            `${name}: invalid boolean value "${displayValue(rawValue, value)}" (source: ${source}), using default: ${displayValue(value.default, value)}`
          );
          this.parsedArguments[name] = value.default;
          source = "default";
        } else {
          this.parsedArguments[name] = parsed;
        }
      }

      if (value.type === "int" && typeof this.parsedArguments[name] === "string") {
        const num = Number.parseInt(this.parsedArguments[name] as string, 10);
        if (Number.isFinite(num)) {
          this.parsedArguments[name] = num;
        } else {
          log.error(`${name} was not assigned an integer: ${displayValue(this.parsedArguments[name], value)}`);
          app.exit(1);
          return;
        }
      }

      const currentValue = this.parsedArguments[name];
      const changed = currentValue !== value.default;

      if (showHelp) {
        log.info(`     Default: ${displayValue(value.default, value)}`);
        if (value.hint) {
          log.info(`     ${value.hint}`);
        }
        log.info(`     Default: ${value.default}`);
        if (value.fromEnv) {
          log.info(`     Env: ${value.fromEnv}`);
        }
      } else if (changed) {
        log.info(
          ` --${name}${value.switch ? "" : `=[${value.type}]`}: ${displayValue(currentValue, value)} (source: ${source}, default: ${displayValue(value.default, value)})`
        );
      }
    }

    if (showHelp) {
      log.info("Exiting due to help request!");
      app.exit(0);
    }
  }

  public getArg: (name: string) => ParsedArgumentValue = (name) => {
    return this.parsedArguments[name] ?? undefined;
  };

  public getArgument: (name: string) => Promise<ParsedArgumentValue> = async (name) => {
    return Promise.resolve(this.parsedArguments[name] ?? undefined);
  };

  public getArgsWithMeta(): ArgsWithMetaObject {
    const result: ArgsWithMetaObject = {};

    for (const [name, value] of Object.entries(typedCliArgs)) {
      result[name] = {
        default: this.getArg(name),
        type: value.type,
        switch: value.switch,
        hint: value.hint || "",
        fromEnv: value.fromEnv || "",
        secret: value.secret === true,
      };
    }

    return result;
  }
}
