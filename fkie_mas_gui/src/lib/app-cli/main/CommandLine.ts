// main/CommandLine.ts
import { app, ipcMain } from "electron";
import log from "electron-log";
import {
  type CliArgMeta,
  type CliArgsDefinitions,
  type CliArgValue,
  CommandLineEvents,
  type TCommandLine,
} from "../shared";
import { changedLines, helpLines } from "./format";
import { type ParseResult, parseArguments } from "./parseArguments";

export interface CliLogger {
  info: (message: string) => void;
  warn: (message: string) => void;
  error: (message: string) => void;
}

export interface CommandLineOptions {
  definitions: CliArgsDefinitions;
  /** Default: process.argv */
  argv?: readonly string[];
  /** Default: process.env */
  env?: NodeJS.ProcessEnv;
  /** Default: electron-log */
  logger?: CliLogger;
}

/**
 * Parses the command line once (arguments, environment, defaults), logs the result
 * and answers the requests of the renderer.
 * "--help" prints the arguments and exits, an invalid integer exits with code 1.
 */
export class CommandLine implements TCommandLine {
  private readonly definitions: CliArgsDefinitions;
  private readonly values: Record<string, CliArgValue>;
  private readonly logger: CliLogger;

  constructor({ definitions, argv, env, logger = log }: CommandLineOptions) {
    this.definitions = definitions;
    this.logger = logger;
    const result = parseArguments(definitions, argv, env);
    this.values = result.values;
    this.registerHandlers();
    this.report(result);
  }

  public registerHandlers(): void {
    // removeHandler avoids "second handler" errors if the class is created twice
    ipcMain.removeHandler(CommandLineEvents.getArgument);
    ipcMain.handle(CommandLineEvents.getArgument, (_event, name: string) => this.getArgument(name));
  }

  private report(result: ParseResult): void {
    this.logger.info(
      result.helpRequested ? "Available command line arguments:" : "Program arguments with changed values:"
    );
    for (const issue of result.issues) {
      if (issue.level === "error") this.logger.error(issue.message);
      else this.logger.warn(issue.message);
    }

    if (result.helpRequested) {
      for (const line of helpLines(this.definitions)) this.logger.info(line);
      this.logger.info("Exiting due to help request!");
      app.exit(0);
      return;
    }

    for (const line of changedLines(this.definitions, result.values, result.sources)) this.logger.info(line);
    if (result.issues.some((issue) => issue.level === "error")) app.exit(1);
  }

  /** Value for the main process (including secrets). */
  public getArg(name: string): CliArgValue {
    return this.values[name] ?? undefined;
  }

  /** Value for the renderer (IPC): secrets are never handed out. */
  public async getArgument(name: string): Promise<CliArgValue> {
    if (this.definitions[name]?.secret) return "";
    return this.getArg(name);
  }

  /** All arguments with their CURRENT value (in the field "default"). Contains secrets: main process only. */
  public getArgsWithMeta(): Record<string, CliArgMeta> {
    const result: Record<string, CliArgMeta> = {};
    for (const [name, def] of Object.entries(this.definitions)) {
      result[name] = {
        default: this.getArg(name),
        type: def.type,
        switch: def.switch,
        hint: def.hint || "",
        fromEnv: def.fromEnv || "",
        secret: def.secret === true,
      };
    }
    return result;
  }

  /** Same as getArgsWithMeta(), but without secret values: safe to send to a browser. */
  public getPublicArgsWithMeta(): Record<string, CliArgMeta> {
    const result = this.getArgsWithMeta();
    for (const meta of Object.values(result)) {
      if (meta.secret) meta.default = "";
    }
    return result;
  }
}
