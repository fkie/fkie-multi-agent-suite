export const CommandLineEvents = {
  getArgument: "commandLine:getArgument",
};

export type CliArgType = "boolean" | "string" | "int";
export type CliArgValue = string | boolean | number | undefined;
export type CliArgSource = "cli" | "env" | "default";

export interface CliArgDefinition {
  default: string | boolean | number;
  /** Name of an environment variable, "" = none */
  fromEnv: string;
  /** true: "--name" toggles the default, false: "--name=value" */
  switch: boolean;
  type: CliArgType;
  hint: string;
  /** Value is never logged and never sent to a renderer or browser */
  secret?: boolean;
}

export type CliArgsDefinitions = Record<string, CliArgDefinition>;

/** Entry of the argument list that is sent to the renderer / browser */
export interface CliArgMeta {
  /** NOTE: the CURRENT value */
  default: CliArgValue;
  type: CliArgType;
  switch: boolean;
  hint: string;
  fromEnv: string;
  secret: boolean;
}

export type TCommandLine = {
  /** Get the value of a registered argument. Secret arguments are returned as empty string. */
  getArgument: (name: string) => Promise<CliArgValue>;
};
