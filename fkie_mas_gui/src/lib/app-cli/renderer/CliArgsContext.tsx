import React, { createContext, useEffect, useMemo, useState } from "react";
import type { CliArgMeta, CliArgsDefinitions, CliArgValue, TCommandLine } from "../shared";

declare global {
  interface Window {
    commandLine?: TCommandLine;
  }
}

export interface ICliArgsContext {
  /** 0 until the values were loaded from the main process / server, then incremented per load */
  updatedArgs: number;
  getArgument: (name: string) => CliArgValue;
}

type Values = Record<string, CliArgValue>;

const isValue = (value: unknown): value is CliArgValue =>
  value === undefined || typeof value === "string" || typeof value === "number" || typeof value === "boolean";

function defaultsOf(definitions: CliArgsDefinitions): Values {
  const result: Values = {};
  for (const [name, def] of Object.entries(definitions)) result[name] = def.default;
  return result;
}

/** Electron: one IPC request per argument. A failing request falls back to the default. */
async function readViaIpc(api: TCommandLine, definitions: CliArgsDefinitions): Promise<Values> {
  const entries = await Promise.all(
    Object.entries(definitions).map(async ([name, def]) => {
      try {
        return [name, await api.getArgument(name)] as const;
      } catch (error) {
        console.warn(`[CliArgs] Failed to read "${name}":`, error);
        return [name, def.default] as const;
      }
    })
  );
  return Object.fromEntries(entries);
}

/** Browser (headless mode): the server of the application provides the arguments. */
async function readViaHttp(endpoint: string): Promise<Values> {
  const response = await fetch(endpoint);
  if (!response.ok) throw new Error(`HTTP ${response.status}`);
  const json = (await response.json()) as Record<string, Partial<CliArgMeta> | undefined>;
  const result: Values = {};
  for (const [name, meta] of Object.entries(json)) {
    const value = meta?.default;
    // skip undefined, so the default of the definition is kept
    if (value !== undefined && isValue(value)) result[name] = value;
  }
  return result;
}

export const CliArgsContext = createContext<ICliArgsContext | null>(null);

export interface CliArgsProviderProps {
  children: React.ReactNode;
  /** Must be a stable reference (module constant) */
  definitions: CliArgsDefinitions;
  /** Used if window.commandLine is not available */
  endpoint?: string;
}

export function CliArgsProvider({
  children,
  definitions,
  endpoint = "/api/cliArgs",
}: CliArgsProviderProps): React.ReactElement {
  const [state, setState] = useState<{ values: Values; updated: number }>(() => ({
    values: defaultsOf(definitions),
    updated: 0,
  }));

  useEffect(() => {
    let cancelled = false;
    const api = window.commandLine;
    const load = api ? readViaIpc(api, definitions) : readViaHttp(endpoint);

    load
      .then((loaded) => {
        // arguments that are missing in the answer keep their default
        if (!cancelled)
          setState((prev) => ({ values: { ...defaultsOf(definitions), ...loaded }, updated: prev.updated + 1 }));
      })
      .catch((error) => console.warn("[CliArgs] Failed to load the command line arguments:", error));

    return () => {
      cancelled = true;
    };
  }, [definitions, endpoint]);

  const value = useMemo<ICliArgsContext>(
    () => ({ updatedArgs: state.updated, getArgument: (name) => state.values[name] }),
    [state]
  );

  return <CliArgsContext.Provider value={value}>{children}</CliArgsContext.Provider>;
}

export default CliArgsProvider;
