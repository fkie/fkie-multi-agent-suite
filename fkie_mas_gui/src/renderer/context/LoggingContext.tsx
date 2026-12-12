import React, { createContext, useCallback, useContext, useEffect, useMemo, useRef, useState } from "react";
import { useSetting } from "@/lib/app-settings/renderer";
import { JSONObject } from "@/lib/app-settings/shared";
import { emitStateError, emitStateInfo, emitStateSuccess, emitStateWarn } from "@/renderer/components/layout/events";
import { LogEvent, LoggingLevel } from "@/renderer/models";
import { TResult } from "@/types";

const MAX_LOGS = 500;
const FLUSH_INTERVAL_MS = 100;

export interface ILoggingState {
  logs: LogEvent[];
  countErrors: number;
}

export interface ILoggingActions {
  debug: (description: string, details?: string) => void;
  info: (description: string, details?: string, stateInfo?: string) => void;
  success: (description: string, details?: string, stateInfo?: string) => void;
  warn: (description: string, details?: string, stateInfo?: string) => void;
  error: (description: string, details?: string, stateInfo?: string) => void;
  clearLogs: () => void;
  debugInterface: (uri: string, result: TResult | JSONObject | string, details?: string, providerName?: string) => void;
}

// Kept for backward compatibility
export interface ILoggingContext extends ILoggingState, ILoggingActions {}

export interface ILoggingProvider {
  children: React.ReactNode;
}

export const DEFAULT_LOGGING_STATE: ILoggingState = { logs: [], countErrors: 0 };

export const DEFAULT_LOGGING_ACTIONS: ILoggingActions = {
  debug: (): void => {},
  info: (): void => {},
  success: (): void => {},
  warn: (): void => {},
  error: (): void => {},
  clearLogs: (): void => {},
  debugInterface: (): void => {},
};

export const DEFAULT_LOGGING: ILoggingContext = { ...DEFAULT_LOGGING_STATE, ...DEFAULT_LOGGING_ACTIONS };

// This text should appear every time a "bug" is found (Things that the user can not control/configure)
export const DEFAULT_BUG_TEXT = "A bug occurred, please consider report it as an issue on our github repository";

// Stable functions only: consumers do NOT re-render on new logs
export const LoggingActionsContext = createContext<ILoggingActions>(DEFAULT_LOGGING_ACTIONS);
// Changing data: only consumers that display logs re-render
export const LoggingStateContext = createContext<ILoggingState>(DEFAULT_LOGGING_STATE);
// Combined context (re-renders on every log) -> migrate consumers to the two contexts above
export const LoggingContext = createContext<ILoggingContext>(DEFAULT_LOGGING);

export function LoggingProvider({ children }: ILoggingProvider) {
  const [logs, setLogs] = useState<LogEvent[]>([]);
  const [countErrors, setCountErrors] = useState(0);

  const [debugByUri] = useSetting<string[]>("debugByUri");
  const [printToConsole] = useSetting<boolean>("logPrintToConsole");

  // Settings are mirrored in refs, so callbacks stay referentially stable
  const printToConsoleRef = useRef<boolean>(Boolean(printToConsole));
  const debugUriSetRef = useRef<Set<string>>(new Set());

  useEffect(() => {
    printToConsoleRef.current = Boolean(printToConsole);
  }, [printToConsole]);

  useEffect(() => {
    // Set lookup is O(1) and tolerates undefined settings
    debugUriSetRef.current = new Set(Array.isArray(debugByUri) ? debugByUri : []);
  }, [debugByUri]);

  // Batching: collect events and write them to state in one update
  const pendingRef = useRef<LogEvent[]>([]);
  const pendingErrorsRef = useRef(0);
  const timerRef = useRef<ReturnType<typeof setTimeout> | null>(null);

  const flush = useCallback(() => {
    timerRef.current = null;
    const batch = pendingRef.current;
    if (batch.length === 0) return;
    const newErrors = pendingErrorsRef.current;
    pendingRef.current = [];
    pendingErrorsRef.current = 0;

    // Prepared outside of the updater: updaters must stay pure (StrictMode runs them twice)
    const newestFirst = batch.slice().reverse();
    setLogs((prev) => [...newestFirst, ...prev].slice(0, MAX_LOGS));
    if (newErrors > 0) setCountErrors((prev) => prev + newErrors);
  }, []);

  useEffect(
    () => () => {
      // Cleanup pending timer on unmount
      if (timerRef.current !== null) clearTimeout(timerRef.current);
    },
    []
  );

  const createLog = useCallback(
    (level: LoggingLevel, description: string, details: string) => {
      // Event is created outside of any state updater
      pendingRef.current.push(new LogEvent(level, description, details));
      if (pendingRef.current.length > MAX_LOGS) pendingRef.current.shift();
      // Errors are counted independent of the console setting
      if (level === LoggingLevel.ERROR) pendingErrorsRef.current += 1;
      if (timerRef.current === null) timerRef.current = setTimeout(flush, FLUSH_INTERVAL_MS);

      if (!printToConsoleRef.current) return;

      switch (level) {
        case LoggingLevel.ERROR:
          console.error(level, description, details);
          break;
        case LoggingLevel.WARN:
          console.warn(level, description, details);
          break;
        case LoggingLevel.DEBUG:
          console.debug(level, description, details);
          break;
        default:
          console.info(level, description, details);
      }
    },
    [flush]
  );

  const debug = useCallback(
    (description: string, details = "") => createLog(LoggingLevel.DEBUG, description, details),
    [createLog]
  );

  const info = useCallback(
    (description: string, details = "", stateInfo?: string) => {
      createLog(LoggingLevel.INFO, description, details);
      if (stateInfo) emitStateInfo(stateInfo);
    },
    [createLog]
  );

  const success = useCallback(
    (description: string, details = "", stateInfo?: string) => {
      createLog(LoggingLevel.SUCCESS, description, details);
      if (stateInfo) emitStateSuccess(stateInfo);
    },
    [createLog]
  );

  const warn = useCallback(
    (description: string, details = "", stateInfo?: string) => {
      createLog(LoggingLevel.WARN, description, details);
      if (stateInfo) emitStateWarn(stateInfo);
    },
    [createLog]
  );

  const error = useCallback(
    (description: string, details = "", stateInfo?: string) => {
      createLog(LoggingLevel.ERROR, description, details);
      if (stateInfo) emitStateError(stateInfo);
    },
    [createLog]
  );

  const clearLogs = useCallback(() => {
    pendingRef.current = [];
    pendingErrorsRef.current = 0;
    setLogs([]);
    setCountErrors(0);
  }, []);

  const debugInterface = useCallback(
    (uri: string, msg: TResult | JSONObject | string, details?: string, providerName?: string) => {
      if (!debugUriSetRef.current.has(uri)) return;

      let parsed: unknown = msg;
      if (typeof msg === "string") {
        try {
          parsed = JSON.parse(msg);
        } catch {
          parsed = msg;
        }
      }

      let payload: string;
      try {
        payload = JSON.stringify(parsed);
      } catch {
        // e.g. circular structures
        payload = String(parsed);
      }

      debug(`ws://${providerName ?? "unknown"}?${uri}${details ? ` : ${details}` : ""}`, payload);
    },
    [debug]
  );

  // All dependencies are stable -> this object is created only once
  const actions = useMemo<ILoggingActions>(
    () => ({ debug, info, success, warn, error, clearLogs, debugInterface }),
    [debug, info, success, warn, error, clearLogs, debugInterface]
  );

  const state = useMemo<ILoggingState>(() => ({ logs, countErrors }), [logs, countErrors]);

  const combined = useMemo<ILoggingContext>(() => ({ ...state, ...actions }), [state, actions]);

  return (
    <LoggingActionsContext.Provider value={actions}>
      <LoggingStateContext.Provider value={state}>
        <LoggingContext.Provider value={combined}>{children}</LoggingContext.Provider>
      </LoggingStateContext.Provider>
    </LoggingActionsContext.Provider>
  );
}

export default LoggingContext;

// Stable: never triggers a re-render because of new logs
export function useLoggingActions(): ILoggingActions {
  const ctx = useContext(LoggingActionsContext);
  if (!ctx) throw new Error("useLoggingActions must be used inside ILoggingProvider");
  return ctx;
}

// Only for components that display logs / error count
export function useLoggingState(): ILoggingState {
  const ctx = useContext(LoggingStateContext);
  if (!ctx) throw new Error("useLoggingState must be used inside ILoggingProvider");
  return ctx;
}
