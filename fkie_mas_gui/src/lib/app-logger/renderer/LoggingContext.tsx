import React, {
  createContext,
  useCallback,
  useContext,
  useEffect,
  useLayoutEffect,
  useMemo,
  useRef,
  useState,
} from "react";
import { LogEvent, LoggingLevel, type LogPayload, type TimestampFormatter } from "../shared";
import { formatDebugPayload, formatDebugTitle } from "./format";
import { LogBuffer, MAX_LOGS } from "./LogBuffer";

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
  debugInterface: (uri: string, result: LogPayload, details?: string, providerName?: string) => void;
}

/** @deprecated Re-renders on every log: use ILoggingActions and ILoggingState */
export interface ILoggingContext extends ILoggingState, ILoggingActions {}

export interface LoggingProviderProps {
  children: React.ReactNode;
  /** Interface URIs whose traffic is logged by debugInterface() */
  debugUris?: readonly string[];
  /** Print every log also to the browser console */
  printToConsole?: boolean;
  /** Called for info/success/warn/error if a "stateInfo" text was given (e.g. to show it in a status bar) */
  onStateMessage?: (level: LoggingLevel, message: string) => void;
  /** Format of LogEvent.timestamp */
  formatTimestamp?: TimestampFormatter;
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

// Stable functions only: consumers do NOT re-render on new logs
export const LoggingActionsContext = createContext<ILoggingActions>(DEFAULT_LOGGING_ACTIONS);
// Changing data: only consumers that display logs re-render
export const LoggingStateContext = createContext<ILoggingState>(DEFAULT_LOGGING_STATE);
/** @deprecated Combined context (re-renders on every log): migrate to the two contexts above */
export const LoggingContext = createContext<ILoggingContext>(DEFAULT_LOGGING);

export function LoggingProvider({
  children,
  debugUris,
  printToConsole = false,
  onStateMessage,
  formatTimestamp,
}: LoggingProviderProps): React.ReactElement {
  const [logs, setLogs] = useState<LogEvent[]>([]);
  const [countErrors, setCountErrors] = useState(0);

  // Batching: events are collected and written to state in one update
  const [buffer] = useState(
    () =>
      new LogBuffer((newestFirst, errors) => {
        // the new events are prepared outside of the updater: updaters must stay pure (StrictMode runs them twice)
        setLogs((prev) => [...newestFirst, ...prev].slice(0, MAX_LOGS));
        if (errors > 0) setCountErrors((prev) => prev + errors);
      })
  );

  // Props are mirrored in refs, so the callbacks stay referentially stable.
  // useLayoutEffect: the refs are set before the passive effects of the children log something.
  const printToConsoleRef = useRef(printToConsole);
  const onStateMessageRef = useRef(onStateMessage);
  const formatTimestampRef = useRef(formatTimestamp);
  const debugUriSetRef = useRef<Set<string>>(new Set());

  useLayoutEffect(() => {
    printToConsoleRef.current = printToConsole;
    onStateMessageRef.current = onStateMessage;
    formatTimestampRef.current = formatTimestamp;
  });

  useLayoutEffect(() => {
    // Set lookup is O(1) and tolerates undefined settings
    debugUriSetRef.current = new Set(Array.isArray(debugUris) ? debugUris : []);
  }, [debugUris]);

  useEffect(() => () => buffer.dispose(), [buffer]);

  const createLog = useCallback(
    (level: LoggingLevel, description: string, details: string) => {
      buffer.push(new LogEvent(level, description, details, formatTimestampRef.current));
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
    [buffer]
  );

  const log = useCallback(
    (level: LoggingLevel, description: string, details: string, stateInfo?: string) => {
      createLog(level, description, details);
      if (stateInfo) onStateMessageRef.current?.(level, stateInfo);
    },
    [createLog]
  );

  const debug = useCallback(
    (description: string, details = "") => createLog(LoggingLevel.DEBUG, description, details),
    [createLog]
  );
  const info = useCallback(
    (description: string, details = "", stateInfo?: string) => log(LoggingLevel.INFO, description, details, stateInfo),
    [log]
  );
  const success = useCallback(
    (description: string, details = "", stateInfo?: string) =>
      log(LoggingLevel.SUCCESS, description, details, stateInfo),
    [log]
  );
  const warn = useCallback(
    (description: string, details = "", stateInfo?: string) => log(LoggingLevel.WARN, description, details, stateInfo),
    [log]
  );
  const error = useCallback(
    (description: string, details = "", stateInfo?: string) => log(LoggingLevel.ERROR, description, details, stateInfo),
    [log]
  );

  const clearLogs = useCallback(() => {
    buffer.clear();
    setLogs([]);
    setCountErrors(0);
  }, [buffer]);

  const debugInterface = useCallback(
    (uri: string, msg: LogPayload, details?: string, providerName?: string) => {
      if (!debugUriSetRef.current.has(uri)) return;
      debug(formatDebugTitle(uri, details, providerName), formatDebugPayload(msg));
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

/** Stable: never triggers a re-render because of new logs. Without provider: no-op functions. */
export function useLoggingActions(): ILoggingActions {
  return useContext(LoggingActionsContext);
}

/** Only for components that display logs / error count. Without provider: empty state. */
export function useLoggingState(): ILoggingState {
  return useContext(LoggingStateContext);
}
