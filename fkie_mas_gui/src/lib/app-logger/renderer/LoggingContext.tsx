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
import {
  DEFAULT_THROTTLE_MS,
  formatThrottleInfo,
  LogEvent,
  LoggingLevel,
  type LogPayload,
  LogThrottle,
  type MsgTitleFormatter,
  type PluginTitleFormatter,
  type TimestampFormatter,
} from "../shared";
import {
  formatDebugDetails,
  formatDebugMsgTitle,
  formatDebugPayload,
  formatDebugPluginTitle,
  formatDebugTitle,
} from "./format";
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
  /** Debug entry of a plugin/service. Only logged if `uri` is in `debugUris`. */
  debugPlugin: (uri: string, description: string, details?: LogPayload, providerName?: string) => void;
  /** Debug entry of a message. Only logged if `msgId` is in `debugMessageIds`. */
  debugMsg: (msgId: string, msg: LogPayload, details?: LogPayload, providerName?: string) => void;
  /**
   * Like error()/warn()/..., but only one message per `key` and interval is logged;
   * the next one reports how many were suppressed.
   */
  logThrottled: (level: LoggingLevel, key: string, description: string, details?: string, stateInfo?: string) => void;
}

export interface LoggingProviderProps {
  children: React.ReactNode;
  /** URIs whose traffic is logged by debugInterface() and debugPlugin() */
  debugUris?: readonly string[];
  /** Message IDs that are logged by debugMsg() */
  debugMessageIds?: readonly string[];
  /** Only these levels are stored/printed. Undefined or empty: all levels. Errors are always counted. */
  logLevels?: readonly LoggingLevel[];
  /** Maximum number of stored logs (default: 500) */
  maxLogs?: number;
  /** Print every log also to the browser console */
  printToConsole?: boolean;
  /** Called for info/success/warn/error if a "stateInfo" text was given (e.g. to show it in a status bar) */
  onStateMessage?: (level: LoggingLevel, message: string) => void;
  /** Format of LogEvent.timestamp */
  formatTimestamp?: TimestampFormatter;
  /** Title of debugPlugin() entries (default: "[uri] provider: message") */
  formatPluginTitle?: PluginTitleFormatter;
  /** Title of debugMsg() entries (default: "[msg] provider (msgId): details") */
  formatMsgTitle?: MsgTitleFormatter;
  /** Interval of logThrottled() per key in ms (default: 60000) */
  throttleIntervalMs?: number;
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
  debugPlugin: (): void => {},
  debugMsg: (): void => {},
  logThrottled: (): void => {},
};

// Stable functions only: consumers do NOT re-render on new logs
export const LoggingActionsContext = createContext<ILoggingActions>(DEFAULT_LOGGING_ACTIONS);
// Changing data: only consumers that display logs re-render
export const LoggingStateContext = createContext<ILoggingState>(DEFAULT_LOGGING_STATE);

/** Set lookup is O(1) and tolerates undefined settings */
function toSet(list?: readonly string[]): Set<string> {
  return new Set(Array.isArray(list) ? list : []);
}

export function LoggingProvider({
  children,
  debugUris,
  debugMessageIds,
  logLevels,
  maxLogs = MAX_LOGS,
  printToConsole = false,
  onStateMessage,
  formatTimestamp,
  formatPluginTitle,
  formatMsgTitle,
  throttleIntervalMs = DEFAULT_THROTTLE_MS,
}: LoggingProviderProps): React.ReactElement {
  const [logs, setLogs] = useState<LogEvent[]>([]);
  const [countErrors, setCountErrors] = useState(0);

  // Props are mirrored in refs, so the callbacks stay referentially stable.
  const maxLogsRef = useRef(maxLogs);
  const printToConsoleRef = useRef(printToConsole);
  const onStateMessageRef = useRef(onStateMessage);
  const formatTimestampRef = useRef(formatTimestamp);
  const formatPluginTitleRef = useRef(formatPluginTitle);
  const formatMsgTitleRef = useRef(formatMsgTitle);
  const logLevelsRef = useRef(logLevels);
  const debugUriSetRef = useRef<Set<string>>(new Set());
  const debugMessageIdSetRef = useRef<Set<string>>(new Set());
  const [throttle] = useState(() => new LogThrottle(throttleIntervalMs));

  // Batching: events are collected and written to state in one update
  const [buffer] = useState(
    () =>
      new LogBuffer(
        (newestFirst, errors) => {
          // the new events are prepared outside of the updater: updaters must stay pure (StrictMode runs them twice)
          if (newestFirst.length > 0) setLogs((prev) => [...newestFirst, ...prev].slice(0, maxLogsRef.current));
          if (errors > 0) setCountErrors((prev) => prev + errors);
        },
        undefined,
        maxLogs
      )
  );

  // useLayoutEffect: the refs are set before the passive effects of the children log something.
  useLayoutEffect(() => {
    maxLogsRef.current = Math.max(1, Math.floor(maxLogs));
    printToConsoleRef.current = printToConsole;
    onStateMessageRef.current = onStateMessage;
    formatTimestampRef.current = formatTimestamp;
    formatPluginTitleRef.current = formatPluginTitle;
    formatMsgTitleRef.current = formatMsgTitle;
    logLevelsRef.current = logLevels;
  });

  useLayoutEffect(() => {
    throttle.intervalMs = throttleIntervalMs;
  }, [throttle, throttleIntervalMs]);

  useLayoutEffect(() => {
    buffer.setMaxPending(maxLogs);
  }, [buffer, maxLogs]);

  useLayoutEffect(() => {
    debugUriSetRef.current = toSet(debugUris);
  }, [debugUris]);

  useLayoutEffect(() => {
    debugMessageIdSetRef.current = toSet(debugMessageIds);
  }, [debugMessageIds]);

  useEffect(() => () => buffer.dispose(), [buffer]);

  const createLog = useCallback(
    (level: LoggingLevel, description: string, details: string) => {
      // the level filter applies to storing and printing, the error counter is independent of it
      const levels = logLevelsRef.current;
      if (levels && levels.length > 0 && !levels.includes(level)) {
        if (level === LoggingLevel.ERROR) buffer.countError();
        return;
      }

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
  const logThrottled = useCallback(
    (level: LoggingLevel, key: string, description: string, details = "", stateInfo?: string) => {
      // the level is part of the key: a warning does not hide an error with the same key
      const skipped = throttle.check(`${level}:${key}`);
      if (skipped === null) return;
      log(level, `${description}${formatThrottleInfo(throttle.intervalMs, skipped)}`, details, stateInfo);
    },
    [throttle, log]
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

  const debugPlugin = useCallback(
    (uri: string, description: string, details?: LogPayload, providerName?: string) => {
      if (!debugUriSetRef.current.has(uri)) return;
      const title = (formatPluginTitleRef.current ?? formatDebugPluginTitle)(uri, description, providerName);
      debug(title, formatDebugDetails(details));
    },
    [debug]
  );

  const debugMsg = useCallback(
    (msgId: string, msg: LogPayload, details?: LogPayload, providerName?: string) => {
      if (!debugMessageIdSetRef.current.has(msgId)) return;
      const title = (formatMsgTitleRef.current ?? formatDebugMsgTitle)(
        msgId,
        formatDebugDetails(details),
        providerName
      );
      debug(title, formatDebugPayload(msg));
    },
    [debug]
  );

  // All dependencies are stable -> this object is created only once
  const actions = useMemo<ILoggingActions>(
    () => ({ debug, info, success, warn, error, clearLogs, logThrottled, debugInterface, debugPlugin, debugMsg }),
    [debug, info, success, warn, error, clearLogs, logThrottled, debugInterface, debugPlugin, debugMsg]
  );
  const state = useMemo<ILoggingState>(() => ({ logs, countErrors }), [logs, countErrors]);

  return (
    <LoggingActionsContext.Provider value={actions}>
      <LoggingStateContext.Provider value={state}>{children}</LoggingStateContext.Provider>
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
