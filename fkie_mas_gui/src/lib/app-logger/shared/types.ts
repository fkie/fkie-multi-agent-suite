export enum LoggingLevel {
  DEBUG = "DEBUG",
  INFO = "INFO",
  WARN = "WARN",
  SUCCESS = "SUCCESS",
  ERROR = "ERROR",
}

/** Anything that can be logged as interface payload: objects (e.g. TResult, JSON) or strings */
export type LogPayload = object | string;

export type TimestampFormatter = (date: Date) => string;
