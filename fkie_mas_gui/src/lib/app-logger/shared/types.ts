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

/** Builds the title of a plugin debug entry */
export type PluginTitleFormatter = (uri: string, message: string, providerName?: string) => string;

/** Builds the title of a message debug entry. `details` is already a string ("" if none) */
export type MsgTitleFormatter = (msgId: string, details: string, providerName?: string) => string;
