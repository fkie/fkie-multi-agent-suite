import { LoggingLevel, type TimestampFormatter } from "./types";

/** Local time as "HH:mm:ss.SSS" */
export const defaultFormatTimestamp: TimestampFormatter = (date) => {
  const hours = String(date.getHours()).padStart(2, "0");
  const minutes = String(date.getMinutes()).padStart(2, "0");
  const seconds = String(date.getSeconds()).padStart(2, "0");
  const ms = String(date.getMilliseconds()).padStart(3, "0");
  return `${hours}:${minutes}:${seconds}.${ms}`;
};

let counter = 0;

/**
 * Unique within the session. crypto.randomUUID() is not used on purpose:
 * it is missing in insecure browser contexts (http, headless mode).
 */
function createId(): string {
  counter += 1;
  return `${Date.now().toString(36)}-${counter.toString(36)}`;
}

/** A single log entry */
export class LogEvent {
  /** Unique log item identifier */
  readonly id: string;
  readonly level: LoggingLevel;
  readonly date: Date;
  /** Formatted timestamp */
  readonly timestamp: string;
  /** Description of the log (usually concise) */
  readonly description: string;
  /** Detailed log info */
  readonly details: string;

  constructor(
    level: LoggingLevel,
    description: string,
    details = "",
    formatTimestamp: TimestampFormatter = defaultFormatTimestamp
  ) {
    this.id = createId();
    this.level = level;
    this.date = new Date();
    this.timestamp = formatTimestamp(this.date);
    this.description = description;
    this.details = details;
  }
}
