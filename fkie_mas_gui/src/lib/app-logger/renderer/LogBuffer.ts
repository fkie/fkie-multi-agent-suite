import { type LogEvent, LoggingLevel } from "../shared";

export const MAX_LOGS = 500;
export const FLUSH_INTERVAL_MS = 100;

/** Receives the collected events (newest first, may be empty) and the number of errors */
export type FlushHandler = (newestFirst: LogEvent[], errorCount: number) => void;

/**
 * Collects events and hands them over in one batch, so that React gets one state update
 * instead of one per log. Pure class: no React, testable with fake timers.
 */
export class LogBuffer {
  private readonly onFlush: FlushHandler;
  private readonly intervalMs: number;
  private maxPending: number;
  private pending: LogEvent[] = [];
  private pendingErrors = 0;
  private timer: ReturnType<typeof setTimeout> | null = null;

  constructor(onFlush: FlushHandler, intervalMs = FLUSH_INTERVAL_MS, maxPending = MAX_LOGS) {
    this.onFlush = onFlush;
    this.intervalMs = intervalMs;
    this.maxPending = Math.max(1, Math.floor(maxPending));
  }

  /** Change the limit of pending events (e.g. if a prop changes) */
  public setMaxPending(maxPending: number): void {
    this.maxPending = Math.max(1, Math.floor(maxPending));
  }

  public push(event: LogEvent): void {
    this.pending.push(event);
    // the oldest pending events are dropped, errors are still counted
    const overflow = this.pending.length - this.maxPending;
    if (overflow > 0) this.pending.splice(0, overflow);
    if (event.level === LoggingLevel.ERROR) this.pendingErrors += 1;
    this.schedule();
  }

  /** Counts an error without storing an event (e.g. the event was filtered by log level) */
  public countError(): void {
    this.pendingErrors += 1;
    this.schedule();
  }

  public flush(): void {
    this.cancelTimer();
    if (this.pending.length === 0 && this.pendingErrors === 0) return;
    const batch = this.pending;
    const errors = this.pendingErrors;
    this.pending = [];
    this.pendingErrors = 0;
    this.onFlush(batch.reverse(), errors);
  }

  /** Discard everything that was not flushed yet */
  public clear(): void {
    this.cancelTimer();
    this.pending = [];
    this.pendingErrors = 0;
  }

  /**
   * Stop the timer. The buffer stays usable: the next push() starts a new timer
   * (needed for the simulated unmount/mount of React StrictMode).
   */
  public dispose(): void {
    this.cancelTimer();
  }

  private schedule(): void {
    if (this.timer === null) this.timer = setTimeout(() => this.flush(), this.intervalMs);
  }

  private cancelTimer(): void {
    if (this.timer !== null) clearTimeout(this.timer);
    this.timer = null;
  }
}
