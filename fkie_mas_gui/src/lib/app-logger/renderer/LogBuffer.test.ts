import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { LogEvent, LoggingLevel } from "../shared";
import { FLUSH_INTERVAL_MS, LogBuffer } from "./LogBuffer";

const event = (description: string, level = LoggingLevel.INFO) => new LogEvent(level, description);
const names = (batch: LogEvent[]) => batch.map((e) => e.description);

describe("LogBuffer", () => {
  beforeEach(() => {
    vi.useFakeTimers();
  });
  afterEach(() => {
    vi.useRealTimers();
  });

  it("flushes all collected events once, newest first", () => {
    const onFlush = vi.fn();
    const buffer = new LogBuffer(onFlush);
    buffer.push(event("a"));
    buffer.push(event("b"));
    expect(onFlush).not.toHaveBeenCalled();

    vi.advanceTimersByTime(FLUSH_INTERVAL_MS);
    expect(onFlush).toHaveBeenCalledTimes(1);
    const [batch, errors] = onFlush.mock.calls[0] as [LogEvent[], number];
    expect(names(batch)).toEqual(["b", "a"]);
    expect(errors).toBe(0);
  });

  it("counts errors", () => {
    const onFlush = vi.fn();
    const buffer = new LogBuffer(onFlush);
    buffer.push(event("e1", LoggingLevel.ERROR));
    buffer.push(event("w", LoggingLevel.WARN));
    buffer.push(event("e2", LoggingLevel.ERROR));
    vi.advanceTimersByTime(FLUSH_INTERVAL_MS);
    expect(onFlush.mock.calls[0][1]).toBe(2);
  });

  it("drops the oldest pending events above the limit but keeps the error count", () => {
    const onFlush = vi.fn();
    const buffer = new LogBuffer(onFlush, FLUSH_INTERVAL_MS, 3);
    buffer.push(event("a", LoggingLevel.ERROR));
    for (const name of ["b", "c", "d", "e"]) buffer.push(event(name));
    vi.advanceTimersByTime(FLUSH_INTERVAL_MS);
    const [batch, errors] = onFlush.mock.calls[0] as [LogEvent[], number];
    expect(names(batch)).toEqual(["e", "d", "c"]);
    expect(errors).toBe(1);
  });

  it("flush() delivers immediately and cancels the timer", () => {
    const onFlush = vi.fn();
    const buffer = new LogBuffer(onFlush);
    buffer.push(event("a"));
    buffer.flush();
    vi.advanceTimersByTime(FLUSH_INTERVAL_MS * 2);
    expect(onFlush).toHaveBeenCalledTimes(1);
  });

  it("does nothing without events", () => {
    const onFlush = vi.fn();
    new LogBuffer(onFlush).flush();
    expect(onFlush).not.toHaveBeenCalled();
  });

  it("clear() discards pending events", () => {
    const onFlush = vi.fn();
    const buffer = new LogBuffer(onFlush);
    buffer.push(event("a", LoggingLevel.ERROR));
    buffer.clear();
    vi.advanceTimersByTime(FLUSH_INTERVAL_MS * 2);
    expect(onFlush).not.toHaveBeenCalled();
  });

  it("keeps working after dispose() (StrictMode)", () => {
    const onFlush = vi.fn();
    const buffer = new LogBuffer(onFlush);
    buffer.push(event("a"));
    buffer.dispose();
    vi.advanceTimersByTime(FLUSH_INTERVAL_MS * 2);
    expect(onFlush).not.toHaveBeenCalled();

    buffer.push(event("b"));
    vi.advanceTimersByTime(FLUSH_INTERVAL_MS);
    expect(onFlush).toHaveBeenCalledTimes(1);
    expect(names(onFlush.mock.calls[0][0] as LogEvent[])).toEqual(["b", "a"]);
  });
});
