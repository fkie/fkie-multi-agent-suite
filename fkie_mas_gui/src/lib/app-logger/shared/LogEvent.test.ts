import { afterEach, describe, expect, it, vi } from "vitest";
import { defaultFormatTimestamp, LogEvent } from "./LogEvent";
import { LoggingLevel } from "./types";

describe("defaultFormatTimestamp", () => {
  it("pads all parts (local time)", () => {
    expect(defaultFormatTimestamp(new Date(2026, 11, 13, 9, 5, 3, 7))).toBe("09:05:03.007");
  });

  it("keeps two-digit hours and three-digit milliseconds", () => {
    expect(defaultFormatTimestamp(new Date(2026, 11, 13, 23, 59, 59, 999))).toBe("23:59:59.999");
  });
});

describe("LogEvent", () => {
  afterEach(() => {
    vi.useRealTimers();
  });

  it("creates unique ids", () => {
    const ids = new Set(Array.from({ length: 1000 }, () => new LogEvent(LoggingLevel.INFO, "x").id));
    expect(ids.size).toBe(1000);
  });

  it("formats the timestamp with the default format", () => {
    vi.useFakeTimers();
    vi.setSystemTime(new Date(2026, 11, 13, 18, 28, 36, 42));
    expect(new LogEvent(LoggingLevel.INFO, "x").timestamp).toBe("18:28:36.042");
  });

  it("uses the given timestamp formatter", () => {
    const event = new LogEvent(LoggingLevel.INFO, "x", "", () => "12:00");
    expect(event.timestamp).toBe("12:00");
  });

  it("defaults the details to an empty string", () => {
    expect(new LogEvent(LoggingLevel.INFO, "x").details).toBe("");
  });
});
