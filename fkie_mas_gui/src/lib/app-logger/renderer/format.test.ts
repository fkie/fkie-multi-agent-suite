import { describe, expect, it } from "vitest";
import { formatDebugPayload, formatDebugTitle } from "./format";

describe("formatDebugPayload", () => {
  it("re-serializes a JSON string compactly", () => {
    expect(formatDebugPayload('{ "a": 1 }')).toBe('{"a":1}');
  });

  it("keeps a plain string (as JSON string)", () => {
    expect(formatDebugPayload("hello")).toBe('"hello"');
  });

  it("serializes objects", () => {
    expect(formatDebugPayload({ result: true, message: "ok" })).toBe('{"result":true,"message":"ok"}');
  });

  it("does not throw on circular structures", () => {
    const circular: Record<string, unknown> = {};
    circular.self = circular;
    expect(formatDebugPayload(circular)).toBe("[object Object]");
  });
});

describe("formatDebugTitle", () => {
  it("builds the title with provider and details", () => {
    expect(formatDebugTitle("/ping", "sent", "prov")).toBe("ws://prov?/ping : sent");
  });

  it("uses 'unknown' without provider and omits empty details", () => {
    expect(formatDebugTitle("/ping")).toBe("ws://unknown?/ping");
  });
});
