import { describe, expect, it } from "vitest";
import { historyKey, makeKey, parseKey, parseStoredKey } from "./keys";

describe("keys", () => {
  it("round-trips plugin ids that contain colons", () => {
    const key = makeKey("fontSize", "ocu:plugin:map");
    expect(parseKey(key)).toEqual({ pluginId: "ocu:plugin:map", attribute: "fontSize" });
  });
  it("leaves global keys untouched", () => {
    expect(parseKey("fontSize")).toEqual({ attribute: "fontSize" });
  });
  it("classifies stored keys", () => {
    expect(parseStoredKey("__meta:migrated").kind).toBe("meta");
    expect(parseStoredKey(historyKey("a", "p:q"))).toEqual({ kind: "history", pluginId: "p:q", attribute: "a" });
    expect(parseStoredKey("a").kind).toBe("value");
  });
});
