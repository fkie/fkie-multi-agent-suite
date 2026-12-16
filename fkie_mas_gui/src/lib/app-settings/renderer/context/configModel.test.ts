import { describe, expect, it } from "vitest";
import { sanitizeConfig } from "./configModel";
import { historyKey, makeKey } from "./keys";
import type { ISettingsParam } from "./settingsTypes";

const defs: Record<string, ISettingsParam> = {
  size: { type: "number", default: 1, min: 0, max: 5 },
  name: { type: "string", default: "a" },
};
const resolve = (attribute: string, pluginId?: string) => (pluginId ? undefined : defs[attribute]);

describe("sanitizeConfig", () => {
  it("drops defaults, invalid values and unknown global keys", () => {
    const out = sanitizeConfig({ size: 1, name: "b", unknown: 3 }, resolve);
    expect(out).toEqual({ name: "b" });
    expect(sanitizeConfig({ size: 9 }, resolve)).toEqual({});
  });
  it("keeps plugin values without definition and non-empty histories", () => {
    const pluginKey = makeKey("x", "p:q");
    const out = sanitizeConfig({ [pluginKey]: 5, [historyKey("name")]: ["a"], [historyKey("size")]: [] }, resolve);
    expect(out).toEqual({ [pluginKey]: 5, [historyKey("name")]: ["a"] });
  });
});
