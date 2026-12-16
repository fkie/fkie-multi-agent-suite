import { describe, expect, it } from "vitest";
import type { ISettingsParam } from "./SettingsContext";
import { validateValue } from "./validateValue";

const num: ISettingsParam = { type: "number", default: 1, min: 0, max: 10 };

describe("validateValue", () => {
  it("rejects values that only look like numbers", () => {
    for (const v of ["", " ", true, [], Number.NaN, "abc"]) expect(validateValue(v, num)).toBeUndefined();
  });
  it("accepts numbers and numeric strings within the range", () => {
    expect(validateValue(5, num)).toBe(5);
    expect(validateValue("7", num)).toBe(7);
  });
  it("rejects values outside of min/max", () => {
    expect(validateValue(-1, num)).toBeUndefined();
    expect(validateValue(11, num)).toBeUndefined();
  });
  it("rejects strings that are not in options (without freeSolo)", () => {
    const def: ISettingsParam = { type: "string", default: "A", options: ["A", "B"] };
    expect(validateValue("C", def)).toBeUndefined();
    expect(validateValue("B", def)).toBe("B");
  });
  it("applies validate before isValid", () => {
    const def: ISettingsParam = {
      type: "string",
      default: "",
      validate: (v) => (v as string).replace(/^\//, ""),
      isValid: (v) => !(v as string).startsWith("/"),
    };
    expect(validateValue("/abc", def)).toBe("abc");
  });
});
