import { describe, expect, it } from "vitest";
import type { CliArgsDefinitions } from "../shared";
import { changedLines, displayValue, helpLines } from "./format";
import { parseArguments } from "./parseArguments";

const defs: CliArgsDefinitions = {
  headless: { default: false, fromEnv: "", switch: true, type: "boolean", hint: "h" },
  port: { default: 6275, fromEnv: "APP_PORT", switch: false, type: "int", hint: "" },
  token: { default: "", fromEnv: "APP_TOKEN", switch: false, type: "string", hint: "", secret: true },
  verbose: { default: false, fromEnv: "APP_VERBOSE", switch: false, type: "boolean", hint: "" },
  pin: { default: 0, fromEnv: "", switch: false, type: "int", hint: "", secret: true },
};
const run = (argv: string[], env: NodeJS.ProcessEnv = {}) => parseArguments(defs, ["node", "app", ...argv], env);

describe("parseArguments", () => {
  it("uses the defaults", () => {
    const r = run([]);
    expect(r.values).toEqual({ headless: false, port: 6275, token: "", verbose: false, pin: 0 });
    expect(r.issues).toEqual([]);
    expect(r.helpRequested).toBe(false);
  });

  it("toggles a switch", () => {
    const r = run(["--headless"]);
    expect(r.values.headless).toBe(true);
    expect(r.sources.headless).toBe("cli");
  });

  it("splits at the first '=' only", () => {
    expect(run(["--token=a=b"]).values.token).toBe("a=b");
  });

  it("prefers the command line over the environment", () => {
    expect(run([], { APP_PORT: "1000" }).values.port).toBe(1000);
    const r = run(["--port=2000"], { APP_PORT: "1000" });
    expect(r.values.port).toBe(2000);
    expect(r.sources.port).toBe("cli");
  });

  it("treats an empty numeric variable as not set", () => {
    const r = run([], { APP_PORT: "" });
    expect(r.values.port).toBe(6275);
    expect(r.issues).toEqual([]);
  });

  it("rejects integers with trailing characters", () => {
    const r = run(["--port=80abc"]);
    expect(r.values.port).toBe(6275);
    expect(r.issues.map((i) => i.level)).toEqual(["error"]);
  });

  it("falls back to the default for an invalid boolean", () => {
    const r = run([], { APP_VERBOSE: "maybe" });
    expect(r.values.verbose).toBe(false);
    expect(r.issues.map((i) => i.level)).toEqual(["warn"]);
  });

  it("accepts boolean words from the environment", () => {
    expect(run([], { APP_VERBOSE: "yes" }).values.verbose).toBe(true);
  });

  it("detects --help", () => {
    expect(run(["--help"]).helpRequested).toBe(true);
  });
});

describe("secrets", () => {
  it("never appear in log lines or issues", () => {
    const r = run(["--token=geheim123", "--pin=12ab"]);
    const text = [
      ...changedLines(defs, r.values, r.sources),
      ...helpLines(defs),
      ...r.issues.map((i) => i.message),
    ].join("\n");
    expect(text).not.toContain("geheim123");
    expect(text).not.toContain("12ab");
    expect(text).toContain("***");
  });

  it("keep an empty value visible as empty", () => {
    expect(displayValue("", defs.token)).toBe("");
  });
});
