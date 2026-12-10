import { describe, expect, it } from "vitest";
import { BUILTIN_THEME_IDS, BUILTIN_THEMES } from "./builtinThemes";
import { contrastRatio } from "./colorUtils";
import { AppTheme, NEUTRAL_COUNT, validateAppTheme } from "./cosmicTheme";

const MIN_TEXT_CONTRAST = 4.5; // WCAG AA, normal text
const MIN_UI_CONTRAST = 3; // WCAG AA, large text / UI components

/** Known, accepted violations in the form "<themeId>:<label>". Keep empty if possible. */
const KNOWN_EXCEPTIONS = new Set<string>();

function lowContrast(theme: AppTheme, pairs: [label: string, fg: string, bg: string][], min: number): string[] {
  return (
    pairs
      .map(([label, fg, bg]) => ({ label, fg, bg, ratio: contrastRatio(fg, bg) }))
      // NaN (invalid color) also counts as a failure
      .filter((r) => !(r.ratio >= min) && !KNOWN_EXCEPTIONS.has(`${theme.id}:${r.label}`))
      .map((r) => `${theme.id}: ${r.label} ${r.fg} on ${r.bg} = ${r.ratio.toFixed(2)} (min ${min})`)
  );
}

describe("builtin themes", () => {
  it("have unique ids", () => {
    expect(BUILTIN_THEME_IDS.size).toBe(BUILTIN_THEMES.length);
  });

  describe.each(BUILTIN_THEMES.map((t) => [t.id, t] as const))("%s", (_id, theme) => {
    const { colors } = theme;

    it("passes validateAppTheme unchanged", () => {
      expect(validateAppTheme(theme, BUILTIN_THEME_IDS)).toEqual(theme);
    });

    it("has a full neutral scale", () => {
      expect(colors.neutral).toHaveLength(NEUTRAL_COUNT);
    });

    it("has readable text on all surfaces", () => {
      const pairs: [string, string, string][] = [
        ["text/background", colors.text, colors.background],
        ["text/surface", colors.text, colors.surface],
        ["text/surfaceAlt", colors.text, colors.surfaceAlt],
      ];
      expect(lowContrast(theme, pairs, MIN_TEXT_CONTRAST)).toEqual([]);
    });

    it("has visible accent and status colors on the background", () => {
      const pairs: [string, string, string][] = (["accent", "success", "warning", "error"] as const).map((k) => [
        k,
        colors[k],
        colors.background,
      ]);
      expect(lowContrast(theme, pairs, MIN_UI_CONTRAST)).toEqual([]);
    });

    it("has visible hues on the background (used as text in Monaco / JSON view)", () => {
      const pairs: [string, string, string][] = Object.entries(colors.hues).map(([k, v]) => [
        `hues.${k}`,
        v,
        colors.background,
      ]);
      expect(lowContrast(theme, pairs, MIN_UI_CONTRAST)).toEqual([]);
    });
  });
});
