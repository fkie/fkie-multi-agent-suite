import {
  APP_THEME_VERSION,
  AppTheme,
  AppThemeColors,
  AppThemeRadii,
  buildNeutralScale,
  DEFAULT_RADII,
  DEFAULT_SPACING,
  ThemeMode,
} from "./cosmicTheme";

export type BaseThemeColors = Omit<AppThemeColors, "windowHint" | "neutralTint" | "neutral">;

/** Builds a built-in theme from a compact color definition (the neutral scale is derived). */
export function makeBuiltinTheme(
  id: string,
  name: string,
  mode: ThemeMode,
  base: BaseThemeColors,
  radii: Readonly<AppThemeRadii> = DEFAULT_RADII
): AppTheme {
  const neutral = buildNeutralScale(base.background, base.text);
  return {
    id,
    name,
    mode,
    builtin: true,
    version: APP_THEME_VERSION,
    colors: { ...base, windowHint: base.accent, neutralTint: neutral[7], neutral },
    // Copies, so a mutation of one theme can never leak into another
    radii: { ...radii },
    spacing: { ...DEFAULT_SPACING },
  };
}
