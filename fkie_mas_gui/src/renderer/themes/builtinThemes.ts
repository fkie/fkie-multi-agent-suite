import { blend } from "./colorUtils";
import {
  APP_THEME_VERSION,
  AppTheme,
  AppThemeColors,
  AppThemeRadii,
  DEFAULT_RADII,
  DEFAULT_SPACING,
  NEUTRAL_COUNT,
  ThemeMode,
} from "./cosmicTheme";

// Neutral scale: neutral_0 (closest to background) ... neutral_10 (closest to text).
// --color-1..6 of flexlayout map to neutral[2, 4, 5, 6, 7, 9].

const BUILTIN_RADII = DEFAULT_RADII;
const BUILTIN_SPACING = DEFAULT_SPACING;

export const MAS_DARK_THEME: AppTheme = {
  id: "mas-dark",
  name: "dark",
  mode: "dark",
  builtin: true,
  version: APP_THEME_VERSION,
  colors: {
    background: "#000000",
    surface: "#1c1c1c",
    surfaceAlt: "#383838",
    text: "#ffffff",
    accent: "#93c5fd",
    success: "#66bb6a",
    warning: "#ffa726",
    error: "#f44336",
    windowHint: "#93c5fd",
    neutralTint: "#737373",
    neutral: [
      "#000000",
      "#121212",
      "#1c1c1c",
      "#2a2a2a",
      "#383838",
      "#404040",
      "#525252",
      "#737373",
      "#8b8b8b",
      "#a3a3a3",
      "#e5e7eb",
    ],
    hues: {
      red: "#ffa07a",
      green: "#abe338",
      yellow: "#ffd700",
      blue: "#6cb0fd",
      orange: "#f5a97f",
      purple: "#b39ddb",
      pink: "#f48fb1",
    },
  },
  radii: { ...BUILTIN_RADII },
  spacing: { ...BUILTIN_SPACING },
};

export const MAS_LIGHT_THEME: AppTheme = {
  id: "mas-light",
  name: "light",
  mode: "light",
  builtin: true,
  version: APP_THEME_VERSION,
  colors: {
    background: "#f9fafb",
    surface: "#ededee",
    surfaceAlt: "#e5e7eb",
    text: "#262927",
    accent: "#3b7de7",
    success: "#2e7d32",
    warning: "#d96400",
    error: "#d32f2f",
    windowHint: "#3b7de7",
    neutralTint: "#6b7280",
    neutral: [
      "#ffffff",
      "#f9fafb",
      "#ededee",
      "#eaebed",
      "#e5e7eb",
      "#d1d5db",
      "#9ca3af",
      "#6b7280",
      "#5b6472",
      "#4b5563",
      "#111827",
    ],
    hues: {
      red: "#dc155e",
      green: "#009033",
      yellow: "#b2762e",
      blue: "#1f72f8",
      orange: "#d96400",
      purple: "#7b1fa2",
      pink: "#d81b60",
    },
  },
  radii: { ...BUILTIN_RADII },
  spacing: { ...BUILTIN_SPACING },
};

type BaseColors = Omit<AppThemeColors, "windowHint" | "neutralTint" | "neutral">;

/** Creates neutral_0 (background) ... neutral_10 (text) by linear blending. */
function neutralScale(background: string, text: string): string[] {
  return Array.from({ length: NEUTRAL_COUNT }, (_, i) => blend(background, text, i / (NEUTRAL_COUNT - 1)));
}

/** Builds a built-in theme from a compact color definition. */
function makeBuiltinTheme(
  id: string,
  name: string,
  mode: ThemeMode,
  base: BaseColors,
  radii: Readonly<AppThemeRadii> = BUILTIN_RADII
): AppTheme {
  const neutral = neutralScale(base.background, base.text);
  return {
    id,
    name,
    mode,
    builtin: true,
    version: APP_THEME_VERSION,
    colors: { ...base, windowHint: base.accent, neutralTint: neutral[7], neutral },
    // Copies, so a mutation of one theme can never leak into another
    radii: { ...radii },
    spacing: { ...BUILTIN_SPACING },
  };
}

/**
 * VS Code Dark / Light
 *
 * Base colors (background, surface, text, accent, success, error, red/green/blue and the
 * dark warning/yellow) are taken from the "VS Code Dark" and "VS Code Light" presets of
 * the mui-theme-collection by ZenStudioLab (MIT License):
 * https://github.com/ZenStudioLab/mui-theme-colleciton.git
 * Original colors: Microsoft Visual Studio Code, https://code.visualstudio.com/docs/getstarted/themes
 *
 * Not part of the source and chosen by us: surfaceAlt (light), hues orange/purple/pink
 * (based on the VS Code Dark+/Light+ syntax colors), warning/yellow/orange in light mode
 * (darkened, the source value #bf8803 has only ~2.8:1 contrast) and the neutral scale
 * (blended from background to text).
 */
const VS_CODE_RADII: Readonly<AppThemeRadii> = Object.freeze({ xs: 2, s: 2, m: 4, l: 8 });

export const VSCODE_DARK_THEME = makeBuiltinTheme(
  "mas-vscode-dark",
  "MAS VS Code Dark",
  "dark",
  {
    background: "#1e1e1e",
    surface: "#252526",
    surfaceAlt: "#323233",
    text: "#cccccc",
    accent: "#3794ff",
    success: "#6cc644",
    warning: "#ffcc02",
    error: "#f44747",
    hues: {
      red: "#f44747",
      green: "#6cc644",
      yellow: "#ffcc02",
      blue: "#3794ff",
      orange: "#ce9178",
      purple: "#c586c0",
      pink: "#d670d6",
    },
  },
  VS_CODE_RADII
);

export const VSCODE_LIGHT_THEME = makeBuiltinTheme(
  "mas-vscode-light",
  "MAS VS Code Light",
  "light",
  {
    background: "#f3f3f3",
    surface: "#ffffff",
    surfaceAlt: "#e8e8e8",
    text: "#1e1e1e",
    accent: "#00539a",
    success: "#498205",
    warning: "#9a6f00",
    error: "#e51400",
    hues: {
      red: "#e51400",
      green: "#498205",
      yellow: "#9a6f00",
      blue: "#0066cc",
      orange: "#b85c00",
      purple: "#af00db",
      pink: "#bf3a8a",
    },
  },
  VS_CODE_RADII
);

export const BUILTIN_THEMES: AppTheme[] = [MAS_DARK_THEME, MAS_LIGHT_THEME, VSCODE_DARK_THEME, VSCODE_LIGHT_THEME];
export const BUILTIN_THEME_IDS: ReadonlySet<string> = new Set(BUILTIN_THEMES.map((t) => t.id));
