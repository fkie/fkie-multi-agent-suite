import { blend } from "./colorUtils";
import { APP_THEME_VERSION, AppTheme, AppThemeColors, NEUTRAL_COUNT, ThemeMode } from "./cosmicTheme";

// Neutral scale: neutral_0 (closest to background) ... neutral_10 (closest to text).
// --color-1..6 of flexlayout map to neutral[2, 4, 5, 6, 7, 9].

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
  radii: { xs: 4, s: 5, m: 10, l: 16 },
  spacing: { xxxs: 4, xxs: 8, xs: 12, s: 16, m: 24, l: 32 },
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
    warning: "#ed6c02",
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
      orange: "#ed6c02",
      purple: "#7b1fa2",
      pink: "#d81b60",
    },
  },
  radii: { xs: 4, s: 5, m: 10, l: 16 },
  spacing: { xxxs: 4, xxs: 8, xs: 12, s: 16, m: 24, l: 32 },
};

type BaseColors = Omit<AppThemeColors, "windowHint" | "neutralTint" | "neutral">;

const BUILTIN_RADII = { xs: 4, s: 5, m: 10, l: 16 };
const BUILTIN_SPACING = { xxxs: 4, xxs: 8, xs: 12, s: 16, m: 24, l: 32 };

/** Creates neutral_0 (background) ... neutral_10 (text) by linear blending. */
function neutralScale(background: string, text: string): string[] {
  return Array.from({ length: NEUTRAL_COUNT }, (_, i) => blend(background, text, i / (NEUTRAL_COUNT - 1)));
}

/** Builds a built-in theme from a compact color definition. */
function makeBuiltinTheme(id: string, name: string, mode: ThemeMode, base: BaseColors): AppTheme {
  const neutral = neutralScale(base.background, base.text);
  return {
    id,
    name,
    mode,
    builtin: true,
    version: APP_THEME_VERSION,
    colors: { ...base, windowHint: base.accent, neutralTint: neutral[7], neutral },
    radii: BUILTIN_RADII,
    spacing: BUILTIN_SPACING,
  };
}

export const NORD_THEME = makeBuiltinTheme("mas-nord", "MAS Nord", "dark", {
  background: "#2e3440",
  surface: "#3b4252",
  surfaceAlt: "#434c5e",
  text: "#eceff4",
  accent: "#88c0d0",
  success: "#a3be8c",
  warning: "#ebcb8b",
  error: "#bf616a",
  hues: {
    red: "#bf616a",
    green: "#a3be8c",
    yellow: "#ebcb8b",
    blue: "#81a1c1",
    orange: "#d08770",
    purple: "#b48ead",
    pink: "#d98fb0",
  },
});

export const SOLARIZED_DARK_THEME = makeBuiltinTheme("mas-solarized-dark", "MAS Solarized Dark", "dark", {
  background: "#002b36",
  surface: "#073642",
  surfaceAlt: "#124a58",
  text: "#93a1a1",
  accent: "#268bd2",
  success: "#859900",
  warning: "#b58900",
  error: "#dc322f",
  hues: {
    red: "#dc322f",
    green: "#859900",
    yellow: "#b58900",
    blue: "#268bd2",
    orange: "#cb4b16",
    purple: "#6c71c4",
    pink: "#d33682",
  },
});

export const SOLARIZED_LIGHT_THEME = makeBuiltinTheme("mas-solarized-light", "MAS Solarized Light", "light", {
  background: "#fdf6e3",
  surface: "#eee8d5",
  surfaceAlt: "#e1dac4",
  text: "#586e75",
  accent: "#268bd2",
  success: "#859900",
  warning: "#b58900",
  error: "#dc322f",
  hues: {
    red: "#dc322f",
    green: "#859900",
    yellow: "#b58900",
    blue: "#268bd2",
    orange: "#cb4b16",
    purple: "#6c71c4",
    pink: "#d33682",
  },
});

export const GRUVBOX_DARK_THEME = makeBuiltinTheme("mas-gruvbox-dark", "MAS Gruvbox Dark", "dark", {
  background: "#282828",
  surface: "#3c3836",
  surfaceAlt: "#504945",
  text: "#ebdbb2",
  accent: "#fabd2f",
  success: "#b8bb26",
  warning: "#fe8019",
  error: "#fb4934",
  hues: {
    red: "#fb4934",
    green: "#b8bb26",
    yellow: "#fabd2f",
    blue: "#83a598",
    orange: "#fe8019",
    purple: "#b16286",
    pink: "#d3869b",
  },
});

export const BUILTIN_THEMES: AppTheme[] = [
  MAS_DARK_THEME,
  MAS_LIGHT_THEME,
  NORD_THEME,
  GRUVBOX_DARK_THEME,
  SOLARIZED_DARK_THEME,
  SOLARIZED_LIGHT_THEME,
];
export const BUILTIN_THEME_IDS: ReadonlySet<string> = new Set(BUILTIN_THEMES.map((t) => t.id));
