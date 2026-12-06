import { APP_THEME_VERSION, AppTheme } from "./cosmicTheme";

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

export const BUILTIN_THEMES: AppTheme[] = [MAS_DARK_THEME, MAS_LIGHT_THEME];
export const BUILTIN_THEME_IDS: ReadonlySet<string> = new Set(BUILTIN_THEMES.map((t) => t.id));
