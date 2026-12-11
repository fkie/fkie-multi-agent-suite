import { alpha, Theme } from "@mui/material/styles";

/** --color-1 ... --color-6 are taken from these palette.neutral entries. */
const FLEX_NEUTRAL_INDEX = [2, 4, 5, 6, 7, 9] as const;

export function buildFlexlayoutVars(theme: Theme): Record<string, string> {
  // Validate input to fail with a clear message
  if (!theme?.palette) {
    throw new Error(`buildFlexlayoutVars: expected a full MUI Theme (created via createTheme), got: ${typeof theme}`);
  }
  if (!theme.palette.neutral) {
    throw new Error("buildFlexlayoutVars: theme.palette.neutral is missing");
  }
  if (!Array.isArray(theme.palette.neutral) && typeof theme.palette.neutral !== "object") {
    throw new Error("buildFlexlayoutVars: theme.palette.neutral is missing");
  }
  if (!theme.radii) {
    throw new Error("buildFlexlayoutVars: theme.radii is missing");
  }
  const { palette } = theme;
  const dark = palette.mode === "dark";
  const accent = palette.primary.main;
  const text = palette.text.primary;
  const bgAlpha = 1.0;
  const surface = (color: string): string => (bgAlpha < 1 ? alpha(color, bgAlpha) : color);

  const vars: Record<string, string> = {
    "--color-text": text,
    "--color-background": palette.background.default,
    "--color-base": palette.background.paper,
    "--color-drag1": accent,
    "--color-drag2": palette.success.main,
    "--color-drag1-background": alpha(accent, 0.15),
    "--color-drag2-background": alpha(palette.success.main, 0.1),

    "--font-size": `${theme.typography.fontSize}px`, // the unit is required

    "--color-overflow": "var(--color-5)",
    "--color-icon": "var(--color-5)",

    // translucent surfaces (derived from the neutral scale)
    "--color-bg-1": surface(theme.palette.neutral[FLEX_NEUTRAL_INDEX[0]]),

    "--color-tabset-background": "var(--color-bg-1)",
    "--color-tabset-background-selected": "var(--color-bg-1)",
    "--color-tabset-background-maximized": "var(--color-bg-1)",

    "--color-border-tab-content": "var(--color-bg-1)",
    "--color-border-background": "var(--color-bg-1)",

    // keep text input and popups opaque for readability

    "--color-tab-content": "var(--color-background)",
    "--color-tab-selected": accent,
    "--color-tab-selected-background": "var(--color-background)",
    "--color-tab-unselected": "var(--color-5)",
    "--color-tab-unselected-background": "transparent",
    "--color-tab-textbox": "var(--color-text)",
    "--color-tab-textbox-background": "var(--color-1)",

    "--color-border-tab-selected": accent,
    "--color-border-tab-selected-background": "var(--color-background)",
    "--color-border-tab-unselected": "var(--color-5)",
    "--color-border-tab-unselected-background": "var(--color-bg-1)",

    "--color-splitter": bgAlpha < 1 ? surface(theme.palette.neutral[FLEX_NEUTRAL_INDEX[0]]) : "var(--color-1)",
    "--color-splitter-hover": dark ? "var(--color-3)" : "var(--color-4)",
    "--color-splitter-drag": "var(--color-4)",
    "--color-splitter-handle": "var(--color-3)",

    "--color-drag-rect-border": "var(--color-3)",
    "--color-drag-rect-background": "var(--color-background)",
    "--color-drag-rect": "var(--color-text)",

    "--color-popup-border": "var(--color-2)",
    "--color-popup-unselected": "var(--color-text)",
    "--color-popup-unselected-background": "var(--color-1)",
    "--color-popup-selected": accent,
    "--color-popup-selected-background": "var(--color-2)",

    "--color-edge-marker": "var(--color-3)",
    "--color-edge-icon": dark ? "var(--color-5)" : "var(--color-6)",

    "--color-mini-scroll-indicator": alpha(text, 0.1),
    "--color-mini-scroll-indicator-hovered": alpha(text, 0.3),

    "--color-toolbar-button-hover": "var(--color-2)",
    "--tab-button-radius": `${theme.radii.m}px`,
    "--border-button-radius": `${theme.radii.s}px`,
    "--color-float-window-header-background": "var(--color-tabset-background)",
    "--color-tab-divider": dark ? "var(--color-2)" : "var(--color-3)",
    "--shadow-popup": dark
      ? "0 10px 15px -3px rgba(0, 0, 0, 0.4), 0 4px 6px -2px rgba(0, 0, 0, 0.2)"
      : "0 4px 6px -1px rgba(0, 0, 0, 0.1), 0 2px 4px -1px rgba(0, 0, 0, 0.06)",
    "--shadow-border-button-selected": dark ? "0 1px 2px rgba(0, 0, 0, 0.2)" : "0 1px 2px rgba(0, 0, 0, 0.05)",
    "--tab-button-padding": dark ? "1px 6px" : "1px 12px",
    "--fl-color-icon": "var(--color-icon)",
  };
  if (bgAlpha < 1) {
    vars["--color-tab-content"] = "transparent";
    vars["--color-tab-selected-background"] = "var(--color-bg-1)";
    vars["--color-border-tab-selected-background"] = "var(--color-bg-1)";
  }

  // Use the neutral scale of the theme (as documented), instead of re-blending text/background
  FLEX_NEUTRAL_INDEX.forEach((index, i) => {
    vars[`--color-${i + 1}`] = theme.palette.neutral[index];
  });
  return vars;
}
