import darkScrollbar from "@mui/material/darkScrollbar";
import { alpha, createTheme, darken, lighten, Theme, ThemeOptions } from "@mui/material/styles";
import { blend } from "./colorUtils";
import { AppTheme, AppThemeHues, AppThemeRadii, NEUTRAL_COUNT } from "./cosmicTheme";
import { buildRegisteredStyles } from "./extraStyles";
import { buildFlexlayoutVars } from "./flexlayoutVars";
import { buildJsonViewStyles } from "./jsonViewStyles";

// Extra theme data, so Flexlayout / JSON view / Monaco can be derived from the MUI theme only.
// Only plain objects of strings/numbers are used (safe for CSS variable generation).
declare module "@mui/material/styles" {
  interface Palette {
    neutral: Record<number, string>;
    hues: AppThemeHues;
    windowHint: string;
  }
  interface PaletteOptions {
    neutral?: Record<number, string>;
    hues?: AppThemeHues;
    windowHint?: string;
  }
  interface Theme {
    radii: AppThemeRadii;
  }
  interface ThemeOptions {
    radii?: AppThemeRadii;
  }
}

export interface MuiThemeParams {
  fontSize: number;
  /** Tooltip enter delay in ms. */
  tooltipDelay?: number;
}

const DEFAULT_TOOLTIP_DELAY = 500;
const DEFAULT_FONT_SIZE = 14;

export const getChromeColor = (theme: Theme, color: string): string =>
  theme.palette.mode === "dark" ? lighten(color, 0.08) : darken(color, 0.06);

/** Scrollbar colors: neutral steps for dark, blends of background/text for light. */
function scrollbarColors(t: Theme): { track: string; thumb: string; active: string } {
  if (t.palette.mode === "dark") {
    return { track: t.palette.neutral[2], thumb: t.palette.neutral[4], active: t.palette.neutral[5] };
  }
  const bg = t.palette.background.default;
  const fg = t.palette.text.primary;
  return { track: bg, thumb: blend(bg, fg, 0.25), active: blend(bg, fg, 0.4) };
}

export function buildMuiTheme(theme: AppTheme, { fontSize, tooltipDelay }: MuiThemeParams): Theme {
  const c = theme.colors;
  if (c.neutral.length !== NEUTRAL_COUNT) {
    throw new Error(`Theme '${theme.id}': expected ${NEUTRAL_COUNT} neutral colors, got ${c.neutral.length}`);
  }
  const size = Number.isFinite(fontSize) && fontSize > 0 ? fontSize : DEFAULT_FONT_SIZE;
  const delay = tooltipDelay ?? DEFAULT_TOOLTIP_DELAY;
  const neutral = Object.fromEntries(c.neutral.map((value, i) => [i, value])) as Record<number, string>;

  const options: ThemeOptions = {
    cssVariables: true,
    palette: {
      mode: theme.mode,
      primary: { main: c.accent },
      secondary: { main: c.hues.purple },
      error: { main: c.error },
      warning: { main: c.warning },
      success: { main: c.success },
      info: { main: c.hues.blue },
      background: { default: c.background, paper: c.surface },
      text: { primary: c.text, secondary: alpha(c.text, 0.7), disabled: alpha(c.text, 0.45) },
      divider: alpha(c.text, 0.12),
      action: {
        active: c.text,
        hover: alpha(c.text, 0.08),
        selected: alpha(c.text, 0.16),
        disabled: alpha(c.text, 0.3),
        disabledBackground: alpha(c.text, 0.12),
      },
      neutral,
      hues: c.hues,
      windowHint: c.windowHint,
    },
    radii: theme.radii,
    shape: { borderRadius: theme.radii.s },
    typography: { fontSize: size, fontFamily: "IBM Plex, sans" },
    components: {
      MuiCssBaseline: {
        // Function form: receives the final theme, so derived styles use the same palette
        styleOverrides: (t) => ({
          html: {
            ...darkScrollbar(scrollbarColors(t)),
            // scrollbarWidth for Firefox
            scrollbarWidth: "thin",
            colorScheme: t.palette.mode,
          },
          body: {
            "& .flexlayout__layout": buildFlexlayoutVars(t),
            ...buildJsonViewStyles(t),
            // styles registered by the host application (e.g. leaflet)
            ...buildRegisteredStyles(t),
          },
        }),
      },
      // No elevation overlay: keeps the exact surface color of the palette in dark mode
      MuiPaper: { styleOverrides: { root: { backgroundImage: "none" } } },
      MuiButton: { defaultProps: { size: "small" } },
      MuiFilledInput: { defaultProps: { margin: "dense" } },
      MuiFormControl: { defaultProps: { margin: "dense" } },
      MuiFormHelperText: { defaultProps: { margin: "dense" } },
      MuiIconButton: { defaultProps: { size: "small" } },
      MuiInputBase: {
        defaultProps: { margin: "dense" },
      },
      MuiInputLabel: { defaultProps: { margin: "dense" } },
      MuiListItem: { defaultProps: { dense: true } },
      MuiOutlinedInput: { defaultProps: { margin: "dense" } },
      MuiFab: { defaultProps: { size: "small" } },
      MuiTable: { defaultProps: { size: "small" } },
      MuiTextField: { defaultProps: { margin: "dense" } },
      MuiToolbar: { defaultProps: { variant: "dense" } },
      MuiTooltip: { defaultProps: { enterDelay: delay, enterNextDelay: delay } },
      MuiAlert: {
        styleOverrides: {
          root: ({ ownerState, theme: t }) => {
            // Only adjust the default ("standard") variant
            if (ownerState.variant && ownerState.variant !== "standard") return {};
            const main = t.palette[ownerState.color ?? ownerState.severity ?? "success"]?.main;
            if (!main) return {};
            return {
              color: t.palette.text.primary,
              backgroundColor: alpha(main, 0.16),
              border: `1px solid ${alpha(main, 0.4)}`,
              "& .MuiAlert-icon": { color: main },
            };
          },
        },
      },
      MuiSwitch: {
        styleOverrides: {
          // Unchecked thumb: themed neutral instead of the fixed MUI grey
          switchBase: ({ theme: t }) => ({
            color: t.palette.neutral[9],
            // Same specificity as the MUI default, defined later -> wins
            "&.Mui-disabled": {
              color: t.palette.neutral[3],
            },
          }),
          // Unchecked track: text color; MUI applies its own opacity (0.3 / 0.38)
          track: ({ theme: t }) => ({
            backgroundColor: t.palette.text.primary,
          }),
        },
      },
    },
  };

  return createTheme(options);
}
