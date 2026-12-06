import darkScrollbar from "@mui/material/darkScrollbar";
import { createTheme, Theme, ThemeOptions } from "@mui/material/styles";
import { toRgba } from "./colorUtils";
import { AppTheme } from "./cosmicTheme";
import { buildFlexlayoutVars } from "./flexlayoutVars";
import { buildJsonViewStyles } from "./jsonViewStyles";

export interface MuiThemeParams {
  fontSize: number;
  /** Tooltip enter delay in ms. */
  tooltipDelay?: number;
}

const DEFAULT_TOOLTIP_DELAY = 500;

export function buildMuiTheme(theme: AppTheme, { fontSize, tooltipDelay }: MuiThemeParams): Theme {
  const c = theme.colors;
  const dark = theme.mode === "dark";
  const delay = tooltipDelay ?? DEFAULT_TOOLTIP_DELAY;
  // Severity -> main color from the active AppTheme
  const severityColor: Record<string, string> = {
    info: c.accent,
    success: c.success,
    warning: c.warning,
    error: c.error,
  };
  const options: ThemeOptions = {
    palette: {
      mode: theme.mode,
      primary: { main: c.accent },
      secondary: { main: c.hues.purple },
      error: { main: c.error },
      warning: { main: c.warning },
      success: { main: c.success },
      info: { main: c.hues.blue },
      background: { default: c.background, paper: c.surface },
      text: {
        primary: c.text,
        secondary: toRgba(c.text, 0.7),
        disabled: toRgba(c.text, 0.45),
      },
      divider: toRgba(c.text, 0.12),
      action: {
        active: c.text,
        hover: toRgba(c.text, 0.08),
        selected: toRgba(c.text, 0.16),
        disabled: toRgba(c.text, 0.3),
        disabledBackground: toRgba(c.text, 0.12),
      },
    },
    shape: { borderRadius: theme.radii.s },
    typography: { fontSize, fontFamily: "IBM Plex, sans" },
    components: {
      MuiCssBaseline: {
        styleOverrides: {
          html: {
            ...(dark ? darkScrollbar({ track: c.neutral[2], thumb: c.neutral[4], active: c.neutral[5] }) : {}),
            // scrollbarWidth for Firefox
            scrollbarWidth: "thin",
            colorScheme: theme.mode,
          },
          body: {
            "& .flexlayout__layout": buildFlexlayoutVars(theme, fontSize),
            ...buildJsonViewStyles(theme),
          },
        },
      },
      MuiContainer: {
        styleOverrides: {
          root: { paddingLeft: "4px", paddingRight: "4px", paddingTop: "1px", paddingBottom: "1px" },
        },
      },
      MuiButton: { defaultProps: { size: "small" } },
      MuiFilledInput: { defaultProps: { margin: "dense" } },
      MuiFormControl: { defaultProps: { margin: "dense" } },
      MuiFormHelperText: { defaultProps: { margin: "dense" } },
      MuiIconButton: { defaultProps: { size: "small" } },
      MuiInputBase: { defaultProps: { margin: "dense" } },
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
          root: ({ ownerState }) => {
            const main = severityColor[ownerState.color ?? ownerState.severity ?? "success"];
            if (!main) return {};
            // Only adjust the default ("standard") variant
            if (ownerState.variant && ownerState.variant !== "standard") return {};
            return {
              color: c.text,
              backgroundColor: toRgba(main, 0.16),
              border: `1px solid ${toRgba(main, 0.4)}`,
              "& .MuiAlert-icon": { color: main },
            };
          },
        },
      },
    },
  };

  return createTheme(options);
}
