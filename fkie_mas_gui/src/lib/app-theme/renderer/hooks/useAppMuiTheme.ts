import { Theme } from "@mui/material/styles";
import { useMemo } from "react";
import { useAppThemeContext } from "../context/AppThemeContext";
import { buildMuiTheme, MuiThemeParams } from "../themes/buildMuiTheme";

/** Builds the MUI theme from the active AppTheme and the given font/tooltip values. */
export function useAppMuiTheme({ fontSize, tooltipDelay }: MuiThemeParams): Theme {
  const { activeTheme, fallbackTheme } = useAppThemeContext();
  return useMemo(() => {
    try {
      return buildMuiTheme(activeTheme, { fontSize, tooltipDelay });
    } catch (error) {
      // A broken imported theme must never crash the whole UI
      console.error(`[useAppMuiTheme] Theme '${activeTheme.id}' failed, using fallback:`, error);
      return buildMuiTheme(fallbackTheme, { fontSize, tooltipDelay });
    }
  }, [activeTheme, fallbackTheme, fontSize, tooltipDelay]);
}
