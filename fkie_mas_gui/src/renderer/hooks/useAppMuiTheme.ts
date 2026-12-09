import { Theme } from "@mui/material/styles";
import { useMemo } from "react";
import { useSetting } from "@/renderer/hooks/useSetting";
import { buildMuiTheme } from "@/renderer/themes/buildMuiTheme";
import { MAS_DARK_THEME } from "@/renderer/themes/builtinThemes";
import { useAppThemeContext } from "../context/AppThemeContext";

/** Builds the MUI theme from the active AppTheme and the font/tooltip settings. */
export function useAppMuiTheme(): Theme {
  const { activeTheme } = useAppThemeContext();
  const [fontSize] = useSetting<number>("fontSize");
  const [tooltipDelay] = useSetting<number>("tooltipEnterDelay");
  return useMemo(() => {
    try {
      return buildMuiTheme(activeTheme, { fontSize, tooltipDelay });
    } catch (error) {
      // A broken imported theme must never crash the whole UI
      console.error(`[useAppMuiTheme] Theme '${activeTheme.id}' failed, using fallback:`, error);
      return buildMuiTheme(MAS_DARK_THEME, { fontSize, tooltipDelay });
    }
  }, [activeTheme, fontSize, tooltipDelay]);
}
