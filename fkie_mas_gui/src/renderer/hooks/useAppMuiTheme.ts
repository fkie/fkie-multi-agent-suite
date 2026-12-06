import { Theme } from "@mui/material/styles";
import { useMemo } from "react";
import { useSetting } from "@/renderer/hooks/useSetting";
import { buildMuiTheme } from "@/renderer/themes/buildMuiTheme";
import { useAppThemeContext } from "../context/AppThemeContext";

/** Builds the MUI theme from the active AppTheme and the font/tooltip settings. */
export function useAppMuiTheme(): Theme {
  const { activeTheme } = useAppThemeContext();
  const [fontSize] = useSetting<number>("fontSize");
  const [tooltipDelay] = useSetting<number>("tooltipEnterDelay");
  return useMemo(() => buildMuiTheme(activeTheme, { fontSize, tooltipDelay }), [activeTheme, fontSize, tooltipDelay]);
}
