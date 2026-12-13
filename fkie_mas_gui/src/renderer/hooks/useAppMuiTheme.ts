import { useSetting } from "@app-settings/renderer";
import { useAppMuiTheme as useBaseMuiTheme } from "@app-theme/renderer";
import type { Theme } from "@mui/material/styles";

/** Builds the MUI theme from the active AppTheme and the font/tooltip settings. */
export function useAppMuiTheme(): Theme {
  const [fontSize] = useSetting<number>("fontSize");
  const [tooltipDelay] = useSetting<number>("tooltipEnterDelay");
  return useBaseMuiTheme({ fontSize, tooltipDelay });
}
