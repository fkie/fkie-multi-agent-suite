import { CssBaseline } from "@mui/material";
import { ThemeProvider } from "@mui/material/styles";
import React, { useMemo } from "react";
import { usePrefersDark } from "@/renderer/hooks/usePrefersDark";
import { buildMuiTheme } from "@/renderer/themes/buildMuiTheme";
import { MAS_DARK_THEME, MAS_LIGHT_THEME } from "@/renderer/themes/builtinThemes";

/** Minimal theme for the loading screen: settings are not loaded yet, so only the system preference is known. */
export function BootThemeProvider({ children }: { children: React.ReactNode }): React.ReactElement {
  const prefersDark = usePrefersDark();
  const theme = useMemo(
    () => buildMuiTheme(prefersDark ? MAS_DARK_THEME : MAS_LIGHT_THEME, { fontSize: 14 }),
    [prefersDark]
  );
  return (
    <ThemeProvider theme={theme}>
      <CssBaseline />
      {children}
    </ThemeProvider>
  );
}
