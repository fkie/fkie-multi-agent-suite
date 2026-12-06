import { CssBaseline } from "@mui/material";
import { ThemeProvider } from "@mui/material/styles";
import { SnackbarProvider } from "notistack";
import React, { useEffect } from "react";
import { BrowserRouter } from "react-router-dom";

import packageJson from "../../package.json";
import ThemeFolderScan from "./components/SettingsModal/ThemeFolderScan";
import { ElectronProvider } from "./context/ElectronContext";
import { LoggingProvider } from "./context/LoggingContext";
import { NavigationProvider } from "./context/NavigationContext";
import { RosProviderReact } from "./context/RosContext";
import { useAppMuiTheme } from "./hooks/useAppMuiTheme";
import { setupEditorWindowBridge } from "./monaco/EditorEventBridge";

const RESIZE_OBSERVER_MESSAGES = [
  "ResizeObserver loop limit exceeded",
  "ResizeObserver loop completed with undelivered notifications.",
];

const handleWindowError = (e: ErrorEvent): void => {
  // fix "ResizeObserver loop limit exceeded" while change size of the editor
  if (!RESIZE_OBSERVER_MESSAGES.includes(e.message)) return;
  for (const id of ["webpack-dev-server-client-overlay-div", "webpack-dev-server-client-overlay"]) {
    document.getElementById(id)?.setAttribute("style", "display: none");
  }
};

/** Must be rendered inside SettingsProvider, AppStateProvider and AppThemeProvider. */
export default function ProviderStack({ children }: { children: React.ReactNode }): React.JSX.Element {
  const muiTheme = useAppMuiTheme();

  useEffect(() => {
    // Anything in here is fired on component mount.
    window.APP_VERSION = packageJson.version;
    window.addEventListener("error", handleWindowError);
    setupEditorWindowBridge();
    return (): void => {
      // Anything in here is fired on component unmount.
      window.removeEventListener("error", handleWindowError);
    };
  }, []);

  return (
    <ThemeProvider theme={muiTheme}>
      <CssBaseline />
      <SnackbarProvider
        maxSnack={4}
        autoHideDuration={5000}
        anchorOrigin={{
          vertical: "bottom",
          horizontal: "right",
        }}
        dense
        // preventDuplicate <= Do not use here: this causes the editor to lose focus. Use in enqueueSnackbar instead.
      >
        <LoggingProvider>
          <ThemeFolderScan />
          <ElectronProvider>
            <RosProviderReact>
              <NavigationProvider>
                <BrowserRouter>{children}</BrowserRouter>
              </NavigationProvider>
            </RosProviderReact>
          </ElectronProvider>
        </LoggingProvider>
      </SnackbarProvider>
    </ThemeProvider>
  );
}
