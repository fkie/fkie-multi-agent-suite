import { Box, CssBaseline } from "@mui/material";
import { ThemeProvider } from "@mui/material/styles";
import { SnackbarProvider } from "notistack";
import React, { useEffect } from "react";
import { BrowserRouter } from "react-router-dom";

import packageJson from "../../package.json";
import ThemeFolderScan from "./components/SettingsModal/ThemeFolderScan";
import TitleBar from "./components/TitleBar/TitleBar";
import WindowPrefsSync from "./components/TitleBar/WindowPrefsSync";
import { ElectronProvider } from "./context/ElectronContext";
import { LoggingProvider } from "./context/LoggingContext";
import { NavigationProvider } from "./context/NavigationContext";
import { RosProviderReact } from "./context/RosContext";
import { useAppMuiTheme } from "./hooks/useAppMuiTheme";
import { useWindowState } from "./hooks/useWindowState";
import { setupEditorWindowBridge } from "./monaco/EditorEventBridge";
import { getChromeColor } from "./themes/buildMuiTheme";

// Width of the frame around the content (px)
const FRAME_WIDTH = 4;

// Set synchronously: child effects run before parent effects and may already need the version
window.APP_VERSION = packageJson.version;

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
export default function ProviderStack({
  children,
  icon,
}: {
  children: React.ReactNode /** Icon URL for the custom title bar */;
  icon: string;
}): React.JSX.Element {
  const muiTheme = useAppMuiTheme();
  const windowState = useWindowState();

  useEffect(() => {
    // Anything in here is fired on component mount.
    window.addEventListener("error", handleWindowError);
    setupEditorWindowBridge();
    return (): void => {
      // Anything in here is fired on component unmount.
      window.removeEventListener("error", handleWindowError);
    };
  }, []);

  // Custom title bar
  const content =
    windowState && !windowState.frame ? (
      <Box
        sx={{
          display: "flex",
          flexDirection: "column",
          height: "100vh",
          width: "100vw",
          overflow: "hidden",
          bgcolor: (theme) => getChromeColor(theme, theme.palette.background.paper),
        }}
      >
        <TitleBar state={windowState} icon={icon} />
        <Box
          sx={{
            flex: 1,
            minHeight: 0,
            position: "relative",
            overflow: "hidden",
            bgcolor: "background.default",
            mx: `${FRAME_WIDTH}px`,
            mb: `${FRAME_WIDTH}px`,
          }}
        >
          {children}
        </Box>
      </Box>
    ) : (
      children
    );

  return (
    <ThemeProvider theme={muiTheme}>
      <CssBaseline />
      <SnackbarProvider
        maxSnack={4}
        autoHideDuration={5000}
        anchorOrigin={{ vertical: "bottom", horizontal: "right" }}
        dense
        // preventDuplicate <= Do not use here: this causes the editor to lose focus. Use in enqueueSnackbar instead.
      >
        <WindowPrefsSync />
        <LoggingProvider>
          <ThemeFolderScan />
          <ElectronProvider>
            <RosProviderReact>
              <NavigationProvider>
                <BrowserRouter>{content}</BrowserRouter>
              </NavigationProvider>
            </RosProviderReact>
          </ElectronProvider>
        </LoggingProvider>
      </SnackbarProvider>
    </ThemeProvider>
  );
}
