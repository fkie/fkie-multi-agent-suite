import { getChromeColor } from "@app-theme/renderer";
import { Box, CssBaseline } from "@mui/material";
import { ThemeProvider } from "@mui/material/styles";
import { SnackbarProvider } from "notistack";
import React, { useEffect } from "react";
import { BrowserRouter } from "react-router-dom";
import ThemeFolderScan from "./components/SettingsModal/ThemeFolderScan";
import TitleBar from "./components/TitleBar/TitleBar";
import WindowPrefsSync from "./components/TitleBar/WindowPrefsSync";
import { ElectronProvider } from "./context/ElectronContext";
import { LoggingProvider } from "./context/LoggingProvider";
import { NavigationProvider } from "./context/NavigationContext";
import { RosProviderReact } from "./context/RosContext";
import { useAppMuiTheme } from "./hooks/useAppMuiTheme";
import { useWindowState } from "./hooks/useWindowState";
import { setupEditorWindowBridge } from "./monaco/EditorEventBridge";

// Width of the frame around the content (px)
const FRAME_WIDTH = 2;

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
    window.addEventListener("error", handleWindowError);
    const disposeEditorBridge = setupEditorWindowBridge();
    return (): void => {
      window.removeEventListener("error", handleWindowError);
      disposeEditorBridge();
    };
  }, []);

  // Custom title bar is only used in frameless mode
  const customFrame = Boolean(windowState && !windowState.frame);

  const content = (
    <Box
      sx={{
        display: "flex",
        flexDirection: "column",
        height: "100vh",
        width: "100%",
        overflow: "hidden",
        bgcolor: customFrame ? (theme) => getChromeColor(theme, theme.palette.background.paper) : undefined,
      }}
    >
      {/* Conditional slot: the position in the tree stays stable, so children are not remounted */}
      {customFrame && windowState && <TitleBar state={windowState} icon={icon} />}
      <Box
        sx={{
          flex: 1,
          minHeight: 0, // allow shrinking below the content height
          position: "relative",
          overflow: "hidden",
          bgcolor: customFrame ? "background.default" : undefined,
          mx: customFrame ? `${FRAME_WIDTH}px` : 0,
          mb: customFrame ? `${FRAME_WIDTH}px` : 0,
        }}
      >
        {children}
      </Box>
    </Box>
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
