import {
  AppStateProvider,
  configurePersistence,
  PersistenceGate,
  SettingsProvider,
  setChromeColorResolver,
} from "@app-settings/renderer";
import { configureThemes, getChromeColor } from "@app-theme/renderer";
import { installFatalErrorOverlay, RootErrorBoundary } from "@app-window/renderer";
import type { ComponentType, ReactNode } from "react";
import { createRoot } from "react-dom/client";
import appIcon from "@/renderer/assets/mas.png";
import { BootThemeProvider } from "@/renderer/components/loading/BootThemeProvider";
import { LoadingScreen } from "@/renderer/components/loading/LoadingScreen";
import AppThemeProvider from "@/renderer/context/AppThemeContext";
import ProviderStack from "@/renderer/ProviderStack";
import packageJson from "../../package.json";
import { SETTINGS_DEF } from "./settings/definitions";

export interface BootstrapOptions {
  /** Id of the DOM element the app is mounted to */
  rootId?: string;
  /** Message shown while persisted settings are loading */
  loadingMessage?: string;
  /** Optional outermost wrapper, e.g. a provider that needs props */
  wrap?: (children: ReactNode) => ReactNode;
  /** Icon URL shown in the custom title bar (default: assets/mas.png) */
  icon?: string;
}

const identity = (children: ReactNode): ReactNode => children;

/**
 * Configure the libraries. Every window (main and external) goes through bootstrap(),
 * so this must not be done in a single entry point.
 */
function configureLibraries(): void {
  configurePersistence({
    appName: "mas",
    appVersion: packageJson.version,
    legacy: { indexedDbName: "AppDB", localStorageSettingsKey: "SettingsContext:config" },
  });
  configureThemes({ appVersion: packageJson.version, folderApi: window.dialogManager });
  setChromeColorResolver(getChromeColor);
}

export function bootstrap(
  App: ComponentType,
  { rootId = "root", loadingMessage = "Loading settings...", wrap = identity, icon = appIcon }: BootstrapOptions = {}
): void {
  const container = document.getElementById(rootId);

  if (!container) {
    console.error(`[bootstrap] Root element "#${rootId}" not found`);
    return;
  }

  installFatalErrorOverlay(container);
  // must run before the first render: the providers read the configuration on mount
  configureLibraries();

  const tree = (
    <SettingsProvider definitions={SETTINGS_DEF}>
      <AppStateProvider>
        {/* The gate is above AppThemeProvider: the theme is never built from default settings (no flicker) */}
        <PersistenceGate
          fallback={
            <BootThemeProvider>
              <LoadingScreen message={loadingMessage} />
            </BootThemeProvider>
          }
        >
          <AppThemeProvider>
            <ProviderStack icon={icon}>
              <App />
            </ProviderStack>
          </AppThemeProvider>
        </PersistenceGate>
      </AppStateProvider>
    </SettingsProvider>
  );

  createRoot(container).render(<RootErrorBoundary>{wrap(tree)}</RootErrorBoundary>);
}
