// Add polyfills for backward compatibility with older browsers
import "react-app-polyfill/ie11";
import "react-app-polyfill/stable";
import "@app-theme/renderer/styles/flexlayout.css"; // colors are injected at runtime by the active AppTheme
import { configurePersistence, setChromeColorResolver } from "@app-settings/renderer";
import { configureThemes, getChromeColor } from "@app-theme/renderer";
import packageJson from "../../package.json";
import App from "./App";
import { bootstrap } from "./bootstrap";
import CliArgsProvider from "./context/CliArgsContext";

configurePersistence({
  appName: "mas",
  appVersion: packageJson.version,
  legacy: { indexedDbName: "AppDB", localStorageSettingsKey: "SettingsContext:config" },
});
configureThemes({ appVersion: packageJson.version, folderApi: window.dialogManager });
setChromeColorResolver(getChromeColor);

bootstrap(App, { wrapper: CliArgsProvider, loadingMessage: "Loading settings..." });
