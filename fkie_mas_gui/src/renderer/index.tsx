// Add polyfills for backward compatibility with older browsers
import "react-app-polyfill/ie11";
import "react-app-polyfill/stable";
import "./assets/flexlayout/flexlayout.css"; // colors are injected at runtime by the active AppTheme
import { configurePersistence, setChromeColorResolver } from "@app-settings/renderer";
import packageJson from "../../package.json";
import App from "./App";
import { bootstrap } from "./bootstrap";
import CliArgsProvider from "./context/CliArgsContext";
import { getChromeColor } from "./themes/buildMuiTheme";

configurePersistence({
  appName: "mas",
  appVersion: packageJson.version,
  legacy: { indexedDbName: "AppDB", localStorageSettingsKey: "SettingsContext:config" },
});
setChromeColorResolver(getChromeColor);

bootstrap(App, { wrapper: CliArgsProvider, loadingMessage: "Loading settings..." });
