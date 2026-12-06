// Add polyfills for backward compatibility with older browsers
import "react-app-polyfill/ie11";
import "react-app-polyfill/stable";
import "./assets/flexlayout/flexlayout.css"; // colors are injected at runtime by the active AppTheme
import App from "./App";
import { bootstrap } from "./bootstrap";
import CliArgsProvider from "./context/CliArgsContext";

bootstrap(App, { wrapper: CliArgsProvider, loadingMessage: "Loading settings..." });
