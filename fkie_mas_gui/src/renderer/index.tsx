// Add polyfills for backward compatibility with older browsers
import "react-app-polyfill/ie11";
import "react-app-polyfill/stable";
import "@app-theme/renderer/styles/flexlayout.css";
import App from "./App";
import { bootstrap } from "./bootstrap";
import CliArgsProvider from "./context/CliArgsContext";

bootstrap(App, { wrapper: CliArgsProvider, loadingMessage: "Loading settings..." });
