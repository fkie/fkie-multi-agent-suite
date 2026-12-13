// Add polyfills for backward compatibility with older browsers
import "react-app-polyfill/ie11";
import "react-app-polyfill/stable";
import "@app-theme/renderer/styles/flexlayout.css";
import { type CliArgsDefinitions, CliArgsProvider } from "@app-cli/renderer";
import App from "./App";
import CliArgs from "./assets/cliArgs.json";
import { bootstrap } from "./bootstrap";

// module constant: the provider reloads when the reference changes
const DEFINITIONS = CliArgs as CliArgsDefinitions;

bootstrap(App, {
  wrap: (children) => <CliArgsProvider definitions={DEFINITIONS}>{children}</CliArgsProvider>,
  loadingMessage: "Loading settings...",
});
