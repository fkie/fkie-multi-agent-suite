// Add polyfills for backward compatibility with older browsers
import "react-app-polyfill/ie11";
import "react-app-polyfill/stable";
import terminalIcon from "@/renderer/assets/google_terminal.png";
import { bootstrap } from "@/renderer/bootstrap";
import TerminalApp from "./App";

bootstrap(TerminalApp, { loadingMessage: "Loading settings...", icon: terminalIcon });
