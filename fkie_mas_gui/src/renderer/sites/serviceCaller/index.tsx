// Add polyfills for backward compatibility with older browsers
import "react-app-polyfill/ie11";
import "react-app-polyfill/stable";
import srvIcon from "@/renderer/assets/google_sync_alt.png";
import { bootstrap } from "@/renderer/bootstrap";
import ServiceCallerApp from "./App";

bootstrap(ServiceCallerApp, { loadingMessage: "Loading settings...", icon: srvIcon });
