// Add polyfills for backward compatibility with older browsers
import "react-app-polyfill/ie11";
import "react-app-polyfill/stable";
import srvIcon from "@/renderer/assets/google_troubleshoot.png";
import { bootstrap } from "@/renderer/bootstrap";
import ServiceIntrospectionApp from "./App";

bootstrap(ServiceIntrospectionApp, { loadingMessage: "Loading settings...", icon: srvIcon });
