// Add polyfills for backward compatibility with older browsers
import "react-app-polyfill/ie11";
import "react-app-polyfill/stable";
import actionIcon from "@/renderer/assets/google_troubleshoot.png";
import { bootstrap } from "@/renderer/bootstrap";
import ActionIntrospectionApp from "./App";

bootstrap(ActionIntrospectionApp, { loadingMessage: "Loading settings...", icon: actionIcon });
