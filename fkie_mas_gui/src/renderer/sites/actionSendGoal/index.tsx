// Add polyfills for backward compatibility with older browsers
import "react-app-polyfill/ie11";
import "react-app-polyfill/stable";
import actionIcon from "@/renderer/assets/google_start.png";
import { bootstrap } from "@/renderer/bootstrap";
import ActionSendGoalApp from "./App";

bootstrap(ActionSendGoalApp, { loadingMessage: "Loading settings...", icon: actionIcon });
