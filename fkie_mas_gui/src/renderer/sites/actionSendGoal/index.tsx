// Add polyfills for backward compatibility with older browsers
import "react-app-polyfill/ie11";
import "react-app-polyfill/stable";
import { bootstrap } from "@/renderer/bootstrap";
import ActionSendGoalApp from "./App";

bootstrap(ActionSendGoalApp, { loadingMessage: "Loading settings..." });
