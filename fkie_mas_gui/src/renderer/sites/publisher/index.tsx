// Add polyfills for backward compatibility with older browsers
import "react-app-polyfill/ie11";
import "react-app-polyfill/stable";
import pubIcon from "@/renderer/assets/google_play_circle.png";
import { bootstrap } from "@/renderer/bootstrap";
import PublisherApp from "./App";

bootstrap(PublisherApp, { loadingMessage: "Loading settings...", icon: pubIcon });
