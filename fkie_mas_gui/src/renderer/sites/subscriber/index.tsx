// Add polyfills for backward compatibility with older browsers
import "react-app-polyfill/ie11";
import "react-app-polyfill/stable";
import subIcon from "@/renderer/assets/google_chat_bubble.png";
import { bootstrap } from "@/renderer/bootstrap";
import SubscriberApp from "./App";

bootstrap(SubscriberApp, { loadingMessage: "Loading settings...", icon: subIcon });
