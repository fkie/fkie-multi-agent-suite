import { join } from "node:path";
import { setupWindows } from "@app-window/main";

// __dirname is out/main (bundled)
export const windows = setupWindows({ appName: "mas", preloadPath: join(__dirname, "../preload/index.js") });
