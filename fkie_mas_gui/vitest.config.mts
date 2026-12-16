import { resolve } from "node:path";
import { defineConfig } from "vitest/config";

export default defineConfig({
  resolve: {
    alias: [
      // specific aliases first
      { find: "@app-cli", replacement: resolve("src/lib/app-cli") },
      { find: "@app-logger", replacement: resolve("src/lib/app-logger") },
      { find: "@app-settings", replacement: resolve("src/lib/app-settings") },
      { find: "@app-theme", replacement: resolve("src/lib/app-theme") },
      { find: "@app-window", replacement: resolve("src/lib/app-window") },
      { find: /^@\//, replacement: `${resolve("src")}/` },
    ],
  },
  test: {
    environment: "node",
    include: ["src/**/*.test.ts"],
  },
});
