/**
 * This module executes inside of electron's main process. You can start
 * electron renderer process from here and communicate with the other processes
 * through IPC.
 */

import { spawn } from "node:child_process";
import fs from "node:fs";
import os from "node:os";
import path, { join } from "node:path";
import { createStorageRouter, isLoopbackHost, resolveApiToken, setupStorage } from "@app-settings/main";
import { electronApp, is, optimizer } from "@electron-toolkit/utils";
import appIcon from "@public/mas.png?asset";
import { app, BrowserWindow, shell } from "electron";
import log from "electron-log";
import express from "express";
import RateLimit from "express-rate-limit";
import * as sourceMap from "source-map-support";
import { AutoUpdateManager, DialogManager, registerHandlers, ShutdownManager } from "./IPC";
import { createAppWindow } from "./IPC/appWindow";
import CommandExecutor, { updateDebianPackages } from "./IPC/CommandExecutor";
import CommandLine from "./IPC/CommandLine";
// import { registerStorageHandlers, resolveConfigDir, StorageManager } from "./IPC/StorageManager";
// import { createStorageRouter, isLoopbackHost, resolveApiToken } from "./IPC/storageRoutes";
import { getStartupWindowPrefs, registerWindowControls } from "./IPC/windowControls";
import MenuBuilder from "./menu";

let mainWindow: BrowserWindow | null = null;
let autoUpdateManager: AutoUpdateManager | null = null;
let dialogManager: DialogManager | null = null;
let shutdownManager: ShutdownManager | null = null;
const commandLine: CommandLine = new CommandLine();
const commandExecutor = new CommandExecutor(commandLine);
commandExecutor.registerHandlers();

const installUpdates = commandLine.getArg("update-debs") as boolean;
const installPrerelease = commandLine.getArg("update-debs-prerelease") as boolean;
const headless = commandLine.getArg("headless") as boolean;
const headlessServerPort = commandLine.getArg("headless-server-port") as number;
const headlessServerHost = (commandLine.getArg("headless-server-host") as string) || undefined;
const headlessServerToken = (commandLine.getArg("headless-server-token") as string) || undefined;

type TArgsWithMeta = ReturnType<CommandLine["getArgsWithMeta"]>;

// Disable security warnings and set react app path on dev env
process.env.ELECTRON_DISABLE_SECURITY_WARNINGS = "true";

if (process.env.NODE_ENV === "production") {
  sourceMap.install();
}

// app.disableHardwareAcceleration();
// app.disableDomainBlockingFor3DAPIs();

// const isDebug = process.env.NODE_ENV === 'development' || process.env.DEBUG_PROD === 'true'

// if (isDebug) {
//   // electrondebug()
// }

// const installExtensions = async (): Promise<string | void> => {
//   // const installer = require('electron-devtools-installer')
//   const forceDownload = !!process.env.UPGRADE_EXTENSIONS
//   const extensions = ['REACT_DEVELOPER_TOOLS']

//   return installer(
//     extensions.map((name) => installer[name]),
//     forceDownload
//   ).catch(console.log)
// }

/**
 * Restart detached from the terminal (like "code .") and exit the original process.
 * Only for the packaged Linux app that was started from a terminal.
 */
function detachFromTerminal(): void {
  const args = process.argv.slice(1);
  // modes that need the terminal (output, Ctrl+C) or were explicitly requested to stay
  const foregroundArgs = ["--no-detach", "--help", "--headless", "--update-debs", "--update-debs-prerelease"];
  const fromTerminal = Boolean(process.stdout.isTTY || process.stderr.isTTY);

  if (process.platform !== "linux" || !app.isPackaged || !fromTerminal) return;
  if (process.env.MAS_DETACHED || process.env.APPIMAGE) return; // already detached / AppImage mount would vanish
  if (args.some((arg) => foregroundArgs.includes(arg))) return;

  const child = spawn(process.execPath, args, {
    detached: true,
    stdio: "ignore",
    env: { ...process.env, MAS_DETACHED: "1" },
  });
  // without this handler an async spawn error would be thrown as uncaught exception
  child.on("error", (error) => log.error("Failed to start detached:", error));
  if (child.pid === undefined) {
    log.error("Failed to start detached, continue in foreground");
    return;
  }
  child.unref();
  process.exit(0);
}

detachFromTerminal();

/** Keep the entries (the renderer expects all keys), but never send secret values to a browser. */
function withoutSecrets(meta: TArgsWithMeta): TArgsWithMeta {
  const result: TArgsWithMeta = {};
  for (const [name, entry] of Object.entries(meta)) {
    result[name] = entry.secret ? { ...entry, default: "" } : entry;
  }
  return result;
}

const startServer = async (): Promise<void> => {
  let dirPrefix: string;

  if (__dirname.indexOf("/app.asar/") > 0) {
    dirPrefix = path.join(__dirname, "../renderer");
  } else if (is.dev && process.env.ELECTRON_RENDERER_URL) {
    // Dev mode: Vite serves the renderer, this server only provides the API
    dirPrefix = path.join(__dirname, "../../out/renderer");
  } else {
    dirPrefix = path.join(__dirname, "../../dist/linux-unpacked/resources/app.asar/out/renderer");
  }

  // Resolve symlinks once. null if the directory does not exist (API-only mode).
  const rootDir: string | null = await fs.promises.realpath(dirPrefix).catch(() => null);
  if (!rootDir) {
    if (is.dev && process.env.ELECTRON_RENDERER_URL) {
      log.info(`Static files are served by Vite (${dirPrefix} not found), only the API is available here`);
    } else {
      log.warn(`Renderer directory not found: ${dirPrefix}, only the API is available`);
    }
  }

  /**
   * Map a request path to a real file inside rootDir.
   * Returns the path relative to rootDir, or null if it is invalid, outside of rootDir or does not exist.
   */
  const resolveInsideRoot = async (requestPath: string): Promise<string | null> => {
    if (!rootDir) return null;
    let decoded: string;
    try {
      decoded = decodeURIComponent(requestPath);
    } catch {
      return null; // malformed percent-encoding
    }
    if (decoded.includes("\0")) return null;

    const relPath = decoded === "/" ? "index.html" : decoded;
    try {
      const realPath = await fs.promises.realpath(path.join(rootDir, relPath));
      // compare with path.sep, otherwise "/renderer-evil" would match "/renderer"
      if (realPath !== rootDir && !realPath.startsWith(rootDir + path.sep)) {
        log.warn(`Blocked request outside of root: ${requestPath}`);
        return null;
      }
      const relative = path.relative(rootDir, realPath);
      return relative === "" ? null : relative.split(path.sep).join("/");
    } catch {
      return null; // file does not exist or is not accessible
    }
  };

  const serverApp = express();

  // storage API: own rate limit and its own POST handling, must be registered before the GET-only guard
  const loopbackOnly = isLoopbackHost(headlessServerHost);
  const apiToken = resolveApiToken(storage.names, headlessServerToken);
  serverApp.use("/api/storage", createStorageRouter(storage.manager, { token: apiToken.token, loopbackOnly }));

  // rate limiter: maximum of 1000 requests per 15 minutes per client
  serverApp.use(
    RateLimit({
      windowMs: 15 * 60 * 1000,
      limit: 1000,
    })
  );

  serverApp.use((req, res, next) => {
    if (req.method !== "GET" && req.method !== "HEAD") {
      res.sendStatus(405);
      return;
    }
    if (req.path.endsWith("/api/cliArgs")) {
      res.json(withoutSecrets(commandLine.getArgsWithMeta()));
      return;
    }
    next();
  });

  // serves "/" (index.html) and all other static files
  serverApp.use(async (req, res) => {
    const file = await resolveInsideRoot(req.path);
    if (!file || !rootDir) {
      res.sendStatus(404);
      return;
    }
    // "root": only the part below rootDir is checked for dot files, not the location of the app itself
    res.sendFile(file, { root: rootDir }, (error) => {
      if (error && !res.headersSent) {
        log.warn(`Failed to send ${file}:`, error);
        res.sendStatus(404);
      }
    });
  });

  // register routes first, then start listening
  const server = serverApp.listen(headlessServerPort, headlessServerHost, (error?: Error) => {
    if (error) return; // logged by the "error" handler below
    log.info("");
    log.info(`API server listening on ${headlessServerHost ?? "all interfaces"}:${headlessServerPort}`);
    log.info(`Open: http://${headlessServerHost ?? (os.hostname() || "localhost")}:${headlessServerPort}`);
    log.info("");
    if (apiToken.token) {
      log.info("Access token required (the browser asks once, or append ?token=... to the URL)");
    } else if (!loopbackOnly) {
      log.warn("No access token set: everyone who can reach this server can read and change the settings.");
      log.warn("Set one with --headless-server-token or MAS_API_TOKEN, or use --headless-server-host 127.0.0.1");
    }
    log.info("");
  });

  server.on("error", (error: NodeJS.ErrnoException) => {
    if (error.code === "EADDRINUSE") {
      log.error(`Port ${headlessServerPort} is already in use`);
    } else {
      log.error("Headless server error:", error);
    }
    // without a window the process would keep running as a zombie
    app.exit(1);
  });

  app.on("will-quit", () => {
    server.close();
  });
};

if (headless) {
  app.setPath("userData", join(app.getPath("userData"), "headless"));
  // headless mode has no window and no ShutdownManager -> quit on signals
  for (const signal of ["SIGINT", "SIGTERM"] as const) {
    process.on(signal, () => {
      log.info(`Received ${signal}, quitting...`);
      app.quit();
    });
  }
}

// file based persistence for settings and state (IPC for Electron, HTTP for browser clients)
const storage = setupStorage("mas");
log.info(`Config directory: ${storage.configDir}`);

// Only one instance per profile: a second instance quits and focuses the first one
const gotSingleInstanceLock = app.requestSingleInstanceLock();

if (!gotSingleInstanceLock) {
  log.warn("Another instance is already running, quitting this one.");
  app.quit();
} else {
  app.on("second-instance", () => {
    if (!mainWindow) {
      log.info("Second instance started (no window to focus).");
      return;
    }
    if (mainWindow.isMinimized()) mainWindow.restore();
    if (!mainWindow.isVisible()) mainWindow.show();
    mainWindow.focus();
  });
}

// Start the headless server only in the primary instance
if (headless && gotSingleInstanceLock) {
  log.info("");
  log.info("run in headless mode!");
  startServer().catch((error) => log.error("Failed to start headless server:", error));
}

const createWindow = async (): Promise<void> => {
  if (installUpdates || installPrerelease) {
    log.info("update debian packages from github");
    if (installPrerelease) log.info("  -> use prerelease channel");
    await updateDebianPackages(installPrerelease);
    app.exit();
    return; // do not continue creating a window
  }

  if (headless) {
    log.info("headless mode: no window is created, use the browser");
    return;
  }

  // if (isDebug) {
  //   await installExtensions()
  // }

  // Fallback: if the shutdown dialog hangs, closing 3 times within 2 seconds forces the close
  let closeRequests: number[] = [];

  mainWindow = createAppWindow({
    stateName: "main",
    icon: appIcon,
    onClose: (e) => {
      const now = Date.now();
      closeRequests = closeRequests.filter((t) => now - t < 2000);
      closeRequests.push(now);
      if (closeRequests.length >= 3) {
        log.warn("Close requested 3 times within 2 seconds, force close");
        closeRequests = [];
        shutdownManager?.quitGui(); // cancels the timer, destroys the window, quits the app
        return;
      }
      e.preventDefault();
      shutdownManager?.emitCloseAppRequest();
    },
    onClosed: () => {
      mainWindow = null;
    },
  });

  dialogManager = new DialogManager(mainWindow);
  autoUpdateManager = new AutoUpdateManager(mainWindow);
  shutdownManager = new ShutdownManager(mainWindow, commandLine);

  const menuBuilder = new MenuBuilder(mainWindow);
  menuBuilder.buildMenu();

  // Open urls in the user's browser
  const { frame } = getStartupWindowPrefs();
  mainWindow.webContents.setWindowOpenHandler((data) => {
    if (data.url === "about:blank") {
      return {
        action: "allow",
        overrideBrowserWindowOptions: {
          frame: frame,
          fullscreenable: true,
          // backgroundColor: "black",
          webPreferences: {
            preload: join(__dirname, "../preload/index.js"),
          },
        },
      };
    }
    shell.openExternal(data.url);
    return { action: "deny" };
  });

  // HMR for renderer base on electron-vite cli.
  // Load the remote URL for development or the local html file for production.
  if (is.dev && process.env.ELECTRON_RENDERER_URL) {
    mainWindow.loadURL(process.env.ELECTRON_RENDERER_URL);
  } else {
    mainWindow.loadFile(join(__dirname, "../renderer/index.html"));
  }
};

/**
 * Event listeners
 */

app.on("window-all-closed", () => {
  // Respect the OSX convention of having the application in memory even
  // after all windows have been closed
  if (process.platform !== "darwin") {
    autoUpdateManager?.quit();
    dialogManager?.quit();
    app.quit();
  }
});

// start app

if (gotSingleInstanceLock) {
  app
    .whenReady()
    .then(() => {
      // Set app user model id for windows
      electronApp.setAppUserModelId("fkie.cms");

      // Default open or close DevTools by F12 in development
      // and ignore CommandOrControl + R in production.
      // see https://github.com/alex8088/electron-toolkit/tree/master/packages/utils
      app.on("browser-window-created", (_, window) => {
        optimizer.watchWindowShortcuts(window);
      });

      // register IPC callbacks
      storage.registerIpc();
      registerHandlers();
      registerWindowControls();
      // createWindow() is async, so errors must not be lost
      createWindow().catch((error) => log.error("Failed to create window:", error));

      app.on("activate", () => {
        // On macOS it's common to re-create a window in the app when the
        // dock icon is clicked and there are no other windows open.
        if (mainWindow === null) createWindow().catch((error) => log.error("Failed to create window:", error));
      });
    })
    .catch((error) => log.error("App startup failed:", error));
}
