import { BrowserWindow, ipcMain } from "electron";
import log from "electron-log";
import { autoUpdater } from "electron-updater";
import {
  AuCheckingForUpdateCallback,
  AuDownloadProgressCallback,
  AutoUpdateManagerEvents,
  AutoUpdateUnsubscribe,
  AuUpdateAvailableCallback,
  AuUpdateDownloadedCallback,
  AuUpdateErrorCallback,
  TAutoUpdateManager,
} from "@/types";

/** Placeholder: the real subscriptions are implemented in the preload script */
const noopUnsubscribe: AutoUpdateUnsubscribe = () => {
  // nothing to unsubscribe in the main process
};

/**
 * Class AutoUpdateManager: Handles autoUpdate of the app
 */
export default class AutoUpdateManager implements TAutoUpdateManager {
  isChecking: boolean = false;
  mainWindow: BrowserWindow | null = null;

  constructor(mainWindow: BrowserWindow) {
    this.mainWindow = mainWindow;
    log.transports.file.level = "info";
    autoUpdater.logger = log;
    autoUpdater.setFeedURL({
      provider: "github",
      repo: "fkie-multi-agent-suite",
      owner: "fkie",
      private: true,
      token: process.env.GH_TOKEN,
    });
    autoUpdater.allowPrerelease = false;
    autoUpdater.allowDowngrade = true;
    this.registerHandlers();
  }

  setChannel: (channelType: "prerelease" | "release") => void = (channelType) => {
    autoUpdater.allowPrerelease = channelType === "prerelease";
  };

  isAppImage: () => Promise<boolean> = () => {
    return Promise.resolve(process.env.APPIMAGE !== undefined);
  };

  onCheckingForUpdate: (callback: AuCheckingForUpdateCallback) => AutoUpdateUnsubscribe = () => {
    // implemented in preload script
    return noopUnsubscribe;
  };
  onUpdateAvailable: (callback: AuUpdateAvailableCallback) => AutoUpdateUnsubscribe = () => {
    // implemented in preload script
    return noopUnsubscribe;
  };
  onUpdateNotAvailable: (callback: AuUpdateAvailableCallback) => AutoUpdateUnsubscribe = () => {
    // implemented in preload script
    return noopUnsubscribe;
  };
  onDownloadProgress: (callback: AuDownloadProgressCallback) => AutoUpdateUnsubscribe = () => {
    // implemented in preload script
    return noopUnsubscribe;
  };
  onUpdateDownloaded: (callback: AuUpdateDownloadedCallback) => AutoUpdateUnsubscribe = () => {
    // implemented in preload script
    return noopUnsubscribe;
  };
  onUpdateError: (callback: AuUpdateErrorCallback) => AutoUpdateUnsubscribe = () => {
    // implemented in preload script
    return noopUnsubscribe;
  };

  checkForUpdate = async (): Promise<void> => {
    if (this.isChecking) return;
    if (process.env.APPIMAGE === undefined) {
      this.mainWindow?.webContents.send(
        AutoUpdateManagerEvents.onUpdateError,
        "APPIMAGE env is not defined, current application is not an AppImage"
      );
      return;
    }
    autoUpdater.checkForUpdates().catch(() => {
      this.isChecking = false;
    });
  };

  quitAndInstall = (): void => {
    autoUpdater.quitAndInstall();
  };

  public registerHandlers(): void {
    ipcMain.handle(AutoUpdateManagerEvents.checkForUpdate, () => {
      this.checkForUpdate();
    });
    ipcMain.handle(AutoUpdateManagerEvents.quitAndInstall, () => {
      this.quitAndInstall();
    });
    ipcMain.handle(
      AutoUpdateManagerEvents.setChannel,
      (_event: Electron.IpcMainInvokeEvent, channel: "prerelease" | "release") => {
        this.setChannel(channel);
      }
    );
    ipcMain.handle(AutoUpdateManagerEvents.isAppImage, (_event: Electron.IpcMainInvokeEvent) => {
      return this.isAppImage();
    });
    autoUpdater.on("checking-for-update", () => {
      this.isChecking = true;
      this.mainWindow?.webContents.send(AutoUpdateManagerEvents.onCheckingForUpdate, this.isChecking);
    });
    autoUpdater.on("update-available", (info) => {
      this.isChecking = false;
      this.mainWindow?.webContents.send(AutoUpdateManagerEvents.onCheckingForUpdate, this.isChecking);
      this.mainWindow?.webContents.send(AutoUpdateManagerEvents.onUpdateAvailable, info);
    });
    autoUpdater.on("update-not-available", (info) => {
      this.isChecking = false;
      this.mainWindow?.webContents.send(AutoUpdateManagerEvents.onCheckingForUpdate, this.isChecking);
      this.mainWindow?.webContents.send(AutoUpdateManagerEvents.onUpdateNotAvailable, info);
    });
    autoUpdater.on("error", (err) => {
      this.isChecking = false;
      this.mainWindow?.webContents.send(AutoUpdateManagerEvents.onCheckingForUpdate, this.isChecking);
      this.mainWindow?.webContents.send(AutoUpdateManagerEvents.onUpdateError, err.message);
    });
    autoUpdater.on("download-progress", (progressObj) => {
      this.mainWindow?.webContents.send(AutoUpdateManagerEvents.onDownloadProgress, progressObj);
    });
    autoUpdater.on("update-downloaded", (path) => {
      this.mainWindow?.webContents.send(AutoUpdateManagerEvents.onUpdateDownloaded, path);
    });
  }

  quit = (): void => {
    // TODO
  };
}
