import { app, BrowserWindow, ipcMain } from "electron";
import log from "electron-log";
import { ShutdownManagerEvents, TerminateCallback, TShutdownManager } from "@/types";
import { TerminalUnsubscribe } from "@/types/TerminalManager";
import CommandLine from "./CommandLine";

/**
 * Class ShutdownManager: Handles termination of the app
 */
const NOOP_UNSUBSCRIBE: TerminalUnsubscribe = () => {};

export default class ShutdownManager implements TShutdownManager {
  mainWindow: BrowserWindow | null = null;
  commandLine: CommandLine | null = null;
  closeTimeout: ReturnType<typeof setTimeout> | null = null;

  constructor(mainWindow: BrowserWindow, commandLine: CommandLine) {
    this.mainWindow = mainWindow;
    this.commandLine = commandLine;
    this.registerHandlers();
  }

  onCloseAppRequest: (callback: TerminateCallback) => TerminalUnsubscribe = () => {
    // implemented in preload script
    return NOOP_UNSUBSCRIBE;
  };

  public registerHandlers(): void {
    ipcMain.handle(ShutdownManagerEvents.cancelCloseTimeout, this.cancelCloseTimeout);
    ipcMain.handle(ShutdownManagerEvents.quitGui, this.quitGui);
  }

  public emitCloseAppRequest = (): void => {
    if (this.commandLine?.getArg("headless")) {
      this.quitGui();
      return;
    }
    // avoid orphaned timers on repeated close requests
    this.cancelCloseTimeout();
    this.closeTimeout = setTimeout(() => {
      this.quitGui();
    }, 6000);
    this.mainWindow?.webContents.send(ShutdownManagerEvents.onCloseAppRequest);
  };

  public cancelCloseTimeout = (): void => {
    if (this.closeTimeout) {
      clearTimeout(this.closeTimeout);
      this.closeTimeout = null;
    }
  };

  /**
   * Destroy main window and quit the electron app
   */
  public quitGui = (): void => {
    if (!this.commandLine?.getArg("headless")) log.info("Quitting GUI...");
    this.cancelCloseTimeout();
    if (this.mainWindow && !this.mainWindow.isDestroyed()) this.mainWindow.destroy();
    app.quit();
    log.info("bye!");
  };
}
