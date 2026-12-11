import { BrowserWindow, ipcMain } from "electron";
import { createAppWindow, TAppWindowOptions } from "./appWindow";

export type TChildEntry = { window: BrowserWindow };

export type TChildWindowEvents = {
  /** IPC channel: does a window with the given id exist? */
  has: string;
  /** IPC channel: destroy the window with the given id */
  close: string;
  /** Channel used to ask the renderer of the window to close itself */
  onClose: string;
};

export type TChildWindowOptions = Omit<TAppWindowOptions, "onClose" | "onClosed">;

/**
 * Base class for managers of child windows (editor, terminal, publisher, ...).
 * Handles the registry, focusing of existing windows and the close handshake with the renderer.
 */
export default abstract class ChildWindowManager<TEntry extends TChildEntry = TChildEntry> {
  public instances = new Map<string, TEntry>();

  protected abstract readonly events: TChildWindowEvents;

  /** Register the IPC handlers "has" and "close". Call from registerHandlers(). */
  protected registerCommonHandlers(): void {
    ipcMain.handle(this.events.has, (_event: Electron.IpcMainInvokeEvent, id: string) => this.has(id));
    ipcMain.handle(this.events.close, (_event: Electron.IpcMainInvokeEvent, id: string) => this.close(id));
  }

  public has: (id: string) => Promise<boolean> = async (id) => {
    return this.instances.has(id);
  };

  public close: (id: string) => Promise<boolean> = async (id) => {
    const entry = this.instances.get(id);
    if (!entry) return false;
    // remove first, so the "closed" handler does not touch a newer window with the same id
    this.instances.delete(id);
    if (!entry.window.isDestroyed()) entry.window.destroy();
    return true;
  };

  /**
   * Restore and focus an existing window.
   * Returns the entry, or undefined if there is no (usable) window for this id.
   */
  protected focusExisting(id: string): TEntry | undefined {
    const entry = this.instances.get(id);
    if (!entry) return undefined;
    if (entry.window.isDestroyed()) {
      this.instances.delete(id);
      return undefined;
    }
    entry.window.restore();
    entry.window.focus();
    return entry;
  }

  /**
   * Create a window, register it under the given id and wire the close handshake:
   * on "close" the renderer is asked to close (it answers with close(id)).
   */
  protected createChildWindow(id: string, options: TChildWindowOptions, extra?: Omit<TEntry, "window">): BrowserWindow {
    const window = createAppWindow({
      ...options,
      onClose: (event) => {
        if (this.instances.get(id)?.window !== window) return; // not registered -> allow close
        event.preventDefault();
        if (!window.webContents.isDestroyed()) {
          window.webContents.send(this.events.onClose, id);
        }
      },
      onClosed: () => {
        // only remove our own entry, not a newer window with the same id
        if (this.instances.get(id)?.window === window) this.instances.delete(id);
      },
    });
    this.instances.set(id, { window, ...extra } as TEntry);
    return window;
  }
}
