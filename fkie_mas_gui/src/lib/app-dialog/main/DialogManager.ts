import fs from "node:fs/promises";
import os from "node:os";
import path from "node:path";
import { BrowserWindow, dialog, ipcMain } from "electron";
import log from "electron-log";
import {
  DialogManagerEvents,
  TDialogManager,
  TDirectoryEntry,
  TDirectoryListing,
  TTextFileResult,
  TYamlFileResult,
} from "../shared";
import { LastDirectory } from "./LastDirectory";

/** Extensions the renderer may read. The allowlist is enforced here, not in the renderer. */
const READABLE_EXTENSIONS = new Set([".ron"]);
const MAX_TEXT_FILE_BYTES = 256 * 1024;
const MAX_DIRECTORY_ENTRIES = 200;
const YAML_EXTENSIONS = [".yaml", ".yml"];
const MAX_YAML_BYTES = 256 * 1024;

/** Expands a leading "~" and returns an absolute path. */
function resolveUserPath(input: string): string {
  let expanded = input;
  if (input === "~") expanded = os.homedir();
  else if (input.startsWith("~/")) expanded = path.join(os.homedir(), input.slice(2));
  return path.resolve(expanded);
}

/**
 * Class DialogManager: Open files requests
 */
export default class DialogManager implements TDialogManager {
  mainWindow: BrowserWindow | null = null;
  /** Folder of the last chosen YAML file, only kept in memory. It is the base for relative image paths. */
  private importDir: string | null = null;
  private readonly lastDir = new LastDirectory();

  constructor(mainWindow: BrowserWindow) {
    this.mainWindow = mainWindow;
    log.transports.file.level = "info";
    this.registerHandlers();
  }

  public registerHandlers(): void {
    // removeHandler avoids "second handler" errors if the window is re-created
    for (const channel of Object.values(DialogManagerEvents)) ipcMain.removeHandler(channel);

    ipcMain.handle(DialogManagerEvents.openFile, (_event: Electron.IpcMainInvokeEvent, defaultPath: string) => {
      return this.openFile(defaultPath);
    });
    ipcMain.handle(DialogManagerEvents.openDirectory, (_event: Electron.IpcMainInvokeEvent, defaultPath: string) => {
      return this.openDirectory(defaultPath);
    });
    ipcMain.handle(DialogManagerEvents.readTextFile, (_event: Electron.IpcMainInvokeEvent, filePath: string) => {
      return this.readTextFile(filePath);
    });
    ipcMain.handle(
      DialogManagerEvents.listDirectory,
      (_event: Electron.IpcMainInvokeEvent, dirPath: string, extension: string) => {
        return this.listDirectory(dirPath, extension);
      }
    );
    ipcMain.handle(DialogManagerEvents.openYamlFile, () => {
      return this.openYamlFile();
    });
  }

  public openFile: (defaultPath: string) => Promise<string | null> = async (defaultPath) => {
    const { canceled, filePaths } = await dialog.showOpenDialog({
      defaultPath,
      properties: ["openFile"],
    });
    if (!canceled) {
      return filePaths[0];
    }
    return null;
  };

  public openDirectory: (defaultPath: string) => Promise<string | null> = async (defaultPath) => {
    const { canceled, filePaths } = await dialog.showOpenDialog({
      defaultPath,
      properties: ["openDirectory"],
    });
    if (!canceled) {
      return filePaths[0];
    }
    return null;
  };

  public readTextFile: (filePath: string) => Promise<TTextFileResult> = async (filePath) => {
    const fail = (message: string): TTextFileResult => ({ result: false, content: "", message });
    if (typeof filePath !== "string" || filePath.length === 0) return fail("Invalid path");

    const resolved = resolveUserPath(filePath);
    if (!READABLE_EXTENSIONS.has(path.extname(resolved).toLowerCase())) return fail("File type not allowed");

    try {
      const stat = await fs.stat(resolved);
      if (!stat.isFile()) return fail("Not a regular file");
      if (stat.size > MAX_TEXT_FILE_BYTES) return fail(`File too large (max ${MAX_TEXT_FILE_BYTES} bytes)`);
      return { result: true, content: await fs.readFile(resolved, "utf-8"), message: "" };
    } catch (error) {
      log.warn(`[DialogManager] readTextFile failed for ${resolved}:`, error);
      return fail(error instanceof Error ? error.message : String(error));
    }
  };

  public listDirectory: (dirPath: string, extension: string) => Promise<TDirectoryListing> = async (
    dirPath,
    extension
  ) => {
    const fail = (message: string): TDirectoryListing => ({ result: false, entries: [], message });
    if (typeof dirPath !== "string" || typeof extension !== "string" || dirPath.length === 0) {
      return fail("Invalid arguments");
    }
    const ext = extension.toLowerCase();
    if (!READABLE_EXTENSIONS.has(ext)) return fail("File type not allowed");

    const resolved = resolveUserPath(dirPath);
    try {
      const dirents = await fs.readdir(resolved, { withFileTypes: true });
      const entries: TDirectoryEntry[] = [];
      for (const dirent of dirents) {
        if (entries.length >= MAX_DIRECTORY_ENTRIES) break;
        if (path.extname(dirent.name).toLowerCase() !== ext) continue;
        const fullPath = path.join(resolved, dirent.name);
        // follow symlinks, but accept regular files only
        const isFile =
          dirent.isFile() || (dirent.isSymbolicLink() && (await fs.stat(fullPath).catch(() => null))?.isFile());
        if (isFile) entries.push({ name: dirent.name, path: fullPath });
      }
      entries.sort((a, b) => a.name.localeCompare(b.name));
      return { result: true, entries, message: "" };
    } catch (error) {
      if ((error as NodeJS.ErrnoException).code === "ENOENT") {
        return { result: true, entries: [], message: `Folder does not exist: ${resolved}` };
      }
      log.warn(`[DialogManager] listDirectory failed for ${resolved}:`, error);
      return fail(error instanceof Error ? error.message : String(error));
    }
  };

  public openYamlFile: () => Promise<TYamlFileResult> = async () => {
    const fail = (message: string): TYamlFileResult => ({ result: false, canceled: false, content: "", message });
    // a failed or canceled import must not leave an old folder behind
    this.importDir = null;

    const options: Electron.OpenDialogOptions = {
      title: "Import overlay definition",
      defaultPath: await this.lastDir.get(),
      properties: ["openFile"],
      filters: [{ name: "YAML", extensions: ["yaml", "yml"] }],
    };
    const { canceled, filePaths } = this.mainWindow
      ? await dialog.showOpenDialog(this.mainWindow, options)
      : await dialog.showOpenDialog(options);
    if (canceled || !filePaths[0]) return { result: false, canceled: true, content: "", message: "" };

    const selected = filePaths[0];
    // remember the folder even if the file turns out to be invalid
    await this.lastDir.set(path.dirname(selected));
    try {
      if (!YAML_EXTENSIONS.includes(path.extname(selected).toLowerCase())) return fail("File type not allowed");

      const stat = await fs.stat(selected);
      if (!stat.isFile()) return fail("Not a regular file");
      if (stat.size > MAX_YAML_BYTES) return fail(`File too large (max ${MAX_YAML_BYTES} bytes)`);

      const content = await fs.readFile(selected, "utf-8");
      this.importDir = path.dirname(selected);
      return { result: true, canceled: false, content, message: "" };
    } catch (error) {
      log.warn(`[DialogManager] openYamlFile failed for ${selected}:`, error);
      return fail(error instanceof Error ? error.message : String(error));
    }
  };

  /** Returns the folder of the last chosen YAML file and forgets it (one import per selection). */
  public takeImportDir(): string | null {
    const dir = this.importDir;
    this.importDir = null;
    return dir;
  }

  quit(): void {
    // TODO
  }
}
