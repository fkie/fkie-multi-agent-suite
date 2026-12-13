import fs from "node:fs";
import path from "node:path";
import { app } from "electron";
import log from "electron-log";
import type { WindowPrefs } from "../shared";
import type { WindowNames } from "./names";

/** Geometry of a window as stored in the prefs file. */
export type StoredWindow = {
  x: number;
  y: number;
  width: number;
  height: number;
  maximized: boolean;
};

type PrefsFile = {
  frame: boolean;
  windows: Record<string, StoredWindow>;
};

const SAVE_DELAY_MS = 500;
const MIN_WINDOW_WIDTH = 200;
const MIN_WINDOW_HEIGHT = 100;

const isNum = (value: unknown): value is number => typeof value === "number" && Number.isFinite(value);

function toStoredWindow(value: unknown): StoredWindow | null {
  if (!value || typeof value !== "object") return null;
  const v = value as Record<string, unknown>;
  if (!isNum(v.x) || !isNum(v.y) || !isNum(v.width) || !isNum(v.height)) return null;
  if (v.width < MIN_WINDOW_WIDTH || v.height < MIN_WINDOW_HEIGHT) return null;
  return { x: v.x, y: v.y, width: v.width, height: v.height, maximized: v.maximized === true };
}

/** In-memory copy of the window prefs with debounced, atomic writes. */
export class WindowPrefsStore {
  private cache: PrefsFile | null = null;
  private startup: WindowPrefs | null = null;
  private timer: NodeJS.Timeout | null = null;

  constructor(private readonly names: WindowNames) {}

  /** Resolved lazily: userData may be changed (e.g. headless mode) after the setup. */
  private file(): string {
    return path.join(app.getPath("userData"), this.names.prefsFile);
  }

  /**
   * Before the package existed the file was called "window-prefs.json".
   * It is copied (not moved), so an older version of the app still finds its file.
   */
  private adoptLegacyFile(): void {
    const file = this.file();
    if (fs.existsSync(file)) return;
    const legacy = path.join(path.dirname(file), this.names.legacyPrefsFile);
    try {
      const parsed = JSON.parse(fs.readFileSync(legacy, "utf-8"));
      const ours = parsed && typeof parsed.frame === "boolean" && parsed.windows && typeof parsed.windows === "object";
      if (!ours) return; // foreign file: leave it alone
      fs.copyFileSync(legacy, file);
      log.info(`Adopted ${legacy} as ${file}`);
    } catch {
      // no legacy file or not valid
    }
  }

  /** Load prefs once from disk (synchronously) and keep them in memory. */
  load(): PrefsFile {
    if (this.cache) return this.cache;
    const result: PrefsFile = { frame: false, windows: {} };
    this.adoptLegacyFile();
    try {
      const parsed = JSON.parse(fs.readFileSync(this.file(), "utf-8"));
      result.frame = parsed?.frame === true;
      if (parsed?.windows && typeof parsed.windows === "object") {
        for (const [name, value] of Object.entries(parsed.windows)) {
          const stored = toStoredWindow(value);
          if (stored) result.windows[name] = stored;
        }
      }
    } catch {
      // file missing or invalid -> use defaults
    }
    this.cache = result;
    return result;
  }

  /** Prefs as they were at app start. */
  startupPrefs(): WindowPrefs {
    if (!this.startup) this.startup = { frame: this.load().frame };
    return this.startup;
  }

  getWindow(name: string): StoredWindow | undefined {
    return this.load().windows[name];
  }

  setWindow(name: string, value: StoredWindow): void {
    this.load().windows[name] = value;
    this.scheduleSave();
  }

  /** @returns true if the preference changed */
  setFrame(frame: boolean): boolean {
    const prefs = this.load();
    if (prefs.frame === frame) return false;
    prefs.frame = frame;
    this.flush();
    return true;
  }

  /** Write prefs immediately (atomic: temp file + rename). */
  flush(): void {
    if (this.timer) {
      clearTimeout(this.timer);
      this.timer = null;
    }
    if (!this.cache) return;
    try {
      const file = this.file();
      const tmp = `${file}.tmp`;
      fs.mkdirSync(path.dirname(file), { recursive: true });
      fs.writeFileSync(tmp, JSON.stringify(this.cache, null, 2), "utf-8");
      fs.renameSync(tmp, file);
    } catch (error) {
      log.error("Failed to write window prefs:", error);
    }
  }

  /** Debounced write, used for frequent events like resize/move. */
  scheduleSave(): void {
    if (this.timer) clearTimeout(this.timer);
    this.timer = setTimeout(() => this.flush(), SAVE_DELAY_MS);
  }
}
