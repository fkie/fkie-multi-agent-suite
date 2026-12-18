import { promises as fs } from "node:fs";
import path from "node:path";
import { app } from "electron";
import log from "electron-log";

/** Remembers the last folder of a file dialog (in memory and in a small file in userData). */
export class LastDirectory {
  /** undefined = not loaded yet, null = nothing stored */
  private value: string | null | undefined;

  constructor(private readonly name: string = "main") {}

  private get file(): string {
    return path.join(app.getPath("userData"), `last-dir-${this.name}.json`);
  }

  /** Returns the stored folder, or undefined if there is none or it does not exist anymore. */
  async get(): Promise<string | undefined> {
    if (this.value === undefined) {
      try {
        const parsed: unknown = JSON.parse(await fs.readFile(this.file, "utf8"));
        this.value = typeof parsed === "string" && path.isAbsolute(parsed) ? parsed : null;
      } catch {
        this.value = null;
      }
    }
    if (!this.value) return undefined;

    const isDirectory = await fs.stat(this.value).then(
      (stat) => stat.isDirectory(),
      () => false
    );
    return isDirectory ? this.value : undefined;
  }

  /** Stores the folder of a selected file. Errors are only logged, a dialog must never fail because of this. */
  async set(dir: string): Promise<void> {
    if (!path.isAbsolute(dir)) return;
    this.value = dir;
    try {
      await fs.writeFile(this.file, JSON.stringify(dir), "utf8");
    } catch (error) {
      log.warn(`[LastDirectory] Failed to store ${this.name}:`, error);
    }
  }
}
