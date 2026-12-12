import { EventEmitter } from "node:events";
import fs from "node:fs";
import os from "node:os";
import path from "node:path";
import { app, BrowserWindow, ipcMain } from "electron";
import log from "electron-log";
import { StorageNames } from "../shared/names";
import { STORE, STORE_NAMES, StorageChangeEvent, StorageEvents, StoreName, StoreRecord } from "../shared/types";

const SAVE_DELAY_MS = 200;
const BACKUP_INTERVAL_MS = 60_000;
const META_PREFIX = "__meta:";
const MAX_KEY_LENGTH = 512;
const FILE_VERSION = 1;

/** Valid JSON, but not written by this app (e.g. a file of electron-settings). */
class StorageFormatError extends Error {}

/** Validation error caused by invalid input (mapped to HTTP 400). */
export class StorageError extends Error {}

function readCliValue(name: string): string | undefined {
  const args = process.argv.slice(1);
  for (let i = 0; i < args.length; i++) {
    if (args[i] === name) return args[i + 1];
    if (args[i].startsWith(`${name}=`)) return args[i].slice(name.length + 1);
  }
  return undefined;
}

/** Directory of the storage files: --config-dir, XYZ_CONFIG_DIR or userData. */
export function resolveConfigDir(names: StorageNames): string {
  let dir = readCliValue("--config-dir") || process.env[names.configDirEnv] || app.getPath("userData");
  if (dir === "~" || dir.startsWith("~/")) dir = path.join(os.homedir(), dir.slice(1));
  return path.resolve(dir);
}

function parseStore(value: unknown): StoreName {
  if (value === STORE.SETTINGS || value === STORE.STATE) return value;
  throw new StorageError(`Unknown store: ${String(value)}`);
}

function toRecord(store: StoreName, key: string, entry: unknown): StoreRecord | null {
  if (!key || key.length > MAX_KEY_LENGTH) return null;
  if (!entry || typeof entry !== "object" || Array.isArray(entry)) return null;
  const e = entry as Record<string, unknown>;
  if (e.value === undefined) return null;

  let namespace = typeof e.namespace === "string" ? e.namespace : undefined;
  // hand-written state files may omit the namespace: derive it from "namespace:key"
  if (namespace === undefined && store === STORE.STATE && !key.startsWith(META_PREFIX) && key.includes(":")) {
    namespace = key.slice(0, key.indexOf(":"));
  }
  return {
    key,
    value: e.value as StoreRecord["value"],
    namespace,
    version: typeof e.version === "number" || typeof e.version === "string" ? e.version : undefined,
    updatedAt: typeof e.updatedAt === "number" && Number.isFinite(e.updatedAt) ? e.updatedAt : Date.now(),
  };
}

function parseRecord(store: StoreName, input: unknown): StoreRecord {
  const record = input as Record<string, unknown> | null;
  if (!record || typeof record !== "object" || typeof record.key !== "string") {
    throw new StorageError("Invalid record");
  }
  const result = toRecord(store, record.key, record);
  if (!result) throw new StorageError(`Invalid record "${record.key}"`);
  return result;
}

function parseFile(store: StoreName, text: string): Map<string, StoreRecord> {
  const parsed = JSON.parse(text) as { records?: unknown } | null; // throws SyntaxError if not JSON
  const raw = parsed?.records;
  if (!raw || typeof raw !== "object" || Array.isArray(raw)) {
    throw new StorageFormatError('missing "records" object');
  }
  const map = new Map<string, StoreRecord>();
  for (const [key, entry] of Object.entries(raw)) {
    const record = toRecord(store, key, entry);
    if (record) map.set(key, record);
    else log.warn(`Ignoring invalid record "${key}" in ${store} file`);
  }
  return map;
}

export class StorageManager extends EventEmitter {
  private readonly stores = new Map<StoreName, Map<string, StoreRecord>>();
  private readonly timers = new Map<StoreName, NodeJS.Timeout>();
  private readonly lastBackup = new Map<StoreName, number>();

  constructor(
    readonly configDir: string,
    private readonly names: StorageNames
  ) {
    super();
  }

  /* ================ Public API (inputs are untrusted) ================ */

  getAll(store: unknown): StoreRecord[] {
    return [...this.records(parseStore(store)).values()];
  }

  putMany(store: unknown, records: unknown, originId: unknown): void {
    const s = parseStore(store);
    if (!Array.isArray(records)) throw new StorageError("records must be an array");
    const parsed = records.map((r) => parseRecord(s, r)); // validate everything before changing anything
    const map = this.records(s);
    for (const record of parsed) map.set(record.key, record);
    this.changed(s, originId);
  }

  deleteMany(store: unknown, keys: unknown, originId: unknown): void {
    const s = parseStore(store);
    if (!Array.isArray(keys) || !keys.every((k) => typeof k === "string")) {
      throw new StorageError("keys must be a string array");
    }
    const map = this.records(s);
    let removed = false;
    for (const key of keys as string[]) removed = map.delete(key) || removed;
    if (removed) this.changed(s, originId);
  }

  deleteByNamespace(store: unknown, namespace: unknown, originId: unknown): void {
    const s = parseStore(store);
    if (s !== STORE.STATE) throw new StorageError("Namespaces exist only in the state store");
    if (typeof namespace !== "string" || !namespace) throw new StorageError("Invalid namespace");
    const map = this.records(s);
    let removed = false;
    for (const [key, record] of map) {
      if (record.namespace === namespace) {
        map.delete(key);
        removed = true;
      }
    }
    if (removed) this.changed(s, originId);
  }

  /** Remove all records except internal "__meta:" records (migration flags). */
  clear(store: unknown, originId: unknown): void {
    const s = parseStore(store);
    const map = this.records(s);
    for (const key of [...map.keys()]) {
      if (!key.startsWith(META_PREFIX)) map.delete(key);
    }
    this.changed(s, originId);
  }

  /** Write pending changes of one store immediately. */
  flush(store: StoreName): void {
    const timer = this.timers.get(store);
    if (!timer) return;
    clearTimeout(timer);
    this.timers.delete(store);
    this.write(store);
  }

  flushAll(): void {
    for (const store of STORE_NAMES) this.flush(store);
  }

  /* ================ Internals ================ */

  private file(store: StoreName): string {
    return path.join(this.configDir, `${this.names.filePrefix}${store}.json`);
  }

  private records(store: StoreName): Map<string, StoreRecord> {
    let map = this.stores.get(store);
    if (!map) {
      map = this.load(store);
      this.stores.set(store, map);
    }
    return map;
  }

  private read(file: string): string | null {
    try {
      return fs.readFileSync(file, "utf-8");
    } catch (error) {
      if ((error as NodeJS.ErrnoException).code !== "ENOENT") log.error(`Failed to read ${file}:`, error);
      return null;
    }
  }

  /**
   * Early versions wrote "<store>.json". Adopt such a file only if it has our format;
   * foreign files with that name are left untouched.
   */
  private adoptPreviousFile(store: StoreName): void {
    const file = this.file(store);
    if (fs.existsSync(file)) return;
    const previous = path.join(this.configDir, `${store}.json`);
    const text = this.read(previous);
    if (text === null) return;
    try {
      parseFile(store, text);
      fs.renameSync(previous, file);
      log.info(`Renamed ${previous} to ${file}`);
    } catch {
      // not our format: leave it alone
    }
  }

  private load(store: StoreName): Map<string, StoreRecord> {
    this.adoptPreviousFile(store);
    const file = this.file(store);
    const text = this.read(file);
    if (text === null) return new Map();

    try {
      return parseFile(store, text);
    } catch (error) {
      const reason =
        error instanceof StorageFormatError
          ? `has an unknown format (${error.message}). It was not written by this application`
          : "is not valid JSON";
      log.warn(`Storage file ${file} ${reason}`);
    }

    // never overwrite the file: keep it for inspection
    const moved = `${file}.invalid-${Date.now()}`;
    try {
      fs.renameSync(file, moved);
      log.warn(`Moved the file to ${moved}, a backup or an empty configuration is used instead.`);
    } catch (error) {
      log.error(`Failed to move away ${file}:`, error);
    }

    const backup = this.read(`${file}.bak`);
    if (backup !== null) {
      try {
        const map = parseFile(store, backup);
        log.warn(`Restored ${store} from ${file}.bak`);
        this.scheduleSave(store); // write the restored data as main file
        return map;
      } catch (error) {
        log.warn(`Backup ${file}.bak is not usable (${(error as Error).message}), starting empty.`);
      }
    }
    return new Map();
  }

  private serialize(store: StoreName): string {
    const records = Object.create(null) as Record<string, unknown>;
    for (const [key, r] of this.records(store)) {
      records[key] = { value: r.value, namespace: r.namespace, version: r.version, updatedAt: r.updatedAt };
    }
    const meta = { type: store, version: FILE_VERSION, updatedAt: new Date().toISOString() };
    return JSON.stringify({ _meta: meta, records }, null, 2);
  }

  private backup(file: string, store: StoreName): void {
    const now = Date.now();
    if (now - (this.lastBackup.get(store) ?? 0) < BACKUP_INTERVAL_MS) return;
    try {
      fs.copyFileSync(file, `${file}.bak`);
      this.lastBackup.set(store, now);
    } catch (error) {
      if ((error as NodeJS.ErrnoException).code !== "ENOENT") log.warn(`Failed to create backup of ${file}:`, error);
    }
  }

  /** Atomic write: temp file + rename. On failure the data stays in memory and the next change retries. */
  private write(store: StoreName): void {
    const file = this.file(store);
    const tmp = `${file}.tmp`;
    try {
      fs.mkdirSync(this.configDir, { recursive: true });
      fs.writeFileSync(tmp, this.serialize(store), { encoding: "utf-8", mode: 0o600 });
      this.backup(file, store);
      fs.renameSync(tmp, file);
    } catch (error) {
      log.error(`Failed to write ${file}:`, error);
    }
  }

  private scheduleSave(store: StoreName): void {
    const existing = this.timers.get(store);
    if (existing) clearTimeout(existing);
    this.timers.set(
      store,
      setTimeout(() => {
        this.timers.delete(store);
        this.write(store);
      }, SAVE_DELAY_MS)
    );
  }

  private changed(store: StoreName, originId: unknown): void {
    this.scheduleSave(store);
    const event: StorageChangeEvent = {
      store,
      originId: typeof originId === "string" ? originId.slice(0, 100) : "",
    };
    this.emit("changed", event);
  }
}

/** Register the IPC handlers (Electron renderer) and forward changes to all windows. */
export function registerStorageHandlers(manager: StorageManager): void {
  ipcMain.handle(StorageEvents.getAll, (_e, store: unknown) => manager.getAll(store));
  ipcMain.handle(StorageEvents.putMany, (_e, store: unknown, records: unknown, originId: unknown) =>
    manager.putMany(store, records, originId)
  );
  ipcMain.handle(StorageEvents.deleteMany, (_e, store: unknown, keys: unknown, originId: unknown) =>
    manager.deleteMany(store, keys, originId)
  );
  ipcMain.handle(StorageEvents.deleteByNamespace, (_e, namespace: unknown, originId: unknown) =>
    manager.deleteByNamespace(STORE.STATE, namespace, originId)
  );
  ipcMain.handle(StorageEvents.clear, (_e, store: unknown, originId: unknown) => manager.clear(store, originId));

  manager.on("changed", (event: StorageChangeEvent) => {
    for (const win of BrowserWindow.getAllWindows()) {
      if (!win.isDestroyed() && !win.webContents.isDestroyed()) {
        win.webContents.send(StorageEvents.onChanged, event);
      }
    }
  });

  // make sure pending changes are written on quit
  app.on("will-quit", () => manager.flushAll());
}
