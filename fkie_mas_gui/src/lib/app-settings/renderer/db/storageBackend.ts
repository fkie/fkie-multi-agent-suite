import type { StorageNames } from "../../shared";
import { STORE_NAMES, StorageChangeEvent, StoreName, StoreRecord, TStorageApi } from "../../shared/types";

declare global {
  interface Window {
    storageApi?: TStorageApi;
  }
}

/** Identifies this renderer/tab, so own changes are not reloaded. */
export const TAB_ID = `${Date.now()}-${Math.random().toString(36).slice(2)}`;

export type StoreChangeListener = (event: StorageChangeEvent) => void;

export interface IStorageBackend {
  readonly kind: "ipc" | "http";
  getAll(store: StoreName): Promise<StoreRecord[]>;
  putMany(store: StoreName, records: StoreRecord[]): Promise<void>;
  deleteMany(store: StoreName, keys: string[]): Promise<void>;
  deleteByNamespace(namespace: string): Promise<void>;
  clear(store: StoreName): Promise<void>;
  /** The listener is called for changes of OTHER clients only. */
  subscribe(listener: StoreChangeListener): () => void;
}

/* ======================== Electron (IPC) =========================== */

class IpcBackend implements IStorageBackend {
  readonly kind = "ipc";

  constructor(private readonly api: TStorageApi) {}

  getAll(store: StoreName): Promise<StoreRecord[]> {
    return this.api.getAll(store);
  }
  putMany(store: StoreName, records: StoreRecord[]): Promise<void> {
    return this.api.putMany(store, records, TAB_ID);
  }
  deleteMany(store: StoreName, keys: string[]): Promise<void> {
    return this.api.deleteMany(store, keys, TAB_ID);
  }
  deleteByNamespace(namespace: string): Promise<void> {
    return this.api.deleteByNamespace(namespace, TAB_ID);
  }
  clear(store: StoreName): Promise<void> {
    return this.api.clear(store, TAB_ID);
  }
  subscribe(listener: StoreChangeListener): () => void {
    return this.api.onChanged((event) => {
      if (event.originId !== TAB_ID) listener(event);
    });
  }
}

/* ======================== Browser (HTTP + SSE) =========================== */

const API = "/api/storage";
const RECONNECT_MS = 3000;

class AuthRequiredError extends Error {}

function storeToken(key: string, token: string): void {
  try {
    window.localStorage.setItem(key, token);
  } catch {
    // storage not available: the token is kept in memory only
  }
}

/** Token from "?token=..." (removed from the address bar) or from a previous visit. */
function initialToken(key: string): string | null {
  const url = new URL(window.location.href);
  const fromUrl = url.searchParams.get("token");
  if (fromUrl) {
    storeToken(key, fromUrl);
    url.searchParams.delete("token");
    window.history.replaceState(null, "", url.toString());
    return fromUrl;
  }
  try {
    return window.localStorage.getItem(key);
  } catch {
    return null;
  }
}

class HttpBackend implements IStorageBackend {
  readonly kind = "http";
  private token: string | null;
  private auth: Promise<void> | null = null;
  private queue: Promise<unknown> = Promise.resolve();
  private readonly listeners = new Set<StoreChangeListener>();
  private source: EventSource | null = null;
  private connecting = false;
  private needsResync = false;
  private reconnectTimer: ReturnType<typeof setTimeout> | undefined;

  constructor(private readonly tokenKey: string) {
    this.token = initialToken(tokenKey);
  }

  /* ---------- requests ---------- */

  private async fetchJson(
    route: string,
    init?: { method?: string; body?: unknown },
    allowPrompt = true
  ): Promise<unknown> {
    const headers: Record<string, string> = {};
    if (this.token) headers.Authorization = `Bearer ${this.token}`;
    if (init?.body !== undefined) headers["Content-Type"] = "application/json";

    const response = await fetch(`${API}${route}`, {
      method: init?.method ?? "GET",
      headers,
      body: init?.body !== undefined ? JSON.stringify(init.body) : undefined,
    });

    if (response.status === 401 && allowPrompt) {
      const entered = window.prompt("Access token of the MAS server:")?.trim();
      if (!entered) throw new AuthRequiredError("Access token required");
      this.token = entered;
      storeToken(this.tokenKey, entered);
      return this.fetchJson(route, init, false);
    }
    if (response.status === 401) throw new AuthRequiredError("Access token rejected");
    if (!response.ok) {
      throw new Error(`Storage request failed: ${response.status} ${await response.text().catch(() => "")}`);
    }
    return response.status === 204 ? undefined : response.json();
  }

  /** Authenticate once (prompts for a token if required); later requests can rely on it. */
  private ready(): Promise<void> {
    if (!this.auth) {
      this.auth = this.fetchJson("/ping").then(
        () => undefined,
        (error) => {
          this.auth = null; // allow a retry
          throw error;
        }
      );
    }
    return this.auth;
  }

  /** Writes are sent one after another, so the server sees them in the order of the calls. */
  private enqueue<T>(task: () => Promise<T>): Promise<T> {
    const run = this.queue.then(task);
    this.queue = run.catch(() => undefined);
    return run;
  }

  private async post(route: string, body: Record<string, unknown>): Promise<void> {
    await this.ready();
    await this.enqueue(() => this.fetchJson(route, { method: "POST", body: { ...body, originId: TAB_ID } }));
  }

  async getAll(store: StoreName): Promise<StoreRecord[]> {
    await this.ready();
    return (await this.fetchJson(`/${store}`)) as StoreRecord[];
  }
  putMany(store: StoreName, records: StoreRecord[]): Promise<void> {
    return this.post(`/${store}/put`, { records });
  }
  deleteMany(store: StoreName, keys: string[]): Promise<void> {
    return this.post(`/${store}/delete`, { keys });
  }
  deleteByNamespace(namespace: string): Promise<void> {
    return this.post("/state/delete-namespace", { namespace });
  }
  clear(store: StoreName): Promise<void> {
    return this.post(`/${store}/clear`, {});
  }

  /* ---------- change events (SSE) ---------- */

  subscribe(listener: StoreChangeListener): () => void {
    this.listeners.add(listener);
    this.connect();
    return () => {
      this.listeners.delete(listener);
      if (this.listeners.size === 0) this.disconnect();
    };
  }

  private dispatch(event: StorageChangeEvent): void {
    for (const listener of [...this.listeners]) listener(event);
  }

  private connect(): void {
    if (this.connecting || this.source) return;
    this.connecting = true;

    this.ready()
      .then(() => {
        this.connecting = false;
        if (this.listeners.size === 0) return;

        const query = this.token ? `?token=${encodeURIComponent(this.token)}` : "";
        const source = new EventSource(`${API}/events${query}`);
        this.source = source;

        source.onopen = () => {
          // events may have been missed while disconnected -> reload everything
          if (this.needsResync) {
            this.needsResync = false;
            for (const store of STORE_NAMES) this.dispatch({ store, originId: "" });
          }
        };
        source.addEventListener("changed", (message) => {
          try {
            const event = JSON.parse((message as MessageEvent<string>).data) as StorageChangeEvent;
            if (STORE_NAMES.includes(event.store) && event.originId !== TAB_ID) this.dispatch(event);
          } catch (error) {
            console.warn("[Storage] Invalid change event:", error);
          }
        });
        source.onerror = () => {
          source.close();
          if (this.source === source) this.source = null;
          this.needsResync = true;
          this.scheduleReconnect();
        };
      })
      .catch((error) => {
        this.connecting = false;
        this.needsResync = true;
        // without a valid token a reconnect would only prompt again and again
        if (!(error instanceof AuthRequiredError)) this.scheduleReconnect();
      });
  }

  private scheduleReconnect(): void {
    if (this.reconnectTimer !== undefined || this.listeners.size === 0) return;
    this.reconnectTimer = setTimeout(() => {
      this.reconnectTimer = undefined;
      if (this.listeners.size > 0) this.connect();
    }, RECONNECT_MS);
  }

  private disconnect(): void {
    this.source?.close();
    this.source = null;
    if (this.reconnectTimer !== undefined) clearTimeout(this.reconnectTimer);
    this.reconnectTimer = undefined;
  }
}

export function createStorageBackend(names: StorageNames): IStorageBackend {
  return window.storageApi ? new IpcBackend(window.storageApi) : new HttpBackend(names.tokenStorageKey);
}
