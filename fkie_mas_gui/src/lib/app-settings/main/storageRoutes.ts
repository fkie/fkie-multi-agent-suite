import { createHash, timingSafeEqual } from "node:crypto";
import log from "electron-log";
import express, { type NextFunction, type Request, type Response, Router } from "express";
import RateLimit from "express-rate-limit";
import { StorageNames } from "../shared/names";
import { StorageChangeEvent } from "../shared/types";
import { StorageError, StorageManager } from "./StorageManager";

const LOOPBACK_HOSTS = new Set(["localhost", "127.0.0.1", "::1", "[::1]"]);

export function isLoopbackHost(host: string | undefined): boolean {
  return !!host && LOOPBACK_HOSTS.has(host.toLowerCase());
}

export interface ApiTokenInfo {
  token: string | null;
  source: "cli" | "env" | "none";
}

const MIN_TOKEN_LENGTH = 8;

/**
 * The token is optional. Priority: command line argument, then MAS_API_TOKEN.
 * Without a token the storage API is open.
 */
export function resolveApiToken(names: StorageNames, cliToken?: string): ApiTokenInfo {
  const fromCli = cliToken?.trim();
  const fromEnv = process.env[names.apiTokenEnv]?.trim();
  const token = fromCli || fromEnv || null;
  if (token && token.length < MIN_TOKEN_LENGTH) {
    log.warn(`The API token is very short (< ${MIN_TOKEN_LENGTH} characters), use a longer one`);
  }
  if (!token) return { token: null, source: "none" };
  return { token, source: fromCli ? "cli" : "env" };
}

const sha256 = (value: string): Buffer => createHash("sha256").update(value).digest();

export interface StorageRouterOptions {
  token: string | null;
  loopbackOnly: boolean;
}

/**
 * @param token        Required access token, null = no token
 * @param loopbackOnly The server listens on loopback only: without a token, only loopback host
 *                     names are accepted (protects against DNS rebinding)
 */
export function createStorageRouter(manager: StorageManager, { token, loopbackOnly }: StorageRouterOptions): Router {
  const router = Router();
  const expected = token ? sha256(token) : null;
  const clients = new Set<Response>();

  manager.on("changed", (event: StorageChangeEvent) => {
    const message = `event: changed\ndata: ${JSON.stringify(event)}\n\n`;
    for (const res of clients) res.write(message);
  });

  // own limiter: saving settings must not exhaust the budget of the static files
  router.use(RateLimit({ windowMs: 60 * 1000, limit: 600 }));

  // access control
  router.use((req, res, next) => {
    // block cross-site requests (CSRF)
    const origin = req.headers.origin;
    if (origin) {
      try {
        if (new URL(origin).host !== req.headers.host) {
          res.sendStatus(403);
          return;
        }
      } catch {
        res.sendStatus(403);
        return;
      }
    }

    if (!expected) {
      if (loopbackOnly && !isLoopbackHost(req.hostname)) {
        res.sendStatus(403);
        return;
      }
    } else {
      const header = req.headers.authorization;
      let provided = header?.startsWith("Bearer ") ? header.slice(7) : "";
      // EventSource cannot send headers -> the token is accepted as query parameter for /events only
      if (!provided && req.path === "/events" && typeof req.query.token === "string") provided = req.query.token;
      if (!timingSafeEqual(sha256(provided), expected)) {
        res.sendStatus(401);
        return;
      }
    }
    next();
  });

  const run =
    (task: (req: Request) => unknown) =>
    (req: Request, res: Response): void => {
      try {
        const result = task(req);
        if (result === undefined) res.sendStatus(204);
        else res.json(result);
      } catch (error) {
        if (error instanceof StorageError) {
          res.status(400).json({ error: error.message });
          return;
        }
        log.error("Storage request failed:", error);
        res.sendStatus(500);
      }
    };

  const requireJson = (req: Request, res: Response, next: NextFunction): void => {
    if (req.is("application/json")) next();
    else res.sendStatus(415);
  };
  const jsonBody = express.json({ limit: "20mb" });
  const post = (route: string, task: (req: Request) => unknown): void => {
    router.post(route, requireJson, jsonBody, run(task));
  };

  router.get("/ping", (_req, res) => {
    res.sendStatus(204);
  });

  router.get("/events", (req, res) => {
    res.writeHead(200, {
      "Content-Type": "text/event-stream",
      "Cache-Control": "no-cache",
      Connection: "keep-alive",
      "X-Accel-Buffering": "no",
    });
    res.write(": connected\n\n");
    clients.add(res);
    const heartbeat = setInterval(() => res.write(": ping\n\n"), 25_000);
    req.on("close", () => {
      clearInterval(heartbeat);
      clients.delete(res);
    });
  });

  router.get(
    "/:store",
    run((req) => manager.getAll(req.params.store))
  );
  post("/:store/put", (req) => manager.putMany(req.params.store, req.body?.records, req.body?.originId));
  post("/:store/delete", (req) => manager.deleteMany(req.params.store, req.body?.keys, req.body?.originId));
  post("/:store/clear", (req) => manager.clear(req.params.store, req.body?.originId));
  post("/:store/delete-namespace", (req) =>
    manager.deleteByNamespace(req.params.store, req.body?.namespace, req.body?.originId)
  );

  // body parser errors (invalid JSON, payload too large)
  router.use((error: unknown, _req: Request, res: Response, _next: NextFunction): void => {
    const status = (error as { status?: number })?.status;
    if (typeof status === "number" && status >= 400 && status < 500) {
      res.sendStatus(status);
      return;
    }
    log.error("Storage router error:", error);
    res.sendStatus(500);
  });

  return router;
}
