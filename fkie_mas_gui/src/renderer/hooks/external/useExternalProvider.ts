import { useLoggingActions } from "@app-logger/renderer";
import { useSettingsContext } from "@app-settings/renderer";
import { useEffect, useState } from "react";
import Provider from "@/renderer/providers/Provider";
import { useAlwaysCurrentRef } from "../useAlwaysCurrentRef";
import { useRosContext } from "../useRosContext";

type TLogCtxRef = ReturnType<typeof useAlwaysCurrentRef<ReturnType<typeof useLoggingActions>>>;
type TSettingsCtxRef = ReturnType<typeof useAlwaysCurrentRef<ReturnType<typeof useSettingsContext>>>;

export interface IProviderFactoryArgs {
  logCtxRef: TLogCtxRef;
  settingsCtxRef: TSettingsCtxRef;
  host: string;
  port: number;
}

export interface IExternalProviderOptions<P extends Provider, K extends string, X> {
  // url parameters that must be present (in addition to id, host, port)
  required?: readonly K[];
  // parses optional url parameters once; NOTE: declare it before `title` so TypeScript can infer X
  parseExtra?: (params: URLSearchParams, onError: (msg: string) => void) => X;
  title?: (values: Record<K, string>, extra: X) => string;
  createProvider: (args: IProviderFactoryArgs) => P;
  // runs once before the url is parsed
  beforeInit?: () => void;
}

export interface IExternalProviderReady<P extends Provider, K extends string, X> {
  provider: P;
  id: string;
  values: Record<K, string>;
  extra: X;
}

// Parse a JSON url parameter safely, invalid JSON falls back to the default and is reported
export function parseJsonParam<T>(value: string | null, fallback: T, name: string, onError: (msg: string) => void): T {
  if (!value) return fallback;
  try {
    return JSON.parse(value) as T;
  } catch (error) {
    onError(`invalid url parameter '${name}': ${error}`);
    return fallback;
  }
}

export function useExternalProvider<P extends Provider, K extends string = string, X = undefined>(
  options: IExternalProviderOptions<P, K, X>
): { ready: IExternalProviderReady<P, K, X> | null; connectingHost: string } {
  const logCtxRef = useAlwaysCurrentRef(useLoggingActions());
  const settingsCtxRef = useAlwaysCurrentRef(useSettingsContext());
  const rosCtxRef = useAlwaysCurrentRef(useRosContext());
  const optionsRef = useAlwaysCurrentRef(options);
  const [ready, setReady] = useState<IExternalProviderReady<P, K, X> | null>(null);
  const [connectingHost, setConnectingHost] = useState<string>("");

  // biome-ignore lint/correctness/useExhaustiveDependencies: runs once on mount, all values are read via always-current refs

  useEffect(() => {
    let cancelled = false;
    let prov: P | null = null;
    const logError = (msg: string): void => logCtxRef.current.error(msg, "");

    const run = async (): Promise<void> => {
      const opts = optionsRef.current;
      opts.beforeInit?.();

      console.log(`queryString: ${window.location.search}`);
      const params = new URLSearchParams(window.location.search);
      const id = params.get("id");
      const host = params.get("host");
      const portStr = params.get("port");

      if (!host || !portStr) {
        logError(`invalid address ${host}:${portStr}`);
        return;
      }
      const port = Number.parseInt(portStr, 10);
      if (Number.isNaN(port)) {
        logError(`invalid port ${portStr}`);
        return;
      }
      if (!id) {
        logError(`no id found ${id}`);
        return;
      }

      const values = {} as Record<K, string>;
      for (const key of opts.required ?? []) {
        const value = params.get(key);
        if (!value) {
          logError(`invalid ${key} ${value}`);
          return;
        }
        values[key] = value;
      }

      const extra = opts.parseExtra?.(params, logError) as X;
      const title = opts.title?.(values, extra);
      if (title) document.title = title;

      prov = opts.createProvider({ logCtxRef, settingsCtxRef, host, port });
      setConnectingHost(`${prov.connection.uri}`);

      const ok = await prov.init();
      // Cleanup already ran (e.g. StrictMode) and closed the provider, nothing left to do
      if (cancelled) return;
      if (!ok) {
        logError(`connection to ${host}:${port} failed`);
        return;
      }

      rosCtxRef.current.addProvider(prov);
      setConnectingHost("");
      setReady({ provider: prov, id, values, extra });
    };

    run().catch((error) => {
      if (!cancelled) logError(`connection failed: ${error}`);
    });

    return (): void => {
      cancelled = true;
      // Close the provider even if init() is still pending, otherwise its websocket stays open
      try {
        prov?.close();
      } catch (error) {
        console.error("Failed to close provider:", error);
      }
    };
  }, [logCtxRef, settingsCtxRef, rosCtxRef, optionsRef]);

  return { ready, connectingHost };
}
