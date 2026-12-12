import { Stack } from "@mui/material";
import { useEffect, useState } from "react";
import { useSettingsContext } from "@/lib/app-settings/renderer";
import { useLoggingActions } from "@/renderer/context/LoggingContext";
import { useAlwaysCurrentRef } from "@/renderer/hooks/useAlwaysCurrentRef";
import { useRosContext } from "@/renderer/hooks/useRosContext";
import ServiceIntrospectionPanel from "@/renderer/pages/NodeManager/panels/ServiceIntrospectionPanel";
import Provider from "@/renderer/providers/Provider";
import { getFileName } from "../../models";
import ServiceProvider from "../../providers/ServiceProvider";

interface IAppInfo {
  id: string;
  provider: Provider;
  serviceName: string;
  serviceType: string;
}

export default function ServiceIntrospectionApp(): React.JSX.Element {
  const logCtx = useLoggingActions();
  const rosCtx = useRosContext();
  const settingsCtx = useSettingsContext();
  const logCtxRef = useAlwaysCurrentRef(logCtx);
  const settingsCtxRef = useAlwaysCurrentRef(settingsCtx);
  const [appInfo, setAppInfo] = useState<IAppInfo | null>(null);
  const appInfoRef = useAlwaysCurrentRef(appInfo);

  async function initProvider(): Promise<void> {
    const queryString = window.location.search;
    console.log(`queryString: ${queryString}`);
    const urlParams = new URLSearchParams(queryString);
    const id = urlParams.get("id");
    const host = urlParams.get("host");
    const port = urlParams.get("port");
    const serviceName = urlParams.get("serviceName");
    const serviceType = urlParams.get("serviceType");
    if (!host || !port) {
      logCtx.error(`invalid address ${host}:${port}`, "");
      return;
    }
    if (!serviceName) {
      logCtx.error(`invalid serviceName ${serviceName}`, "");
      return;
    }
    if (!serviceType) {
      logCtx.error(`invalid serviceType ${serviceType}`, "");
      return;
    }
    if (!id) {
      logCtx.error(`no id found ${id}`, "");
      return;
    }
    document.title = `Introspect service - ${getFileName(serviceName)}`;
    const prov = new ServiceProvider(logCtxRef, settingsCtxRef, host, "", Number.parseInt(port, 10), false);
    if (await prov.init()) {
      rosCtx.addProvider(prov);
      setAppInfo({
        id: id,
        provider: prov,
        serviceName: serviceName,
        serviceType: serviceType,
      });
    } else {
      logCtx.error(`connection to ${host}:${port} failed`, "");
    }
  }

  // biome-ignore lint/correctness/useExhaustiveDependencies: initProvider should only be called once on mount
  useEffect(() => {
    const unsubscribeClose = window.serviceManager?.onClose(async (id: string) => {
      try {
        const info = appInfoRef.current;
        if (info) await info.provider.stopServiceIntrospection(info.serviceName);
      } catch (error) {
        console.error("Failed to stop service introspection:", error);
      } finally {
        // always close the window, even if stopping the introspection failed
        window.serviceManager?.close(id);
      }
    });
    initProvider();
    return (): void => {
      // remove exactly this listener on unmount (also on the StrictMode remount in dev)
      unsubscribeClose?.();
    };
  }, []);

  return (
    <Stack sx={{ width: "100%", height: "100vh" }}>
      {appInfo && rosCtx.mapProviderRosNodes.size > 0 && (
        <ServiceIntrospectionPanel
          serviceName={appInfo.serviceName}
          serviceType={appInfo.serviceType}
          providerId={appInfo.provider.id}
        />
      )}
    </Stack>
  );
}
