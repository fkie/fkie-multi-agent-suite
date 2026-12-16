import { Stack } from "@mui/material";
import { useExternalProvider, useWindowCloseHandler } from "@/renderer/hooks";
import { useRosContext } from "@/renderer/hooks/useRosContext";
import ServiceIntrospectionPanel from "@/renderer/pages/NodeManager/panels/ServiceIntrospectionPanel";
import { getFileName } from "../../models";
import ServiceProvider from "../../providers/ServiceProvider";

export default function ServiceIntrospectionApp(): React.JSX.Element {
  const rosCtx = useRosContext();
  const { ready } = useExternalProvider({
    required: ["serviceName", "serviceType"],
    title: ({ serviceName }) => `Introspect service - ${getFileName(serviceName)}`,
    createProvider: ({ logCtxRef, settingsCtxRef, host, port }) =>
      new ServiceProvider(logCtxRef, settingsCtxRef, host, "", port, false),
  });

  useWindowCloseHandler(window.serviceManager, async () => {
    if (ready) await ready.provider.stopServiceIntrospection(ready.values.serviceName);
  });

  return (
    <Stack sx={{ width: "100%", height: "100vh" }}>
      {ready && rosCtx.mapProviderRosNodes.size > 0 && (
        <ServiceIntrospectionPanel
          serviceName={ready.values.serviceName}
          serviceType={ready.values.serviceType}
          providerId={ready.provider.id}
        />
      )}
    </Stack>
  );
}
