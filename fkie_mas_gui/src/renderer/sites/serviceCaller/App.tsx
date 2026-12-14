import { Stack } from "@mui/material";
import { useExternalProvider, useWindowCloseHandler } from "@/renderer/hooks";
import { useRosContext } from "@/renderer/hooks/useRosContext";
import ServiceCallerPanel from "@/renderer/pages/NodeManager/panels/ServiceCallerPanel";
import { getFileName } from "../../models";
import ServiceProvider from "../../providers/ServiceProvider";

export default function ServiceCallerApp(): React.JSX.Element {
  const rosCtx = useRosContext();
  const { ready } = useExternalProvider({
    required: ["serviceName", "serviceType"],
    title: ({ serviceName }) => `Call service - ${getFileName(serviceName)}`,
    createProvider: ({ logCtxRef, settingsCtxRef, host, port }) =>
      new ServiceProvider(logCtxRef, settingsCtxRef, host, "", port, false),
  });

  // nothing to stop, the window is just closed
  useWindowCloseHandler(window.serviceManager);

  return (
    <Stack sx={{ width: "100%", height: "100vh" }}>
      {ready && rosCtx.mapProviderRosNodes.size > 0 && (
        <ServiceCallerPanel
          serviceName={ready.values.serviceName}
          serviceType={ready.values.serviceType}
          providerId={ready.provider.id}
        />
      )}
    </Stack>
  );
}
