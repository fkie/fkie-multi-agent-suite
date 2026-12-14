import { Stack } from "@mui/material";
import { useExternalProvider, useWindowCloseHandler } from "@/renderer/hooks";
import { useRosContext } from "@/renderer/hooks/useRosContext";
import ActionIntrospectionPanel from "@/renderer/pages/NodeManager/panels/ActionIntrospectionPanel";
import { getFileName } from "../../models";
import ServiceProvider from "../../providers/ServiceProvider";

export default function ActionIntrospectionApp(): React.JSX.Element {
  const rosCtx = useRosContext();
  const { ready } = useExternalProvider({
    required: ["serviceName", "serviceType"],
    title: ({ serviceName }) => `Introspect action - ${getFileName(serviceName)}`,
    createProvider: ({ logCtxRef, settingsCtxRef, host, port }) =>
      new ServiceProvider(logCtxRef, settingsCtxRef, host, "", port, false),
  });

  useWindowCloseHandler(window.serviceManager, async () => {
    if (ready) await ready.provider.stopActionIntrospection(ready.values.serviceName);
  });

  return (
    <Stack sx={{ width: "100%", height: "100vh" }}>
      {ready && rosCtx.mapProviderRosNodes.size > 0 && (
        <ActionIntrospectionPanel
          actionName={ready.values.serviceName}
          actionType={ready.values.serviceType}
          providerId={ready.provider.id}
        />
      )}
    </Stack>
  );
}
