import { Stack } from "@mui/material";
import { useExternalProvider, useWindowCloseHandler } from "@/renderer/hooks";
import { useRosContext } from "@/renderer/hooks/useRosContext";
import ActionPanel from "@/renderer/pages/NodeManager/panels/ActionPanel";
import { getFileName } from "../../models";
import ServiceProvider from "../../providers/ServiceProvider";

export default function ActionSendGoalApp(): React.JSX.Element {
  const rosCtx = useRosContext();
  const { ready } = useExternalProvider({
    required: ["serviceName", "serviceType"],
    title: ({ serviceName }) => `Action - ${getFileName(serviceName)}`,
    createProvider: ({ logCtxRef, settingsCtxRef, host, port }) =>
      new ServiceProvider(logCtxRef, settingsCtxRef, host, "", port, false),
  });

  useWindowCloseHandler(window.serviceManager, async () => {
    if (ready) await ready.provider.stopAction(ready.values.serviceName);
  });

  return (
    <Stack sx={{ width: "100%", height: "100vh" }}>
      {ready && rosCtx.mapProviderRosNodes.size > 0 && (
        <ActionPanel
          actionName={ready.values.serviceName}
          actionType={ready.values.serviceType}
          providerId={ready.provider.id}
          showOptions={true}
        />
      )}
    </Stack>
  );
}
