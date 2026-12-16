import { useLoggingActions } from "@app-logger/renderer";
import { Stack } from "@mui/material";
import { useExternalProvider, useWindowCloseHandler } from "@/renderer/hooks";
import { useRosContext } from "@/renderer/hooks/useRosContext";
import { getFileName } from "../../models";
import TopicPublishPanel from "../../pages/NodeManager/panels/TopicPublishPanel";
import PublisherProvider from "../../providers/PublisherProvider";

export default function PublisherApp(): React.JSX.Element {
  const logCtx = useLoggingActions();
  const rosCtx = useRosContext();
  const { ready } = useExternalProvider({
    required: ["topicName", "topicType"],
    title: ({ topicName }) => `Publish - ${getFileName(topicName)}`,
    createProvider: ({ logCtxRef, settingsCtxRef, host, port }) =>
      new PublisherProvider(logCtxRef, settingsCtxRef, host, "", port, false),
  });

  // Electron: on close request, Browser: on tab close
  useWindowCloseHandler(window.publishManager, async () => {
    if (!ready) return;
    logCtx.info(`Stopping publisher node for '${ready.values.topicName}' on '${ready.provider.name()}'`, "");
    await ready.provider.stopPublisher(ready.values.topicName);
  });

  return (
    <Stack sx={{ width: "100%", height: "100vh" }}>
      {ready && rosCtx.mapProviderRosNodes.size > 0 && (
        <TopicPublishPanel
          topicName={ready.values.topicName}
          topicType={ready.values.topicType}
          providerId={ready.provider.id}
        />
      )}
    </Stack>
  );
}
