import { useLoggingActions } from "@app-logger/renderer";
import { Alert, Stack } from "@mui/material";
import { parseJsonParam, useExternalProvider, useWindowCloseHandler } from "@/renderer/hooks";
import { useRosContext } from "@/renderer/hooks/useRosContext";
import { getFileName } from "../../models";
import TopicEchoPanel from "../../pages/NodeManager/panels/TopicEchoPanel";
import SubscriberProvider from "../../providers/SubscriberProvider";

export default function SubscriberApp(): React.JSX.Element {
  const logCtx = useLoggingActions();
  const rosCtx = useRosContext();
  const { ready, connectingHost } = useExternalProvider({
    required: ["topic"],
    parseExtra: (params, onError) => ({
      noData: parseJsonParam<boolean>(params.get("noData"), false, "noData", onError),
    }),
    title: ({ topic }) => `Echo - ${getFileName(topic)}`,
    createProvider: ({ logCtxRef, settingsCtxRef, host, port }) =>
      new SubscriberProvider(logCtxRef, settingsCtxRef, host, "", port, false),
  });

  useWindowCloseHandler(window.subscriberManager, async () => {
    if (!ready) return;
    logCtx.info(`Stopping subscriber node for '${ready.values.topic}' on '${ready.provider.name()}'`, "");
    await ready.provider.stopSubscriber(ready.values.topic);
  });

  return (
    <Stack sx={{ width: "100%", height: "100vh" }}>
      {connectingHost && (
        <Alert severity="info" style={{ minWidth: 0 }}>
          connecting to {connectingHost}
        </Alert>
      )}
      {ready && rosCtx.mapProviderRosNodes.size > 0 && (
        <TopicEchoPanel
          showOptions
          provider={ready.provider}
          defaultTopic={ready.values.topic}
          defaultNoData={ready.extra.noData}
        />
      )}
    </Stack>
  );
}
