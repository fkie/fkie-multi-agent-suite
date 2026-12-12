import { Stack } from "@mui/material";
import { useEffect, useState } from "react";
import { useSettingsContext } from "@/lib/app-settings/renderer";
import { useLoggingActions } from "@/renderer/context/LoggingContext";
import { useAlwaysCurrentRef } from "@/renderer/hooks/useAlwaysCurrentRef";
import { useRosContext } from "@/renderer/hooks/useRosContext";
import { getFileName } from "../../models";
import TopicPublishPanel from "../../pages/NodeManager/panels/TopicPublishPanel";
import PublisherProvider from "../../providers/PublisherProvider";

interface IPublisherInfo {
  id: string;
  provider: PublisherProvider;
  topicName: string;
  topicType: string;
}

export default function PublisherApp(): React.JSX.Element {
  const logCtx = useLoggingActions();
  const rosCtx = useRosContext();
  const settingsCtx = useSettingsContext();
  const logCtxRef = useAlwaysCurrentRef(logCtx);
  const settingsCtxRef = useAlwaysCurrentRef(settingsCtx);
  const [pubInfo, setPubInfo] = useState<IPublisherInfo | null>(null);
  const appInfoRef = useAlwaysCurrentRef(pubInfo);

  async function initProvider(): Promise<void> {
    const queryString = window.location.search;
    console.log(`queryString: ${queryString}`);
    const urlParams = new URLSearchParams(queryString);
    const id = urlParams.get("id");
    const host = urlParams.get("host");
    const port = urlParams.get("port");
    const topic = urlParams.get("topicName");
    const topicType = urlParams.get("topicType");
    if (!host || !port) {
      logCtx.error(`invalid address ${host}:${port}`, "");
      return;
    }
    if (!topic) {
      logCtx.error(`invalid topic ${topic}`, "");
      return;
    }
    if (!topicType) {
      logCtx.error(`invalid topicType ${topicType}`, "");
      return;
    }
    if (!id) {
      logCtx.error(`no id found ${id}`, "");
      return;
    }
    document.title = `Publish - ${getFileName(topic)}`;
    const prov = new PublisherProvider(logCtxRef, settingsCtxRef, host, "", Number.parseInt(port, 10), false);
    if (await prov.init()) {
      rosCtx.addProvider(prov);
      setPubInfo({
        id: id,
        provider: prov,
        topicName: topic,
        topicType: topicType,
      });
    } else {
      logCtx.error(`connection to ${host}:${port} failed`, "");
    }
  }

  // biome-ignore lint/correctness/useExhaustiveDependencies: initProvider should only be called once on mount
  useEffect(() => {
    // Stops the publisher node of the current provider (shared by Electron and browser)
    const stopPublisher = async (): Promise<void> => {
      const info = appInfoRef.current;
      if (!info) return;
      logCtx.info(`Stopping publisher node for '${info.topicName}' on '${info.provider.name()}'`, "");
      await info.provider.stopPublisher(info.topicName);
    };

    let dispose: () => void;

    if (window.publishManager) {
      // Electron: the main process asks to close the window
      const unsubscribeClose = window.publishManager.onClose(async (id: string) => {
        try {
          await stopPublisher();
        } catch (error) {
          console.error("Failed to stop publisher:", error);
        } finally {
          // always close the window, even if stopping the publisher failed
          window.publishManager?.close(id);
        }
      });
      // remove exactly this listener on unmount (also on the StrictMode remount in dev)
      dispose = (): void => unsubscribeClose();
    } else {
      // Browser: on tab close
      const handler = (): void => {
        stopPublisher().catch((error) => console.error("Failed to stop publisher:", error));
      };
      window.addEventListener("beforeunload", handler);
      dispose = (): void => window.removeEventListener("beforeunload", handler);
    }

    initProvider();
    return dispose;
  }, []);

  return (
    <Stack sx={{ width: "100%", height: "100vh" }}>
      {pubInfo && rosCtx.mapProviderRosNodes.size > 0 && (
        <TopicPublishPanel
          topicName={pubInfo.topicName}
          topicType={pubInfo.topicType}
          providerId={pubInfo.provider.id}
        />
      )}
    </Stack>
  );
}
