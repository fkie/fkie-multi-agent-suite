import ChatBubbleOutlineOutlinedIcon from "@mui/icons-material/ChatBubbleOutlineOutlined";
import LinkOffIcon from "@mui/icons-material/LinkOff";
import PlayArrowOutlinedIcon from "@mui/icons-material/PlayArrowOutlined";
import { Button, Stack, Tooltip, Typography } from "@mui/material";
import { grey } from "@mui/material/colors";
import { alpha } from "@mui/material/styles";
import { ReactNode, useCallback, useEffect, useMemo, useState } from "react";
import { useCustomEventListener } from "react-custom-events";

import { LAYOUT_TABS } from "@/renderer/components/layout";
import { emitOpenComponent } from "@/renderer/components/layout/events";
import { useLoggingContext } from "@/renderer/hooks/useLoggingContext";
import { useNavigationContext } from "@/renderer/hooks/useNavigationContext";
import { useRosContext } from "@/renderer/hooks/useRosContext";
import { useSetting } from "@/renderer/hooks/useSetting";
import { RosTopic, RosTopicId, TopicExtendedInfo } from "@/renderer/models";
import { durabilityToString, livelinessToString, reliabilityToString } from "@/renderer/models/RosQos";
import { EndpointExtendedInfo } from "@/renderer/models/TopicExtendedInfo";
import { EVENT_PROVIDER_ROS_TOPICS } from "@/renderer/providers/eventTypes";
import { removeDDSuid } from "@/renderer/utils";
import { CopyButton } from "../UI";
import LongPressChip from "../UI/LongPressChip";

type TopicDetailsItemsProps = {
  providerId: string | undefined;
  topicId: RosTopicId;
  showConnections: boolean;
  nodeName: string;
};

export default function TopicDetailsItem(props: TopicDetailsItemsProps): React.JSX.Element {
  const { providerId, topicId, showConnections = true, nodeName = "" } = props;

  const logCtx = useLoggingContext();
  const navCtx = useNavigationContext();
  const rosCtx = useRosContext();
  const [topicInfo, setTopicInfo] = useState<TopicExtendedInfo | undefined>(undefined);
  const [showInfo, setShowInfo] = useState<boolean>(false);
  const [hasIncompatibleQos, setHasIncompatibleQos] = useState<boolean>(false);
  const [colorizeHosts] = useSetting<boolean>("colorizeHosts");

  function onEchoClick(topic: TopicExtendedInfo, external: boolean = false, openInTerminal: boolean = false): void {
    navCtx.openSubscriber({
      providerId: providerId || "",
      topic: topic.name,
      showOptions: true,
      defaultNoData: false,
      externalKeyModifier: external,
      forceOpenTerminal: openInTerminal,
    });
  }

  function onPublishClick(topic: TopicExtendedInfo, external: boolean = false, openInTerminal: boolean = false): void {
    navCtx.startPublisher({
      providerId: providerId || "",
      topicName: topic.name,
      topicType: topic.msgType,
      externalKeyModifier: external,
      forceOpenTerminal: openInTerminal,
    });
  }

  function updateTopicList(): void {
    if (providerId) {
      const provider = rosCtx.getProviderById(providerId);
      if (provider) {
        const rosTopic: RosTopic | undefined = provider?.getTopic(topicId);
        if (!rosTopic) {
          setTopicInfo(undefined);
          return;
        }
        const newTopicInfo: TopicExtendedInfo = new TopicExtendedInfo(rosTopic);
        // Get topics from the ros node list of each provider.
        for (const prov of rosCtx.providers) {
          if (prov.connection.domainId !== provider.connection.domainId) continue;
          for (const rosNode of prov.rosNodes) {
            // add node to publisher and subscriber
            newTopicInfo.add(rosNode);
          }
        }
        setTopicInfo(newTopicInfo);
        // check for incompatible qos
        let foundIncompatibleQos = false;
        for (const sub of rosTopic.subscriber || []) {
          if (sub.incompatible_qos) {
            foundIncompatibleQos = true;
            break;
          }
        }
        for (const pub of rosTopic.publisher || []) {
          if (pub.incompatible_qos) {
            foundIncompatibleQos = true;
            break;
          }
        }
        setHasIncompatibleQos(foundIncompatibleQos);
      }
    }
  }

  const getHostStyle = useCallback(
    function getHostStyle(providerId: string): object {
      if (providerId && colorizeHosts) {
        return {
          flexGrow: 1,
          alignItems: "center",
          borderLeftStyle: "solid",
          borderLeftColor: rosCtx.providerColor(providerId),
          borderLeftWidth: "0.5em",
        };
      }
      return { flexGrow: 1, alignItems: "center" };
    },
    [colorizeHosts, rosCtx.providerColor]
  );

  useCustomEventListener(EVENT_PROVIDER_ROS_TOPICS, () => {
    updateTopicList();
  });

  // biome-ignore lint/correctness/useExhaustiveDependencies: providerId, rosCtx.providers are trigger
  useEffect(() => {
    updateTopicList();
  }, [providerId, rosCtx.providers]);

  function addQosValue(
    value: string | number | undefined,
    nodeId: string,
    type: string,
    values: { [key: string]: { nodeId: string; type: string }[] }
  ): void {
    if (value !== undefined) {
      const val: string = `${value}`;
      if (!values[val]) {
        values[val] = [];
      }
      values[val].push({
        nodeId: nodeId,
        type: type,
      });
    }
  }

  const createReliabilityItem: (topicInfo: TopicExtendedInfo) => ReactNode = (topicInfo) => {
    const values: { [key: string]: { nodeId: string; type: string }[] } = {};

    for (const pub of topicInfo.publishers) {
      addQosValue(pub.info.qos?.reliability, pub.info.node_id, "pub", values);
    }
    for (const sub of topicInfo.subscribers) {
      addQosValue(sub.info.qos?.reliability, sub.info.node_id, "sub", values);
    }
    let index = 0;
    return (
      <Stack direction="row" spacing={"0.5em"} sx={{ paddingLeft: "1em" }}>
        <Typography variant="caption" sx={{ fontFamily: "monospace", color: "inherit" }}>
          Reliability:
        </Typography>
        {Object.entries(values).map(([key, value]) => {
          index += 1;
          return (
            <Stack key={`qos-reliability-${key}`} direction="row" spacing={"0.2em"}>
              {index > 1 && (
                <Typography variant="body2" sx={{ fontFamily: "monospace", color: "inherit" }}>
                  +
                </Typography>
              )}
              <Typography variant="body2" sx={{ fontFamily: "monospace", color: "inherit" }}>
                {reliabilityToString(Number.parseInt(key, 10))}
              </Typography>
              {index > 1 && (
                <Typography variant="body2" sx={{ fontFamily: "monospace", color: "inherit" }}>
                  {JSON.stringify(value.map((item) => removeDDSuid(item.nodeId)))}
                </Typography>
              )}
            </Stack>
          );
        })}
      </Stack>
    );
  };

  const createDurabilityItem: (topicInfo: TopicExtendedInfo) => ReactNode = (topicInfo) => {
    const values: { [key: string]: { nodeId: string; type: string }[] } = {};

    for (const pub of topicInfo.publishers) {
      addQosValue(pub.info.qos?.durability, pub.info.node_id, "pub", values);
    }
    for (const sub of topicInfo.subscribers) {
      addQosValue(sub.info.qos?.durability, sub.info.node_id, "sub", values);
    }
    let index = 0;
    return (
      <Stack direction="row" spacing={"0.5em"} sx={{ paddingLeft: "1em" }}>
        <Typography variant="caption" sx={{ fontFamily: "monospace", color: "inherit" }}>
          Durability:
        </Typography>
        {Object.entries(values).map(([key, value]) => {
          index += 1;
          return (
            <Stack key={`qos-durability-${key}`} direction="row" spacing={"0.2em"}>
              <Typography variant="body2" sx={{ fontFamily: "monospace", color: "inherit" }}>
                {durabilityToString(Number.parseInt(key, 10))}
              </Typography>
              {index > 1 && (
                <Typography variant="body2" sx={{ fontFamily: "monospace", color: "inherit" }}>
                  {JSON.stringify(value.map((item) => removeDDSuid(item.nodeId)))}
                </Typography>
              )}
            </Stack>
          );
        })}
      </Stack>
    );
  };

  const createLivelinessItem: (topicInfo: TopicExtendedInfo) => ReactNode = (topicInfo) => {
    const values: { [key: string]: { nodeId: string; type: string }[] } = {};

    for (const pub of topicInfo.publishers) {
      addQosValue(pub.info.qos?.liveliness, pub.info.node_id, "pub", values);
    }
    for (const sub of topicInfo.subscribers) {
      addQosValue(sub.info.qos?.liveliness, sub.info.node_id, "sub", values);
    }
    let index = 0;
    return (
      <Stack direction="row" spacing={"0.5em"} sx={{ paddingLeft: "1em" }}>
        <Typography variant="caption" sx={{ fontFamily: "monospace", color: "inherit" }}>
          Liveliness:
        </Typography>
        {Object.entries(values).map(([key, value]) => {
          index += 1;
          return (
            <Stack key={`qos-liveliness-${key}`} direction="row" spacing={"0.2em"}>
              <Typography variant="body2" sx={{ fontFamily: "monospace", color: "inherit" }}>
                {livelinessToString(Number.parseInt(key, 10))}
              </Typography>
              {index > 1 && (
                <Typography variant="body2" sx={{ fontFamily: "monospace", color: "inherit" }}>
                  {JSON.stringify(value.map((item) => removeDDSuid(item.nodeId)))}
                </Typography>
              )}
            </Stack>
          );
        })}
      </Stack>
    );
  };

  // biome-ignore lint/correctness/useExhaustiveDependencies: onPublishClick and onEchoClick changes on every re-render
  const createInfo = useMemo(() => {
    if (!topicInfo) return null;
    let topicName = topicId.name;
    const fullNodeName = nodeName ? `${nodeName}/` : "";
    if (fullNodeName && topicName.startsWith(fullNodeName)) {
      topicName = topicName.replace(fullNodeName, "");
    }

    return (
      <Stack direction="row" spacing={0} sx={{ alignItems: "center" }}>
        <Stack
          key={`pub-sub-${topicInfo.id}`}
          direction="row"
          spacing={"0.1em"}
          sx={{ alignItems: "center", margin: 0 }}
          style={{ display: "flex", flexGrow: 1, borderBottom: `1px solid ${alpha(grey[600], 0.4)}` }}
        >
          <LongPressChip
            size="small"
            onClick={(event) => {
              onPublishClick(topicInfo, event.nativeEvent.shiftKey, event.nativeEvent.ctrlKey);
            }}
            onLongPress={() => {
              onPublishClick(topicInfo, true, false);
            }}
            avatar={
              <Tooltip
                title={
                  <Stack sx={{ padding: 0, margin: 0 }}>
                    <Typography sx={{ fontWeight: "bold", fontSize: "inherit" }}>Create a publisher</Typography>
                    <Stack direction="row" spacing={"0.2em"}>
                      <Typography sx={{ fontWeight: "bold", fontSize: "inherit" }}>Shift or long press:</Typography>
                      <Typography sx={{ fontSize: "inherit" }}>alternative open location</Typography>
                    </Stack>
                    <Stack direction="row" spacing={"0.2em"}>
                      <Typography sx={{ fontWeight: "bold", fontSize: "inherit" }}>Ctrl:</Typography>
                      <Typography sx={{ fontSize: "inherit" }}>open in a terminal</Typography>
                    </Stack>
                  </Stack>
                }
                placement="left"
                disableInteractive
              >
                <PlayArrowOutlinedIcon
                  style={{ padding: 1, color: "#09770fff" }}
                  sx={{ fontSize: (theme) => theme.typography.fontSize }}
                />
              </Tooltip>
            }
            label={
              showConnections && (
                <Typography
                  sx={{ fontSize: "inherit", color: (topicInfo.publishers || []).length === 0 ? "warning" : "default" }}
                >
                  {topicInfo.publishers ? topicInfo.publishers.length : 0}
                </Typography>
              )
            }
          />
          <LongPressChip
            size="small"
            onClick={(event) => {
              onEchoClick(topicInfo, event.nativeEvent.shiftKey, event.nativeEvent.ctrlKey);
            }}
            onLongPress={() => {
              onEchoClick(topicInfo, true, false);
            }}
            avatar={
              <Tooltip
                title={
                  <Stack sx={{ padding: 0, margin: 0 }}>
                    <Typography sx={{ fontWeight: "bold", fontSize: "inherit" }}>Create a subscriber</Typography>
                    <Stack direction="row" spacing={"0.2em"}>
                      <Typography sx={{ fontWeight: "bold", fontSize: "inherit" }}>Shift or long press:</Typography>
                      <Typography sx={{ fontSize: "inherit" }}>alternative open location</Typography>
                    </Stack>
                    <Stack direction="row" spacing={"0.2em"}>
                      <Typography sx={{ fontWeight: "bold", fontSize: "inherit" }}>Ctrl:</Typography>
                      <Typography sx={{ fontSize: "inherit" }}>open in a terminal</Typography>
                    </Stack>
                  </Stack>
                }
                placement="left"
                disableInteractive
              >
                <ChatBubbleOutlineOutlinedIcon
                  style={{ paddingLeft: 3, paddingRight: 0, color: "#6c50e9ff" }}
                  sx={{ fontSize: (theme) => theme.typography.fontSize }}
                />
              </Tooltip>
            }
            label={
              showConnections && (
                <Typography
                  sx={{ fontSize: "inherit", color: (topicInfo.subscribers || []).length > 0 ? "default" : "warning" }}
                >
                  {topicInfo.subscribers ? topicInfo.subscribers.length : 0}
                </Typography>
              )
            }
          />
          {hasIncompatibleQos && (
            <Tooltip title={"There are subscribers with incompatible QoS"} placement="right" disableInteractive>
              <LinkOffIcon style={{ fontSize: "inherit", color: "red" }} sx={{ paddingLeft: "0.1em" }} />
            </Tooltip>
          )}
          <Button
            size="small"
            style={{
              marginLeft: "0.2em",
              textTransform: "none",
              justifyContent: "left",
            }}
            onClick={() => setShowInfo((prev) => !prev)}
            onDoubleClick={() => {
              navigator.clipboard.writeText(topicId.name);
              logCtx.info(`${topicId.name} copied`, "", `${topicId.name} copied`);
            }}
          >
            {`${topicName}`}
          </Button>
          {showInfo && <CopyButton value={topicId.name} fontSize="0.7em" />}
        </Stack>
      </Stack>
    );
  }, [topicInfo, showConnections, showInfo, hasIncompatibleQos, logCtx, nodeName, topicId]);

  // biome-ignore lint/correctness/useExhaustiveDependencies: createDurabilityItem, createLivelinessItem, createReliabilityItem changes on every re-render
  const createExtendedInfo = useMemo(() => {
    if (!topicInfo) return null;
    return (
      <Stack
        key={`info-${topicInfo.id}`}
        style={{ marginLeft: 15, paddingLeft: 5, borderLeft: `1px dashed ${alpha(grey[600], 0.4)}` }}
      >
        <Stack direction="row" spacing="0.3em" sx={{ alignItems: "center" }}>
          <Typography sx={{ fontWeight: "500", fontStyle: "italic", fontSize: "small" }}>Type:</Typography>
          <Typography sx={{ fontSize: "small" }}>{topicInfo.msgType}</Typography>
          <CopyButton value={topicInfo.msgType} fontSize="0.7em" />
        </Stack>
        <Typography sx={{ fontWeight: "500", fontStyle: "italic", fontSize: "small" }}>
          Publisher [{topicInfo.publishers?.length || 0}]:
        </Typography>
        {topicInfo.publishers?.map((item: EndpointExtendedInfo) => {
          const pubNodeName = removeDDSuid(item.info.node_id);
          return (
            <Stack
              key={item.info.node_id}
              direction="row"
              spacing="0.5em"
              style={getHostStyle(item.providerId)}
              sx={{ paddingLeft: "0.5em", alignItems: "center" }}
            >
              {item.info.incompatible_qos && item.info.incompatible_qos.length > 0 && (
                <Tooltip
                  title={`Incompatible QoS: ${JSON.stringify(item.info.incompatible_qos)}`}
                  placement="right"
                  disableInteractive
                >
                  <LinkOffIcon style={{ fontSize: "inherit", color: "red" }} />
                </Tooltip>
              )}
              <Button
                size="small"
                style={{
                  marginLeft: "0.3em",
                  textTransform: "none",
                  justifyContent: "left",
                  padding: 0,
                  color: "#09770fff",
                }}
                onClick={() => {
                  const id: string = `${item.providerId}${item.info.node_id.replaceAll("/", "#")}`;
                  navCtx.setSelected("topics-panel", [id], true);
                  // inform details panel tab about selected nodes by user
                  emitOpenComponent({
                    id: LAYOUT_TABS.DETAILS,
                    title: "Details",
                    component: LAYOUT_TABS.DETAILS,
                    closable: false,
                    toNodeId: "details-set",
                  });
                }}
              >
                {pubNodeName}
              </Button>
              <CopyButton value={pubNodeName} fontSize="0.7em" />
            </Stack>
          );
        })}
        <Typography sx={{ fontWeight: "500", fontStyle: "italic", fontSize: "small" }}>
          Subscriber [{topicInfo.subscribers.length || 0}]:
        </Typography>
        {topicInfo.subscribers.map((item: EndpointExtendedInfo) => {
          const subNodeName = removeDDSuid(item.info.node_id);
          return (
            <Stack
              key={item.info.node_id}
              direction="row"
              spacing="0.5em"
              style={getHostStyle(item.providerId)}
              sx={{ paddingLeft: "0.5em", alignItems: "center" }}
            >
              {item.info.incompatible_qos && item.info.incompatible_qos.length > 0 && (
                <Tooltip
                  title={`Incompatible QoS: ${JSON.stringify(item.info.incompatible_qos)}`}
                  placement="right"
                  disableInteractive
                >
                  <LinkOffIcon style={{ fontSize: "inherit", color: "red" }} />
                </Tooltip>
              )}
              <Button
                size="small"
                style={{
                  marginLeft: "0.3em",
                  textTransform: "none",
                  justifyContent: "left",
                  padding: 0,
                  color: "#6c50e9ff",
                }}
                onClick={() => {
                  // ${item.providerId}
                  const id: string = `${item.providerId}${item.info.node_id.replaceAll("/", "#")}`;
                  navCtx.setSelected("topics-panel", [id], true);
                  // inform details panel tab about selected nodes by user
                  emitOpenComponent({
                    id: LAYOUT_TABS.DETAILS,
                    title: "Details",
                    component: LAYOUT_TABS.DETAILS,
                    closable: false,
                    toNodeId: "details-set",
                  });
                }}
              >
                {subNodeName}
              </Button>
              <CopyButton value={subNodeName} fontSize="0.7em" />
            </Stack>
          );
        })}
        {topicInfo?.hasQos && (
          <Typography sx={{ fontWeight: "500", fontStyle: "italic", fontSize: "small" }}>Qos profiles:</Typography>
        )}
        {topicInfo?.hasQos && createReliabilityItem(topicInfo)}
        {topicInfo?.hasQos && createDurabilityItem(topicInfo)}
        {topicInfo?.hasQos && createLivelinessItem(topicInfo)}
      </Stack>
    );
  }, [topicInfo, getHostStyle, navCtx.setSelected]);

  return (
    <Stack direction="column" spacing={0} sx={{ alignItems: "left" }}>
      {createInfo}
      {showInfo && createExtendedInfo}
    </Stack>
  );
}
