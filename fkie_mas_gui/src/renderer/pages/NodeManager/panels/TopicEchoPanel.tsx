import AbcIcon from "@mui/icons-material/Abc";
import DataArrayIcon from "@mui/icons-material/DataArray";
import DataObjectIcon from "@mui/icons-material/DataObject";
import ExpandMoreIcon from "@mui/icons-material/ExpandMore";
import Filter1Icon from "@mui/icons-material/Filter1";
import KeyboardArrowDownIcon from "@mui/icons-material/KeyboardArrowDown";
import PauseIcon from "@mui/icons-material/Pause";
import PlayArrowIcon from "@mui/icons-material/PlayArrow";
import PlaylistRemoveIcon from "@mui/icons-material/PlaylistRemove";
import RestartAltIcon from "@mui/icons-material/RestartAlt";
import {
  Alert,
  Button,
  Divider,
  IconButton,
  Menu,
  MenuItem,
  Paper,
  Select,
  Stack,
  ToggleButton,
  Tooltip,
  Typography,
} from "@mui/material";
import { useCallback, useEffect, useMemo, useState } from "react";
import { useCustomEventListener } from "react-custom-events";
import { v4 as uuid } from "uuid";

import { Tag } from "@/renderer/components/UI";
import SearchBar from "@/renderer/components/UI/SearchBar";
import { useAlwaysCurrentRef } from "@/renderer/hooks/useAlwaysCurrentRef";
import { useAppState } from "@/renderer/hooks/useAppState";
import { useLoggingContext } from "@/renderer/hooks/useLoggingContext";
import { useRosContext } from "@/renderer/hooks/useRosContext";
import { useSetting } from "@/renderer/hooks/useSetting";
import { RosNode, RosQos, SubscriberFilter, TSubscriberEventExt } from "@/renderer/models";
import { Provider } from "@/renderer/providers";
import { EventProviderSubscriberEvent } from "@/renderer/providers/events";
import { EVENT_PROVIDER_SUBSCRIBER_EVENT_PREFIX } from "@/renderer/providers/eventTypes";
import { TEventCollapsedState } from "../../../components/layout/events";
import MessageFrame from "./MessageFrame";

function normalizePrint(size: number | undefined, fixed: number = 2, per: string = ""): string {
  if (size === undefined) return "n/a";
  if (size > 999999) {
    return `${(size / 1048576.0).toFixed(fixed)}MiB${per}`;
  }
  if (size > 999) {
    return `${(size / 1024.0).toFixed(fixed)}KiB${per}`;
  }
  return `${size.toFixed(fixed)}B${per}`;
}

interface TopicEchoPanelProps {
  showOptions: boolean;
  provider: Provider;
  defaultTopic: string;
  defaultNoData: boolean;
}

export default function TopicEchoPanel(props: TopicEchoPanelProps): React.JSX.Element {
  const { showOptions, provider, defaultTopic = "", defaultNoData = false } = props;

  const rosCtx = useRosContext();
  const logCtx = useLoggingContext();
  // Stable refs: always point to the latest context, but never trigger effects
  const rosCtxRef = useAlwaysCurrentRef(rosCtx);
  const logCtxRef = useAlwaysCurrentRef(logCtx);

  const [selectedProvider] = useState(provider.id);
  const [currentProvider, setCurrentProvider] = useState<Provider>();
  const [subscribed, setSubscribed] = useState(false);
  const [topicName, setTopic] = useState(defaultTopic);
  const [topicType, setTopicType] = useState<string>("");
  const [content, setContent] = useState<TSubscriberEventExt>();
  const [rootCollapsed, setRootCollapsed] = useState<boolean>(false);
  const [collapsedKeys, setCollapsedKeys] = useState<(string | number)[]>(["stamp", "covariance"]);
  const [history, setHistory] = useState<TSubscriberEventExt[]>([]);
  const [showStatistics, setShowStatistics] = useState(false);
  const [showSearchBar, setShowSearchBar] = useState(true);
  const [filterText, setFilterText] = useState("");
  const { value: showWholeFilteredMessage, set: setShowWholeFilteredMessage } = useAppState<boolean>(
    "topic-echo",
    "show-while-filtered-message",
    false,
    {
      version: 1,
      migrateFrom: {
        localStorageKey: "TopicEcho:showWholeFilteredMessage",
      },
    }
  );
  const { value: arrayItemsCount, set: setArrayItemsCount } = useAppState<number>(
    "topic-echo",
    `array-limit:${defaultTopic}`,
    15,
    {
      version: 1,
      migrateFrom: {
        localStorageKey: `TopicEcho:arrayLimit:${defaultTopic}`,
      },
    }
  );
  const [noData, setNoData] = useState(defaultNoData);
  const [noStr, setNoStr] = useState(false);
  const [noArr, setNoArr] = useState(false);
  const [hz, setHz] = useState(1.0);
  // TODO add option to change window size to echo topics
  const [windowSize /*, setWindowSize*/] = useState<number>(0);
  const [msgCount, setMsgCount] = useState<number>(10);
  const [pause, setPause] = useState<boolean>(false);
  const [event, setEvent] = useState<TSubscriberEventExt | undefined>();
  const [_currentSubscriberId, setCurrentSubscriberId] = useState<number>(0);
  const [_previousSubscriberId, setPreviousSubscriberId] = useState<number[]>([]);
  const [multipleSubscriberId, setMultipleSubscriberId] = useState<boolean>(false);
  const [receivedIndex, setReceivedIndex] = useState(0);
  const [qosAnchorEl, setQosAnchorEl] = useState<HTMLElement | null>(null);
  const [currentQos, setCurrentQos] = useState<RosQos | undefined>(undefined);
  const openQos = Boolean(qosAnchorEl);
  const [colorizeHosts] = useSetting<boolean>("colorizeHosts");
  const [backgroundColor] = useSetting<string>("backgroundColor");

  // let receivedIndex = 0;

  function handleQosClick(event: React.MouseEvent<HTMLButtonElement>): void {
    setQosAnchorEl(event.currentTarget);
  }
  function handleQosClose(): void {
    setQosAnchorEl(null);
  }

  // set default topic if defined
  useEffect(() => {
    if (defaultTopic && defaultTopic.length > 0) {
      setTopic(defaultTopic);
    }
  }, [defaultTopic]);

  useEffect(() => {
    if (!content) return;

    setHistory((prev) => {
      // Skip duplicates: the same message must not be added twice (e.g. when only msgCount changed)
      if (prev[0]?.receivedIndex === content.receivedIndex) return prev;
      return [content, ...prev.slice(0, msgCount - 1)];
    });
  }, [content, msgCount]);

  useEffect(() => {
    if (!event || event.receivedIndex !== -1) return;
    event.key = uuid();
    // Read header once and treat it as possibly undefined
    const header = event.data?.header as { seq?: number } | undefined;
    if (typeof header?.seq === "number") {
      event.seq = header.seq;
    }
    event.receivedIndex = receivedIndex;
    event.timestamp = Date.now();
    setReceivedIndex((prev) => prev + 1);
    setContent(event);
    setCurrentSubscriberId((prevId) => {
      if (event.subscriber_id !== prevId) {
        if (prevId !== 0) {
          setPreviousSubscriberId((prevIds) => {
            if (prevIds.includes(event.subscriber_id)) {
              setMultipleSubscriberId(true);
            }
            return [...prevIds.filter((a) => a !== prevId), prevId];
          });
        }
        return event.subscriber_id;
      }
      setMultipleSubscriberId(false);
      return prevId;
    });
  }, [event, receivedIndex]);

  useCustomEventListener(
    `${EVENT_PROVIDER_SUBSCRIBER_EVENT_PREFIX}_${topicName}`,
    (data: EventProviderSubscriberEvent) => {
      const event: TSubscriberEventExt = data.event as TSubscriberEventExt;
      if (event === undefined) return;
      if (data.provider.id !== provider.id) return;
      event.receivedIndex = -1;
      setEvent(event);
    },
    [topicName]
  );

  useCustomEventListener(
    `collapse_state_${topicName}`,
    (data: TEventCollapsedState) => {
      if (data.key === "") {
        setRootCollapsed(data.isCollapsed);
      } else {
        setCollapsedKeys((prev) => {
          if (data.isCollapsed) {
            return [...prev, data.key];
          }
          return prev.filter((item) => item !== data.key);
        });
      }
    },
    [topicName]
  );

  const resetStats = useCallback(() => {
    if (!provider) return;
    setContent(undefined);
    const filterMsg = new SubscriberFilter(noData, noArr, noStr, hz, windowSize, arrayItemsCount, true);
    rosCtxRef.current.updateFilterRosTopic(provider, topicName, filterMsg);
  }, [provider, noData, noArr, noStr, hz, windowSize, arrayItemsCount, topicName, rosCtxRef]);

  // initialize provider: only re-run if the filter values really change
  useEffect(() => {
    if (!provider) return;
    const filterMsg = new SubscriberFilter(noData, noArr, noStr, hz, windowSize, arrayItemsCount);
    rosCtxRef.current.updateFilterRosTopic(provider, topicName, filterMsg);
  }, [provider, noData, noArr, noStr, hz, windowSize, arrayItemsCount, topicName, rosCtxRef]);

  const close = useCallback(() => {
    setSubscribed(false);
    logCtxRef.current.debug(`unregister subscriber to topic ${topicName}`);
    rosCtxRef.current.unregisterSubscriber(provider, topicName);
  }, [provider, topicName, rosCtxRef, logCtxRef]);

  useEffect(() => {
    if (subscribed || pause) return;
    if (!provider) return;
    setCurrentProvider(provider);

    let msgType = "";
    // Get messageType from node list of the provider
    const nodeList: RosNode[] | undefined = rosCtx.mapProviderRosNodes.get(selectedProvider);
    // TODO: select QoS depending on publishers QoS, see choose_qos: https://github.com/ros2/ros2cli/blob/rolling/ros2topic/ros2topic/verb/echo.py
    let qos: RosQos | undefined;
    for (const node of nodeList || []) {
      for (const topic of node.subscribers || []) {
        if (msgType === "" && topicName === topic.name) {
          msgType = topic.msg_type;
        }
      }
      if (msgType === "") {
        for (const topic of node.publishers || []) {
          if (topicName === topic.name) {
            if (msgType === "") {
              msgType = topic.msg_type;
            }
          }
        }
      }
    }
    for (const topic of provider.rosTopics) {
      if (topic.name === topicName) {
        for (const pub of topic.publisher || []) {
          if (qos === undefined && pub.qos) {
            qos = pub.qos;
          }
        }
      }
    }
    setTopicType(msgType);
    setCurrentQos(qos);
    if (msgType) {
      logCtxRef.current.debug(`register subscriber to topic ${topicName}`);
      const filterMsg = new SubscriberFilter(noData, noArr, noStr, hz, windowSize, arrayItemsCount);
      rosCtxRef.current.registerSubscriber(provider, topicName, msgType, filterMsg, qos);
      setSubscribed(true);
    }
    // logCtx removed: logging must not re-trigger this effect
  }, [provider, topicName, rosCtx.mapProviderRosNodes, pause, subscribed, rosCtxRef, logCtxRef]);

  // biome-ignore lint/correctness/useExhaustiveDependencies: execute return statement on close this panel
  useEffect(() => {
    return (): void => {
      if (topicName) {
        close();
      }
    };
  }, []);

  const generateJsonTopics = useMemo(() => {
    return history.map((event) => {
      return (
        <MessageFrame
          key={event.key}
          event={event}
          domainId={String(currentProvider?.connection.domainId ?? 0)}
          qos={currentQos}
          filter={filterText}
          initRootCollapsed={rootCollapsed}
          initCollapsed={collapsedKeys}
        />
      );
    });
  }, [history, collapsedKeys, filterText, currentProvider, currentQos, rootCollapsed]);

  const rate = content?.rate;

  const createStatistics = useMemo(() => {
    return (
      <Stack spacing={0} sx={{ margin: 0 }}>
        <Stack
          direction="row"
          sx={{ alignItems: "center" }}
          onClick={() => {
            setShowStatistics((prev) => !prev);
          }}
        >
          <ExpandMoreIcon style={{ transform: `${showStatistics ? "" : "rotate(-90deg)"}` }} fontSize="small" />
          <Button
            size="small"
            color="inherit"
            style={{
              textTransform: "none",
            }}
          >
            <Stack spacing={1} direction="row" sx={{ fontSize: "0.8em", alignItems: "center" }}>
              <Tag text={`${content?.count || 0}`} color="info" tooltip="count of received message" />
              {content?.latched && (
                <Typography variant="body2" style={{ fontWeight: "bold" }}>
                  latched
                </Typography>
              )}
              <Typography variant="body2" style={{ fontWeight: "bold" }}>
                rate:
              </Typography>
              <Typography variant="body2">
                {rate !== undefined && rate > -1 ? `${rate.toFixed(2)} Hz` : "n/a"}
              </Typography>
            </Stack>
          </Button>
          <Tooltip title="reset stats" placement="bottom" disableInteractive>
            <IconButton
              size="small"
              onClick={(event) => {
                event.stopPropagation();
                resetStats();
              }}
            >
              <RestartAltIcon sx={{ fontSize: "inherit" }} />
            </IconButton>
          </Tooltip>
        </Stack>
        {showStatistics && (
          <Stack spacing={0} direction="column" sx={{ marginLeft: "0.7em" }}>
            <Stack spacing={1} direction="row">
              <Typography variant="body2" style={{ fontWeight: "bold" }}>
                size:
              </Typography>
              <Typography variant="body2">
                {(content?.size || -2) > -1
                  ? `${normalizePrint(content?.size, 2)} [min: ${normalizePrint(content?.size_min, 0)}, max: ${normalizePrint(content?.size_max, 0)}]`
                  : "n/a"}
              </Typography>
            </Stack>
            <Stack spacing={1} direction="row">
              <Typography variant="body2" style={{ fontWeight: "bold" }}>
                bw:
              </Typography>
              <Typography variant="body2">
                {(content?.bw || -2) > -1
                  ? `${normalizePrint(content?.bw, 2, "/s")} [min: ${normalizePrint(content?.bw_min, 0, "/s")}, max: ${normalizePrint(content?.bw_max, 0, "/s")}]`
                  : "n/a"}
              </Typography>
            </Stack>
          </Stack>
        )}
      </Stack>
    );
  }, [content, showStatistics]);

  const generateOptions = useMemo(() => {
    return (
      <Stack spacing={0.5} direction="column" sx={{ margin: 0.5 }}>
        <Stack spacing={0.5} direction="row">
          <Tooltip title="show message data" placement="bottom" disableInteractive>
            <ToggleButton size="small" value="noData" selected={!noData} onChange={() => setNoData(!noData)}>
              <DataObjectIcon sx={{ fontSize: "inherit" }} />
            </ToggleButton>
          </Tooltip>
          <Tooltip title="show arrays" placement="bottom" disableInteractive>
            <ToggleButton size="small" value="noArr" selected={!noArr} onChange={() => setNoArr(!noArr)}>
              <DataArrayIcon sx={{ fontSize: "inherit" }} />
            </ToggleButton>
          </Tooltip>
          <Tooltip title="show strings" placement="bottom" disableInteractive>
            <ToggleButton size="small" value="noStr" selected={!noStr} onChange={() => setNoStr(!noStr)}>
              <AbcIcon sx={{ fontSize: "inherit" }} />
            </ToggleButton>
          </Tooltip>
          <Tooltip title="limit message forward to 1 Hz" placement="bottom" disableInteractive>
            <ToggleButton
              size="small"
              value="noStr"
              selected={hz === 1.0}
              onChange={() => setHz(hz === 1.0 ? 0.0 : 1.0)}
            >
              <Filter1Icon sx={{ fontSize: "inherit" }} />
            </ToggleButton>
          </Tooltip>

          <Tooltip title="count of displayed array values" placement="bottom" disableInteractive>
            <Select
              id="select-array-count"
              autoWidth={false}
              value={arrayItemsCount.toString()}
              onChange={(event) => {
                setArrayItemsCount(Number.parseInt(event.target.value, 10));
              }}
              size="small"
              sx={{ fontSize: "0.5em" }}
            >
              {[0, 5, 15, 25, 55, 155].map((value) => {
                return (
                  <MenuItem key={`array-count-${value}`} value={value} sx={{ fontSize: "0.5em" }}>
                    {value.toString()}
                  </MenuItem>
                );
              })}
            </Select>
          </Tooltip>
          <Tooltip title="count of displayed messages" placement="bottom" disableInteractive>
            <Select
              id="select-msg-count"
              autoWidth={false}
              value={msgCount.toString()}
              onChange={(event) => {
                setMsgCount(Number.parseInt(event.target.value, 10));
              }}
              size="small"
              sx={{ fontSize: "0.5em" }}
            >
              {[1, 10, 20, 50, 100].map((value) => {
                return (
                  <MenuItem key={`msg-count-${value}`} value={value} sx={{ fontSize: "0.5em" }}>
                    {value.toString()}
                  </MenuItem>
                );
              })}
            </Select>
          </Tooltip>
        </Stack>
        {createStatistics}
        <Stack direction="row" sx={{ margin: 0.5 }}>
          {currentProvider?.rosVersion === "X" && (
            <>
              <Button
                id="qos-button"
                aria-controls={openQos ? "qos-menu" : undefined}
                aria-haspopup="true"
                aria-expanded={openQos ? "true" : undefined}
                variant="outlined"
                disableElevation
                onClick={handleQosClick}
                endIcon={<KeyboardArrowDownIcon />}
              >
                QoS
              </Button>
              <Menu
                id="qos-menu"
                slotProps={{ list: { "aria-labelledby": "qos-button" } }}
                anchorEl={qosAnchorEl}
                open={openQos}
                onClose={handleQosClose}
              >
                <MenuItem onClick={handleQosClose} disableRipple>
                  System Default
                </MenuItem>
                <MenuItem onClick={handleQosClose} disableRipple>
                  Sensor Data
                </MenuItem>
                <Divider sx={{ my: 0.5 }} />
                <MenuItem onClick={handleQosClose} disableRipple>
                  Services Default
                </MenuItem>
                <MenuItem onClick={handleQosClose} disableRipple>
                  Parameters
                </MenuItem>
                <MenuItem onClick={handleQosClose} disableRipple>
                  Parameter events
                </MenuItem>
                <MenuItem onClick={handleQosClose} disableRipple>
                  Action Status Default
                </MenuItem>
              </Menu>
            </>
          )}
          <Tooltip title={pause ? "start subscriber" : "stop subscriber"} placement="bottom" disableInteractive>
            <IconButton
              size="small"
              onClick={() => {
                setPause((prev) => {
                  if (!prev) {
                    close();
                  }
                  return !prev;
                });
              }}
            >
              {pause ? <PlayArrowIcon sx={{ fontSize: "inherit" }} /> : <PauseIcon sx={{ fontSize: "inherit" }} />}
            </IconButton>
          </Tooltip>
          <Tooltip title="clear messages" placement="bottom" disableInteractive>
            <IconButton
              size="small"
              onClick={() => {
                setHistory([]);
              }}
            >
              <PlaylistRemoveIcon sx={{ fontSize: "inherit" }} />
            </IconButton>
          </Tooltip>

          {showSearchBar && (
            <Stack spacing={1} direction="row" style={{ display: "flex", flexGrow: 1 }}>
              <SearchBar
                onSearch={(value) => {
                  setFilterText(value);
                }}
                placeholder="filter (OR: <space>, AND: +, NOT: !)"
                defaultValue={filterText}
                searchIcon={
                  <Tooltip
                    title="shows complete message if search result is valid"
                    placement="bottom"
                    disableInteractive
                  >
                    <ToggleButton
                      size="small"
                      value="noArr"
                      selected={showWholeFilteredMessage}
                      onChange={() => setShowWholeFilteredMessage((prev) => !prev)}
                      style={{ padding: 2, marginRight: "0.5em" }}
                    >
                      <DataObjectIcon sx={{ fontSize: "inherit" }} />
                    </ToggleButton>
                  </Tooltip>
                }
              />
            </Stack>
          )}
        </Stack>
      </Stack>
    );
  }, [
    currentProvider,
    noArr,
    noData,
    noStr,
    hz,
    pause,
    msgCount,
    arrayItemsCount,
    qosAnchorEl,
    openQos,
    showStatistics,
    showSearchBar,
    showWholeFilteredMessage,
    history,
    topicType,
    currentQos,
    content,
    filterText,
    createStatistics,
  ]);

  const getHostStyle = useCallback(
    function getHostStyle(): object {
      const providerId = currentProvider?.id;
      if (providerId && colorizeHosts) {
        return {
          flexGrow: 1,
          borderTopStyle: "solid",
          borderTopColor: rosCtx.providerColor(providerId),
          borderTopWidth: "0.3em",
          backgroundColor: backgroundColor,
        };
      }
      return { flexGrow: 1, backgroundColor: backgroundColor };
    },
    [currentProvider, backgroundColor, colorizeHosts, rosCtx]
  );

  function onKeyDown(event: React.KeyboardEvent): void {
    if (event.ctrlKey && event.key === "f") {
      setShowSearchBar(!showSearchBar);
      setFilterText("");
    }
  }

  return (
    <Stack
      onKeyDown={(event) => onKeyDown(event)}
      sx={{ ...getHostStyle(), height: "100%", overflow: "auto", alignItems: "center" }}
    >
      <Stack spacing={1} sx={{ height: "100%", width: "100%" }}>
        <Paper elevation={1}>
          <Stack direction="row" spacing={1} sx={{ alignItems: "center" }}>
            <Typography sx={{ fontWeight: "bold" }}>{topicName}</Typography>
            <Typography color="grey" sx={{ fontSize: "0.8em" }}>
              {currentProvider?.name()}
            </Typography>
          </Stack>
          <Stack>{showOptions && generateOptions}</Stack>
        </Paper>
        {multipleSubscriberId && <Typography color="red">Multiple MAS-Subscriber detected!</Typography>}
        <Stack sx={{ width: "100%", height: "100%", overflow: "auto" }}>
          {history && !noData && generateJsonTopics}
          {!currentProvider && (
            <Alert severity="info">Wait until the provider is initialized: [{selectedProvider}]</Alert>
          )}
        </Stack>
      </Stack>
    </Stack>
  );
}
