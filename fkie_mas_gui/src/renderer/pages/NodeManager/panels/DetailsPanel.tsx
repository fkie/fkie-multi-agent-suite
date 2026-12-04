import ArrowBackIosIcon from "@mui/icons-material/ArrowBackIos";
import ArrowForwardIosIcon from "@mui/icons-material/ArrowForwardIos";
import ExpandMoreIcon from "@mui/icons-material/ExpandMore";
import { Alert, AlertTitle, Box, Button, IconButton, Stack, Tooltip, Typography } from "@mui/material";
import { useCallback, useEffect, useMemo, useReducer, useState } from "react";
import { useCustomEventListener } from "react-custom-events";
import JsonView from "react18-json-view";

import ServiceDetailsItem from "@/renderer/components/NodeDetails/ServiceDetailsItem";
import { default as TopicDetailsItem } from "@/renderer/components/NodeDetails/TopicDetailsItem";
import { getDiagnosticStyle } from "@/renderer/components/UI/Colors";
import CopyButton from "@/renderer/components/UI/CopyButton";
import Tag from "@/renderer/components/UI/Tag";
import { useAppState } from "@/renderer/hooks/useAppState";
import { useNavigationContext } from "@/renderer/hooks/useNavigationContext";
import { useRosContext } from "@/renderer/hooks/useRosContext";
import { useSetting } from "@/renderer/hooks/useSetting";
import {
  getDiagnosticLevelName,
  getFileName,
  LifecycleState,
  RosNode,
  RosNodeStatus,
  RosParameter,
  RosTopic,
  RosTopicId,
  TLogPathItem,
} from "@/renderer/models";
import { envFromSystemEnv } from "@/renderer/models/ProviderLaunchConfiguration";
import { TEventNodeDiagnostic, TEventNodeLifecycle } from "@/renderer/providers/events";
import {
  EVENT_NODE_DIAGNOSTIC,
  EVENT_NODE_LIFECYCLE,
  EVENT_PROVIDER_ROS_SERVICES,
  EVENT_PROVIDER_ROS_TOPICS,
} from "@/renderer/providers/eventTypes";
import { generateUniqueId } from "@/renderer/utils";
import { envEntryToStr } from "@/types";
import SystemInformationPanel from "./SystemInformationPanel";

function compareTopics(a: RosTopicId | RosTopic, b: RosTopicId | RosTopic): number {
  if (a.name < b.name) {
    return -1;
  }
  if (a.name > b.name) {
    return 1;
  }
  return 0;
}

export default function DetailsPanel(): React.JSX.Element {
  const rosCtx = useRosContext();
  const navCtx = useNavigationContext();

  const [indexOfSelected, setIndexOfSelected] = useState<number>(0);
  const [nodeShow, setNodeShow] = useState<RosNode | undefined>(undefined);
  const [logPaths, setLogPaths] = useState({}); // {node.idGlobal: TReplyLogPathItems}
  const [lifecycle, setLifecycle] = useState<LifecycleState | undefined>();
  const [updateDiagnostics, forceUpdateDiagnostics] = useReducer((x) => x + 1, 0);
  const [updateServices, forceUpdateServices] = useReducer((x) => x + 1, 0);
  const [updateTopics, forceUpdateTopics] = useReducer((x) => x + 1, 0);

  const { value: showDiagnosticHistory, set: setShowDiagnosticHistory } = useAppState<boolean>(
    "details",
    "show-diagnostic-history",
    false,
    {
      version: 1,
      migrateFrom: {
        localStorageKey: "DetailsPanel:showDiagnosticHistory",
      },
    }
  );
  const { value: showNodeInfo, set: setShowNodeInfo } = useAppState<boolean>("details", "show-node-info", true, {
    version: 1,
    migrateFrom: {
      localStorageKey: "DetailsPanel:showNodeInfo",
    },
  });
  const { value: showPublishers, set: setShowPublishers } = useAppState<boolean>("details", "show-publishers", true, {
    version: 1,
    migrateFrom: {
      localStorageKey: "DetailsPanel:showPublishers",
    },
  });

  const { value: showSubscribers, set: setShowSubscribers } = useAppState<boolean>(
    "details",
    "show-subscribers",
    true,
    {
      version: 1,
      migrateFrom: {
        localStorageKey: "DetailsPanel:showSubscribers",
      },
    }
  );
  const { value: showServices, set: setShowServices } = useAppState<boolean>("details", "show-services", true, {
    version: 1,
    migrateFrom: {
      localStorageKey: "DetailsPanel:showServices",
    },
  });
  const { value: showConnections } = useAppState<boolean>("details", "show-connections", true, {
    version: 1,
    migrateFrom: {
      localStorageKey: "DetailsPanel:showConnections",
    },
  });
  const { value: showLaunchParameter, set: setShowLaunchParameter } = useAppState<boolean>(
    "details",
    "show-launch-parameter",
    true,
    {
      version: 1,
      migrateFrom: {
        localStorageKey: "DetailsPanel:showLaunchParameter",
      },
    }
  );
  const [backgroundColor] = useSetting<string>("backgroundColor");
  const [isDarkMode] = useSetting<boolean>("useDarkMode");
  const [colorizeHosts] = useSetting<boolean>("colorizeHosts");

  useEffect(() => {
    const idToShow = navCtx.selection.selectedNodes[indexOfSelected];
    setNodeShow(rosCtx.nodeMap.get(idToShow));
  }, [navCtx.selection, rosCtx.nodeMap, indexOfSelected]);

  useEffect(() => {
    setIndexOfSelected(0);
  }, [navCtx.selection]);

  useEffect(() => {
    if (!nodeShow) return;
    const provider = rosCtx.getProviderById(nodeShow.providerId as string, true);
    setLifecycle(provider?.getLifecycleForNode(nodeShow.id));
  }, [nodeShow, rosCtx.getProviderById]);

  useCustomEventListener(EVENT_PROVIDER_ROS_SERVICES, () => {
    forceUpdateServices();
  });

  useCustomEventListener(EVENT_PROVIDER_ROS_TOPICS, () => {
    forceUpdateTopics();
  });

  useCustomEventListener(EVENT_NODE_DIAGNOSTIC, (data: TEventNodeDiagnostic) => {
    if (data.node.name === nodeShow?.name) {
      forceUpdateDiagnostics();
    }
  });

  useCustomEventListener(EVENT_NODE_LIFECYCLE, (data: TEventNodeLifecycle) => {
    if (!nodeShow) return;
    if (data.lifecycle.id === nodeShow.id && data.provider.id === nodeShow.providerId) {
      setLifecycle(data.lifecycle);
    }
  });

  const getHostStyle = useCallback(
    (providerId: string | undefined) => {
      if (providerId && colorizeHosts) {
        return {
          borderTopStyle: "solid",
          borderTopColor: rosCtx.providerColor(providerId),
          borderTopWidth: "0.4em",
        };
      }
      return {};
    },
    [colorizeHosts, rosCtx.providerColor]
  );

  const createDiagnostics = useMemo(() => {
    if (!nodeShow) return <></>;
    if ((nodeShow.diagnostic?.diagnosticLevel || 0) > 0 || nodeShow.diagnostic?.getColor(isDarkMode)) {
      return (
        <Stack sx={{ paddingTop: "0.5em" }}>
          <Stack
            direction="row"
            sx={{ alignItems: "center" }}
            onClick={() => {
              setShowDiagnosticHistory((prev) => !prev);
            }}
          >
            <ExpandMoreIcon
              style={{ transform: `${showDiagnosticHistory ? "" : "rotate(-90deg)"}` }}
              fontSize="small"
            />
            <Button
              size="small"
              color="inherit"
              style={{
                textTransform: "none",
              }}
            >
              <Typography
                variant="body1"
                style={getDiagnosticStyle(nodeShow.diagnostic?.diagnosticLevel || 0)}
                sx={{ marginBottom: 1 }}
              >
                {getDiagnosticLevelName(nodeShow.diagnostic?.diagnosticLevel || 0)}:{" "}
                {nodeShow.diagnostic?.diagnosticMessage}
              </Typography>
            </Button>
          </Stack>
          {showDiagnosticHistory &&
            nodeShow.diagnostic?.diagnosticArray.map((da, daIndex) => {
              return da.status?.map((ds, dsIndex) => {
                return (
                  <Stack
                    // biome-ignore lint/suspicious/noArrayIndexKey: <explanation>
                    key={`${daIndex}-${dsIndex}-diagnostic-status`}
                    direction="column"
                  >
                    <Stack direction="row" sx={{ width: "100%", display: "flex", flexGrow: 1, flexDirection: "row" }}>
                      <Typography variant="body1" sx={{ marginLeft: "1.5em", marginRight: "0.5em" }}>
                        {daIndex + 1}:
                      </Typography>
                      <Typography
                        variant="body1"
                        style={getDiagnosticStyle(ds.level || 0)}
                        sx={{ paddingLeft: "0.5em" }}
                      >
                        {getDiagnosticLevelName(ds.level || 0)}: {ds.message}
                      </Typography>
                    </Stack>
                    {ds.values?.map((dsItem) => {
                      return (
                        <Stack
                          key={`${dsItem.key}-diagnostic-keyvalue`}
                          direction="row"
                          sx={{ width: "100%", display: "flex", flexGrow: 1, flexDirection: "row" }}
                        >
                          <Typography variant="body1" sx={{ marginLeft: "3em", marginRight: "0.5em", marginBottom: 1 }}>
                            {dsItem.key}:
                          </Typography>
                          <Typography
                            variant="body1"
                            sx={{
                              paddingLeft: "0.5em",
                              marginBottom: 1,
                              color: { xs: "text.primary", sm: "text.primary" },
                            }}
                          >
                            {dsItem.value}
                          </Typography>
                        </Stack>
                      );
                    })}
                  </Stack>
                );
              });
            })}
        </Stack>
      );
    }
    return <></>;
  }, [nodeShow, updateDiagnostics, showDiagnosticHistory, isDarkMode]);

  const createNodeDetailsInfo = useMemo(() => {
    if (!nodeShow) return <></>;
    return (
      <Stack
        key={nodeShow.idGlobal}
        // spacing={1}
        sx={{ alignItems: "left" }}
      >
        <Stack
          direction="row"
          sx={{ alignItems: "center" }}
          onClick={() => {
            setShowNodeInfo((prev) => !prev);
          }}
        >
          <ExpandMoreIcon style={{ transform: `${showNodeInfo ? "" : "rotate(-90deg)"}` }} fontSize="small" />
          <Button
            size="small"
            color="inherit"
            style={{
              textTransform: "none",
            }}
          >
            <Typography variant="caption" sx={{ fontWeight: "bold" }}>
              Node Details:
            </Typography>
          </Button>
        </Stack>
        {showNodeInfo && (
          <Stack spacing="0.5em">
            {nodeShow.pid && Math.round(nodeShow.pid) > 0 && (
              <Stack direction="row" spacing={0.5}>
                <Tag color="default" title="PID:" text={`${nodeShow.pid}`} wrap />
              </Stack>
            )}
            {nodeShow.processIds.length > 0 && (
              <Stack direction="row" spacing={0.5}>
                <Tag
                  color="default"
                  title={`PID${nodeShow.processIds.length > 1 ? "s" : ""}:`}
                  text={`${nodeShow.processIds.join(", ")}`}
                  tooltip={
                    "Process IDs of all processes found for this node, including the screens in which the nodes were started."
                  }
                  wrap
                />
              </Stack>
            )}
            {lifecycle?.state && (
              <Stack direction="row" spacing={0.5}>
                <Tag color="default" title="Lifecycle:" text={`${lifecycle?.state}`} wrap />
              </Stack>
            )}
            {/* {(lifecycle?.available_transitions || []).length > 0 && (
              <Stack direction="row" spacing={0.5}>
                <Tag
                  color="default"
                  title="Lifecycle transitions:"
                  text={`${JSON.stringify(lifecycle?.available_transitions)}`}
                  wrap
                />
              </Stack>
            )} */}
            {nodeShow.id && nodeShow.id !== nodeShow.name && (
              <Stack direction="row" spacing={0.5}>
                <Tag color="default" title="ID:" text={`${nodeShow.id}`} wrap />
              </Stack>
            )}
            {nodeShow.node_API_URI && nodeShow.node_API_URI.length > 0 && (
              <Stack direction="row" spacing={0.5}>
                <Tag color="default" title="URI:" text={nodeShow.node_API_URI} wrap />
              </Stack>
            )}
            {nodeShow.masteruri && nodeShow.masteruri.length > 0 && (
              <Stack direction="row" spacing={0.5}>
                <Tag color="default" title="MASTERURI:" text={nodeShow.masteruri} wrap />
              </Stack>
            )}
            {nodeShow.location && (
              <Stack direction="row" spacing={0.5}>
                <Tag color="default" title="Location:" text={`${nodeShow.location} - ${nodeShow.providerName}`} wrap />
              </Stack>
            )}
            {nodeShow.container_name ? (
              <Stack direction="row" spacing={0.5}>
                <Tag color="default" title="Container:" text={`${nodeShow.container_name}`} wrap />
              </Stack>
            ) : (
              nodeShow.getAllContainers().length > 0 && (
                <Stack direction="row" spacing={0.5}>
                  <Tag
                    color="default"
                    title="Container:"
                    text={`${nodeShow.getAllContainers().length === 1 ? nodeShow.getAllContainers()[0] : JSON.stringify(nodeShow.getAllContainers())}`}
                    wrap
                  />
                </Stack>
              )
            )}
            {nodeShow.guid && (
              <Stack direction="row" spacing={0.5}>
                <Tag color="default" title="GID:" text={`${nodeShow.guid}`} wrap />
              </Stack>
            )}
            {nodeShow.screens && nodeShow.screens.length > 0 && (
              <Stack direction="row" spacing={0.5}>
                {nodeShow.screens.map((screen) => (
                  <Tag
                    key={`screen-${screen}-`}
                    color="default"
                    title="Screen:"
                    text={screen}
                    wrap
                    copyButton={screen}
                  />
                ))}
              </Stack>
            )}
            {nodeShow.launchInfo.size > 0 && (
              <Stack direction="row" spacing={0.5}>
                {Array.from(nodeShow.launchInfo.keys()).map((launchPath) => (
                  <Tag
                    key={launchPath}
                    color="default"
                    title={`${launchPath === nodeShow.launchPath ? "*" : ""}Launch:`}
                    text={getFileName(launchPath)}
                    wrap
                    copyButton={launchPath}
                  />
                ))}
              </Stack>
            )}
            <Stack direction="column" spacing={0.5}>
              {!logPaths[nodeShow.idGlobal] || logPaths[nodeShow.idGlobal]?.error ? (
                <Stack direction="column" spacing={0.5} sx={{ padding: 0 }}>
                  <Button
                    type="submit"
                    // variant="contained"
                    color="warning"
                    sx={{ justifyContent: "flex-start", textTransform: "none"}}
                    size="small"
                    onClick={async () => {
                      const logs = await rosCtx.getProviderById(nodeShow.providerId)?.getLogPaths([nodeShow.name]);
                      logPaths[nodeShow.idGlobal] = logs;
                      setLogPaths({ ...logPaths });
                    }}
                  >
                    get log paths
                  </Button>
                  {logPaths[nodeShow.idGlobal]?.error && (
                    <Typography variant="body2" sx={{ color: "warning" }}>
                      {logPaths[nodeShow.idGlobal]?.error}
                    </Typography>
                  )}
                </Stack>
              ) : (
                logPaths[nodeShow.idGlobal].paths.map((logItem: TLogPathItem) => {
                  return (
                    <Stack key={`log-${logItem.node}-${generateUniqueId()}`}>
                      <Stack direction="row" spacing={0.5}>
                        <Tag
                          key={logItem.screen_log}
                          color="default"
                          title="Screen log:"
                          text={logItem.screen_log}
                          wrap
                          copyButton={logItem.screen_log}
                        />
                      </Stack>
                      <Stack direction="row" spacing={0.5}>
                        <Tag
                          key={logItem.ros_log}
                          color="default"
                          title="Ros log:"
                          text={logItem.ros_log}
                          wrap
                          copyButton={logItem.ros_log}
                        />
                      </Stack>
                    </Stack>
                  );
                })
              )}
            </Stack>
          </Stack>
        )}
      </Stack>
    );
  }, [nodeShow, showNodeInfo, logPaths, lifecycle]);

  const createTopicsView = useMemo(() => {
    if (!nodeShow) return <></>;
    const provider = rosCtx.getProviderById(nodeShow.providerId);
    return (
      <Stack spacing="0">
        {nodeShow.subscribers && (
          <Stack spacing={0} sx={{ paddingTop: "0.5em" }}>
            <Stack
              direction="row"
              sx={{ alignItems: "center" }}
              onClick={() => {
                setShowSubscribers((prev) => !prev);
              }}
            >
              <ExpandMoreIcon style={{ transform: `${showSubscribers ? "" : "rotate(-90deg)"}` }} fontSize="small" />
              <Button
                size="small"
                color="inherit"
                style={{
                  textTransform: "none",
                }}
              >
                <Typography variant="caption" sx={{ fontWeight: "bold" }}>
                  Subscribed topics:
                  {` [${nodeShow.subscribers.length}]`}
                </Typography>
              </Button>
            </Stack>
            {showSubscribers &&
              Array.from(nodeShow.subscribers.values())
                .sort(compareTopics)
                .map((topic: RosTopicId) => (
                  <TopicDetailsItem
                    key={`${topic.name}-${topic.msg_type}`}
                    providerId={provider?.id}
                    topicId={topic}
                    showConnections={showConnections}
                    nodeName={nodeShow.name}
                  />
                ))}
          </Stack>
        )}

        {nodeShow.publishers && (
          <Stack spacing={0} sx={{ paddingTop: "0.5em" }}>
            <Stack
              direction="row"
              sx={{ alignItems: "center" }}
              onClick={() => {
                setShowPublishers((prev) => !prev);
              }}
            >
              <ExpandMoreIcon style={{ transform: `${showPublishers ? "" : "rotate(-90deg)"}` }} fontSize="small" />
              <Button
                size="small"
                color="inherit"
                style={{
                  textTransform: "none",
                }}
              >
                <Typography variant="caption" sx={{ fontWeight: "bold" }}>
                  Published topics:
                  {` [${nodeShow.publishers.length}]`}
                </Typography>
              </Button>
            </Stack>
            {showPublishers &&
              nodeShow.publishers
                .sort(compareTopics)
                .map((topic) => (
                  <TopicDetailsItem
                    key={`${topic.name}-${topic.msg_type}`}
                    providerId={provider?.id}
                    topicId={topic}
                    showConnections={showConnections}
                    nodeName={nodeShow.name}
                  />
                ))}
          </Stack>
        )}
      </Stack>
    );
  }, [nodeShow, updateTopics, showPublishers, showSubscribers, showConnections]);

  const createServicesView = useMemo(() => {
    if (!nodeShow) return <></>;
    const provider = rosCtx.getProviderById(nodeShow.providerId);
    return (
      <Stack spacing={0} sx={{ paddingTop: "0.5em" }}>
        <Stack
          direction="row"
          sx={{ alignItems: "center" }}
          onClick={() => {
            setShowServices((prev) => !prev);
          }}
        >
          <ExpandMoreIcon style={{ transform: `${showServices ? "" : "rotate(-90deg)"}` }} fontSize="small" />
          <Button
            size="small"
            color="inherit"
            style={{
              textTransform: "none",
            }}
          >
            <Typography variant="caption" sx={{ fontWeight: "bold" }}>
              Services:
              {` [${nodeShow.services?.length || 0}]`}
            </Typography>
          </Button>
        </Stack>

        {showServices &&
          nodeShow.services?.sort(compareTopics).map((service) => {
            return (
              <ServiceDetailsItem
                key={`${service.name}-${service.msg_type}`}
                providerId={provider?.id}
                serviceId={service}
                nodeName={nodeShow.name}
              />
            );
          })}
      </Stack>
    );
  }, [nodeShow, updateServices, showServices]);

  const createLaunchView = useMemo(() => {
    if (!nodeShow || !nodeShow.services) return <></>;
    return (
      <Stack spacing={0} sx={{ paddingTop: "0.5em" }}>
        <Stack
          direction="row"
          sx={{ alignItems: "center" }}
          onClick={() => {
            setShowLaunchParameter((prev) => !prev);
          }}
        >
          <ExpandMoreIcon style={{ transform: `${showLaunchParameter ? "" : "rotate(-90deg)"}` }} fontSize="small" />
          <Button
            size="small"
            color="inherit"
            style={{
              textTransform: "none",
            }}
          >
            <Typography variant="caption" sx={{ fontWeight: "bold" }}>
              Launch Info:
            </Typography>
          </Button>
        </Stack>
        {showLaunchParameter &&
          Array.from(nodeShow.launchInfo.keys()).map((launchPath: string) => {
            const launchInfo = nodeShow.launchInfo.get(launchPath);
            const provider = rosCtx.getProviderById(nodeShow.providerId);

            let envPrefix = "";
            if (provider) {
              envPrefix = provider.startConfiguration?.getEnvPrefix() || "";
              if (!envPrefix) {
                envPrefix = envFromSystemEnv(provider.systemEnv)
                  .map((entry) => envEntryToStr(entry))
                  .join(" ");
              }
            }
            const launchPrefix = launchInfo?.launch_prefix ? launchInfo?.launch_prefix : "";
            if (launchInfo) {
              return (
                <Stack key={launchPath} sx={{ marginTop: "0.5em" }}>
                  <Typography variant="caption">
                    <Box sx={{ fontWeight: "bold" }}>
                      {`${launchPath.split("/").slice(-1)} [${launchInfo.parametersJoined?.length}]`}
                    </Box>
                  </Typography>
                  {launchInfo.cmd && (
                    <Stack direction="column" sx={{ paddingBottom: 0.5 }}>
                      {launchInfo.timer_period !== null && launchInfo.timer_period > 0 && (
                        <Typography variant="caption">
                          <Stack direction="row" spacing={0.5}>
                            <Box sx={{ fontWeight: "bold", color: "orange" }}>Delayed start:</Box>
                            <Box sx={{ fontWeight: "normal" }}>{launchInfo.timer_period} sec</Box>
                          </Stack>
                        </Typography>
                      )}
                      {launchInfo.sigkill_timeout !== null && launchInfo.sigkill_timeout > 0 && (
                        <Typography variant="caption">
                          <Stack direction="row" spacing={0.5}>
                            <Box sx={{ fontWeight: "bold", color: "orange" }}>Kill on stop:</Box>
                            <Box sx={{ fontWeight: "normal" }}>{launchInfo.sigkill_timeout} ms</Box>
                          </Stack>
                        </Typography>
                      )}
                      <Stack
                        direction="column"
                        sx={{
                          background: (theme) => theme.palette.background.default,
                          spacing: "0",
                          paddingLeft: "0.3em",
                        }}
                      >
                        {(envPrefix || launchPrefix) && (
                          <Tooltip title={`${envPrefix} ${launchPrefix} ${launchInfo.cmd}`} disableInteractive>
                            <Stack direction="row" spacing="0.3em">
                              <Typography variant="subtitle2" sx={{ fontWeight: "bold" }}>
                                env & cmd:
                              </Typography>
                              <CopyButton value={`${envPrefix} ${launchPrefix} ${launchInfo.cmd}`} fontSize="0.6em" />
                            </Stack>
                          </Tooltip>
                        )}
                        {envPrefix && (
                          <Tooltip title={envPrefix} disableInteractive>
                            <Stack direction="row" spacing="0.3em">
                              <Typography variant="subtitle2" sx={{ fontWeight: "bold" }}>
                                env:
                              </Typography>
                              <Typography variant="body2" align="justify" noWrap>
                                {envPrefix}
                              </Typography>
                              <CopyButton value={envPrefix} fontSize="0.6em" />
                            </Stack>
                          </Tooltip>
                        )}
                        {launchInfo.launch_prefix && (
                          <Typography variant="caption">
                            <Stack direction="row" spacing={0.5}>
                              <Box sx={{ fontWeight: "bold", color: "orange" }}>launch prefix:</Box>
                              <Box sx={{ fontWeight: "normal" }}>{launchInfo.launch_prefix}</Box>
                            </Stack>
                          </Typography>
                        )}

                        <Tooltip title={launchInfo.cmd} disableInteractive>
                          <Stack direction="row" spacing="0.3em">
                            <Typography variant="subtitle2" sx={{ fontWeight: "bold" }}>
                              command:
                            </Typography>
                            <Typography variant="body2" align="justify" noWrap>
                              {launchInfo.cmd}
                            </Typography>
                            <CopyButton value={launchInfo.cmd} fontSize="0.6em" />
                          </Stack>
                        </Tooltip>
                      </Stack>
                    </Stack>
                  )}
                  {launchInfo.additional_env && (
                    <Stack sx={{ pt: 1 }}>
                      <Typography variant="caption" sx={{ fontWeight: "bold" }}>
                        additional environment:
                      </Typography>
                      <JsonView
                        src={launchInfo.additional_env}
                        dark={isDarkMode}
                        theme="a11y"
                        enableClipboard={false}
                        ignoreLargeArray={false}
                        collapseObjectsAfterLength={3}
                        displaySize={"collapsed"}
                        collapsed={(params: {
                          node: Record<string, unknown> | Array<unknown>; // Object or array
                          indexOrName: number | string | undefined;
                          depth: number;
                          size: number; // Object's size or array's length
                        }) => {
                          if (params.indexOrName === undefined) {
                            // do not collapse root element
                            return false;
                          }
                          if (Array.isArray(params.node) && params.node.length === 0) {
                            return true;
                          }
                          if (params.depth > 3) return true;
                          return false;
                        }}
                      />
                    </Stack>
                  )}
                  {launchInfo.remove_environment && launchInfo.remove_environment.length > 0 && (
                    <Stack sx={{ pt: 1 }}>
                      <Typography variant="caption" sx={{ fontWeight: "bold" }}>
                        removed environment:
                      </Typography>
                      <JsonView
                        src={launchInfo.remove_environment}
                        dark={isDarkMode}
                        theme="a11y"
                        enableClipboard={false}
                        ignoreLargeArray={false}
                        collapseObjectsAfterLength={3}
                        displaySize={"collapsed"}
                        collapsed={true}
                      />
                    </Stack>
                  )}
                  {launchInfo.parametersJoined && launchInfo.parametersJoined.length > 0 && (
                    <Stack sx={{ pt: 1 }}>
                      <Typography variant="caption" sx={{ fontWeight: "bold" }}>
                        parameter:{" "}
                      </Typography>
                      <JsonView
                        src={launchInfo.parametersJoined?.reduce((dictionary, param: RosParameter) => {
                          dictionary[param.name] = param.value;
                          return dictionary;
                        }, {})}
                        dark={isDarkMode}
                        theme="a11y"
                        enableClipboard={false}
                        ignoreLargeArray={false}
                        collapseObjectsAfterLength={3}
                        displaySize={"collapsed"}
                        collapsed={(params: {
                          node: Record<string, unknown> | Array<unknown>; // Object or array
                          indexOrName: number | string | undefined;
                          depth: number;
                          size: number; // Object's size or array's length
                        }) => {
                          if (params.indexOrName === undefined) {
                            // do not collapse root element
                            return false;
                          }
                          if (Array.isArray(params.node) && params.node.length === 0) {
                            return true;
                          }
                          if (params.depth > 3) return true;
                          return false;
                        }}
                      />
                    </Stack>
                  )}
                </Stack>
              );
            }
            // biome-ignore lint/correctness/useJsxKeyInIterable: <explanation>
            return <></>;
          })}
      </Stack>
    );
  }, [nodeShow, showServices, showLaunchParameter, isDarkMode]);

  const createDetailsView = useMemo(() => {
    if (!nodeShow) return <></>;
    return (
      <Stack
        key={nodeShow.idGlobal}
        // spacing={1}
        sx={{ alignItems: "left", height: "100%" }}
      >
        {(navCtx.selection.selectedNodes?.length ?? 0) > 1 && (
          <Stack direction="row" sx={{ justifyContent: "center" }}>
            <Typography sx={{ color: "grey" }} variant="body2">
              selected: {navCtx.selection.selectedNodes.length}, displayed: 1
            </Typography>
          </Stack>
        )}
        <Stack
          direction="row"
          style={{ alignItems: "center", paddingTop: 0, marginBottom: 0.5 }}
          sx={getHostStyle(nodeShow.providerId)}
        >
          {navCtx.history.length > 0 ? (
            <Tooltip title={"Go back to last node"} placement="bottom">
              <IconButton
                color="error"
                onClick={(event) => {
                  navCtx.setSelectedFromHistory("details-panel");
                  event?.stopPropagation();
                }}
                size="small"
              >
                <ArrowBackIosIcon fontSize="inherit" />
              </IconButton>
            </Tooltip>
          ) : (
            indexOfSelected > 0 && (
              <Tooltip title={"Go to previous selected node"} placement="bottom">
                <IconButton
                  color="error"
                  onClick={(event) => {
                    setIndexOfSelected((prev) => prev - 1);
                    event?.stopPropagation();
                  }}
                  size="small"
                >
                  <ArrowBackIosIcon fontSize="inherit" />
                </IconButton>
              </Tooltip>
            )
          )}
          <Typography
            variant="subtitle1"
            style={{
              // cursor: "pointer",
              color: "#fff",
              backgroundColor: "#2196f3",
              flexGrow: 1,
            }}
            align="center"
          >
            <Stack spacing={0} sx={{ fontWeight: "bold", m: 0, paddingTop: "0.2em" }}>
              {nodeShow.namespace !== "/" && (
                <Tooltip title="namespace" placement="bottom" disableInteractive>
                  <Typography variant="subtitle2" align="center" style={{ overflowWrap: "anywhere" }}>
                    {nodeShow?.namespace}
                  </Typography>
                </Tooltip>
              )}
              <Box>
                {nodeShow.namespace !== "/"
                  ? nodeShow.name.replace(nodeShow.namespace, "").replace("/", "")
                  : nodeShow.name}
                <CopyButton value={nodeShow.name} fontSize={"inherit"} />
              </Box>
            </Stack>
          </Typography>
          {navCtx.selection.selectedNodes.length - 1 > indexOfSelected && (
            <Tooltip title={"Go to next selected node"} placement="bottom">
              <IconButton
                color="error"
                onClick={(event) => {
                  setIndexOfSelected((prev) => prev + 1);
                  event?.stopPropagation();
                }}
                size="small"
              >
                <ArrowForwardIosIcon fontSize="inherit" />
              </IconButton>
            </Tooltip>
          )}
        </Stack>
        <Box sx={{ height: "100%", overflow: "auto", marginTop: "0.3em" }}>
          <Stack direction="row" spacing={0.5}>
            <Tag
              color={nodeShow.status === RosNodeStatus.RUNNING ? "success" : "default"}
              title=""
              // title={`${RosNodeStatusInfo[nodeShow.status]}`}
              text={nodeShow.status}
              wrap
            />
          </Stack>
          {createDiagnostics}
          {createNodeDetailsInfo}
          {createTopicsView}
          {createServicesView}
          {createLaunchView}
        </Box>
      </Stack>
    );
  }, [
    nodeShow,
    updateTopics,
    updateServices,
    updateDiagnostics,
    showNodeInfo,
    showPublishers,
    showConnections,
    showSubscribers,
    showServices,
    showLaunchParameter,
    showDiagnosticHistory,
    lifecycle,
    // onTopicClick,    <= causes unnecessary rebuilds
    // onServiceClick,  <= causes unnecessary rebuilds
    rosCtx,
    logPaths,
    navCtx.history,
    navCtx.selection,
    isDarkMode,
    colorizeHosts,
  ]);

  return (
    <Box sx={{ backgroundColor: backgroundColor, width: "100%", height: "100%" }}>
      {navCtx.selection.selectedProviders.length > 0 ? (
        <Stack
          // spacing={1}
          key={navCtx.selection.selectedProviders[0]}
          sx={{ alignItems: "left", height: "100%" }}
        >
          {navCtx.selection.selectedProviders.length > 1 && (
            <Stack direction="row" sx={{ justifyContent: "center" }}>
              <Typography sx={{ color: "grey" }} variant="body2">
                selected: {navCtx.selection.selectedProviders.length}, displayed: 1
              </Typography>
            </Stack>
          )}
          <SystemInformationPanel providerId={navCtx.selection.selectedProviders[0]} />
        </Stack>
      ) : (
        nodeShow && createDetailsView
      )}

      {!nodeShow && (
        <Alert severity="info" style={{ minWidth: 0 }}>
          <AlertTitle>Please select a node or host</AlertTitle>
        </Alert>
      )}
    </Box>
  );
}
