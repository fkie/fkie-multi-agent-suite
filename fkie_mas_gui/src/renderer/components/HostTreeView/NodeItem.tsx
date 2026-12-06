import AutoDeleteIcon from "@mui/icons-material/AutoDelete";
import CircleIcon from "@mui/icons-material/Circle";
import CloseIcon from "@mui/icons-material/Close";
import DesktopAccessDisabledOutlinedIcon from "@mui/icons-material/DesktopAccessDisabledOutlined";
import DvrIcon from "@mui/icons-material/Dvr";
import DynamicFeedOutlinedIcon from "@mui/icons-material/DynamicFeedOutlined";
import FingerprintIcon from "@mui/icons-material/Fingerprint";
import NewReleasesTwoToneIcon from "@mui/icons-material/NewReleasesTwoTone";
import PlayArrowIcon from "@mui/icons-material/PlayArrow";
import PlaylistPlayIcon from "@mui/icons-material/PlaylistPlay";
import RefreshIcon from "@mui/icons-material/Refresh";
import ReportIcon from "@mui/icons-material/Report";
import ScheduleSendIcon from "@mui/icons-material/ScheduleSend";
import SettingsInputCompositeOutlinedIcon from "@mui/icons-material/SettingsInputCompositeOutlined";
import StopIcon from "@mui/icons-material/Stop";
import WarningIcon from "@mui/icons-material/Warning";
import { Badge, Box, IconButton, Menu, MenuItem, Stack, Tooltip, Typography } from "@mui/material";
import { blue, green, grey, orange, red, yellow } from "@mui/material/colors";
import { useTheme } from "@mui/material/styles";
import { treeItemClasses } from "@mui/x-tree-view";
import { useCallback, useEffect, useMemo, useState } from "react";
import { useCustomEventListener } from "react-custom-events";
import { FileIcon } from "react-file-icon";
import { emitFilterNodes, emitKillNodes, emitShowScreens } from "@/renderer/components/layout/events";
import { useLoggingContext } from "@/renderer/hooks/useLoggingContext";
import { useRosContext } from "@/renderer/hooks/useRosContext";
import { useSetting } from "@/renderer/hooks/useSetting";
import {
  DiagnosticLevel,
  getFileExtension,
  getFileName,
  LaunchCallService,
  LaunchNodeInfo,
  LifecycleState,
  RosNode,
  RosNodeStatus,
} from "@/renderer/models";
import { TEventNodeCmdState, TEventNodeDiagnostic, TEventNodeLifecycle } from "@/renderer/providers/events";
import { EVENT_NODE_CMD_STATE, EVENT_NODE_DIAGNOSTIC, EVENT_NODE_LIFECYCLE } from "@/renderer/providers/eventTypes";
import { nodeNameWithoutNamespace } from "@/renderer/utils";
import { InfoStateLevel, TTag } from "@/types";
import { TRosMessageStruct } from "@/types/TRosMessageStruct";
import { OverflowMenu } from "../UI";
import { colorFromHostname, getDiagnosticColor, getInfoStateColor, getTagColor } from "../UI/Colors";
import Tag from "../UI/Tag";
import StyledTreeItem from "./StyledTreeItem";

interface NodeItemProps {
  itemId: string;
  node: RosNode;
  namespacePart: string;
  onDoubleClick: (event: React.MouseEvent, id: string) => void;
  onMiddleClick: (event: React.MouseEvent, id: string) => void;
  onShowLoggersClick: (event: React.MouseEvent, itemId: string) => void;
}

export default function NodeItem(props: NodeItemProps): React.JSX.Element {
  const {
    itemId,
    node,
    namespacePart = "",
    onDoubleClick = (): void => {},
    onMiddleClick = (): void => {},
    onShowLoggersClick = (): void => {},
    ...other
  } = props;

  const rosCtx = useRosContext();
  const logCtx = useLoggingContext();
  const [labelText, setLabelText] = useState(nodeNameWithoutNamespace(node));
  const [lifecycle, setLifecycle] = useState<LifecycleState | undefined>();
  const [composableTag, setComposableTag] = useState<TTag | undefined>();
  const [sameIdTag, setSameIdTag] = useState<TTag | undefined>();
  const isDarkMode = useTheme().palette.mode === "dark";
  const [showLaunchFile] = useSetting<boolean>("showLaunchFileIndicatorForNodes");
  const [contextMenu, setContextMenu] = useState<{ mouseX: number; mouseY: number } | null>(null);
  const [diagnosticColor, setDiagnosticColor] = useState<string>(getDiagnosticColor(DiagnosticLevel.OK, isDarkMode));
  const [timerPeriod, setTimerPeriod] = useState<number[]>([]);
  const [sigKillTimeout, setSigKillTimeout] = useState<number[]>([]);
  const [associations, setAssociations] = useState<string[]>([]);
  const [requestingLifecycle, setRequestingLifecycle] = useState<boolean>(false);
  const [cmdState, setCmdState] = useState<"run" | "stop" | "kill" | "none">(node.cmdState);

  function getColorFromLifecycle(state: string, isDarkMode = false): string {
    switch (state) {
      case "unconfigured":
        return isDarkMode ? blue[600] : blue[500];
      case "inactive":
        return isDarkMode ? grey[600] : grey[400];
      case "active":
        return isDarkMode ? green[600] : green[500];
      case "finalized":
        return isDarkMode ? grey[700] : grey[900];
      default:
        return isDarkMode ? yellow[600] : yellow[500];
    }
  }

  const callLifecycleService: (node: RosNode, transitionId: number) => void = async (node, transitionId) => {
    const provider = rosCtx.getProviderById(node.providerId as string, true);
    await provider?.callService(
      new LaunchCallService(`${node.name}/change_state`, "lifecycle_msgs/srv/ChangeState", {
        type: "lifecycle_msgs/srv/ChangeState",
        name: "",
        useNow: false,
        def: [
          {
            name: "transition",
            useNow: false,
            def: [
              {
                name: "id",
                useNow: false,
                def: [],
                type: "uint8",
                is_array: false,
                value: `${transitionId}`,
              },
              { name: "label", useNow: false, def: [], type: "string", is_array: false },
            ],
            type: "lifecycle_msgs/Transition",
            is_array: false,
          },
        ],
        is_array: false,
      } as TRosMessageStruct)
    );
  };

  const getLifecycleMenuItems: (node: RosNode, lifecycle?: LifecycleState) => React.JSX.Element[] = useCallback(
    (node, lifecycle) => {
      // add menu to change the lifecycle state
      return (
        lifecycle?.available_transitions?.map((item) => {
          return (
            <MenuItem
              key={`context-menu-${item.label}`}
              sx={{ fontSize: "0.8em" }}
              onClick={async (): Promise<void> => {
                setContextMenu(null);
                callLifecycleService(node, item.id);
              }}
            >
              {item.label}
            </MenuItem>
          );
        }) || []
      );
    },
    []
  );

  const getNodeIcon: (
    node: RosNode,
    cmdState: "run" | "stop" | "kill" | "none",
    diagnosticColor: string,
    isDarkMode?: boolean,
    lifecycle?: LifecycleState,
    requestingLifecycle?: boolean
  ) => React.JSX.Element = useCallback(
    (node, cmdState, diagnosticColor, isDarkMode = false, lifecycle = undefined, requestingLifecycle = false) => {
      const infoColor = getInfoStateColor(InfoStateLevel.INFO, isDarkMode);
      if (cmdState === "run") {
        return <PlayArrowIcon style={{ marginRight: 0.5, width: 20, color: infoColor }} />;
      }
      if (cmdState === "stop") {
        return <StopIcon style={{ marginRight: 0.5, width: 20, color: infoColor }} />;
      }
      if (cmdState === "kill") {
        return <CloseIcon style={{ marginRight: 0.5, width: 20, color: infoColor }} />;
      }
      switch (node.status) {
        case RosNodeStatus.RUNNING: {
          const IconType = node.isLocal ? CircleIcon : ReportIcon;
          if (!lifecycle) {
            if (node.pid !== -1 || (node.screens || []).length > 0) {
              return <IconType style={{ marginRight: 0.5, width: 20, color: diagnosticColor }} />;
            }
            return (
              <Tooltip
                key={`tooltip-icon-${node.id}`}
                title={
                  <div>
                    <Typography sx={{ fontWeight: "bold", fontSize: "inherit" }}>
                      The process of the node was not found on the local host.
                    </Typography>
                    <Typography sx={{ fontSize: "inherit" }}>
                      There is no screen with the name of the node, nor was the ROS node started with the __node:=,
                      __ns:= parameter, nor is the GID of the node detected by mas-discovery.
                    </Typography>
                    <Typography sx={{ fontSize: "inherit" }}>
                      Note: no status checks for life cycle, composable node or other service calls are performed!
                    </Typography>
                  </div>
                }
                placement="left"
                disableInteractive
              >
                <IconType style={{ marginRight: 0.5, width: 20, color: diagnosticColor }} />
              </Tooltip>
            );
          }
          const colorBorder = getColorFromLifecycle(lifecycle.state, isDarkMode);
          const iconState = (
            <Tooltip
              key={`tooltip-icon-${node.id}`}
              title={`Lifecycle state: '${lifecycle.state}'`}
              placement="left"
              disableInteractive
            >
              <Box
                sx={{
                  position: "relative",
                  width: 20,
                  height: 20,
                  mr: 0.5,
                  display: "inline-flex",
                  alignItems: "center",
                  justifyContent: "center",
                  flexShrink: 0,
                }}
              >
                <Box
                  sx={{
                    position: "absolute",
                    inset: 0,
                    borderRadius: "50%",
                    boxSizing: "border-box",
                    border: "3px solid",
                    borderColor: requestingLifecycle
                      ? `${colorBorder} ${colorBorder} transparent ${colorBorder}`
                      : colorBorder,
                    animation: requestingLifecycle ? "spin 0.9s linear infinite" : "none",
                    "@keyframes spin": {
                      from: { transform: "rotate(0deg)" },
                      to: { transform: "rotate(360deg)" },
                    },
                  }}
                />
                <IconType
                  sx={{
                    width: 14,
                    height: 14,
                    color: diagnosticColor,
                    zIndex: 1,
                  }}
                />
              </Box>
            </Tooltip>
          );
          // add menu to change the lifecycle state
          return (
            <OverflowMenu
              icon={iconState}
              options={[
                ...(lifecycle.available_transitions?.map((item) => {
                  return {
                    name: item.label,
                    key: item.label,
                    onClick: async (): Promise<void> => {
                      callLifecycleService(node, item.id);
                    },
                  };
                }) || []),
                {
                  name: (
                    <Stack direction="row" spacing={0.5} sx={{ alignItems: "center" }}>
                      <RefreshIcon fontSize="inherit" />
                      <Typography sx={{ fontSize: "inherit" }}>refresh</Typography>
                    </Stack>
                  ),
                  key: "refresh",
                  onClick: async (): Promise<void> => {
                    if (requestingLifecycle) {
                      const err = `Lifecycle update is running for ${node.name}`;
                      logCtx.warn(err, "", err);
                      return;
                    }
                    const provider = rosCtx.getProviderById(node.providerId as string, true);
                    if (provider) setRequestingLifecycle(true);
                    const result = await provider?.updateLifecycle(node.id);
                    if (!result?.result) {
                      const err = `Lifecycle update for ${node.name} failed`;
                      logCtx.error(err, result?.message || "", err);
                      setRequestingLifecycle(false);
                    }
                  },
                },
              ]}
              id={`lifecycle-menu-${node.id}`}
            />
          );
        }

        case RosNodeStatus.DEAD: {
          const color = isDarkMode ? orange[600] : orange[400];
          return <WarningIcon style={{ marginRight: 0.5, width: 20, color: color }} />;
        }

        case RosNodeStatus.NOT_MONITORED: {
          const color = isDarkMode ? blue[700] : blue[500];
          return <ReportIcon style={{ marginRight: 0.5, width: 20, color: color }} />;
        }

        case RosNodeStatus.ONLY_SCREEN: {
          const color = isDarkMode ? green[600] : green[500];
          return (
            <Tooltip
              key={`tooltip-icon-${node.id}`}
              title={"Only screen, no ROS data available for this process"}
              placement="left"
              disableInteractive
            >
              <DvrIcon style={{ marginRight: 0.5, width: 20, color: color }} />
            </Tooltip>
          );
        }

        case RosNodeStatus.INACTIVE: {
          if ((node.screens || []).length === 1) {
            const color = isDarkMode ? green[600] : green[500];
            return <DvrIcon style={{ marginRight: 0.5, width: 20, color: color }} />;
          }
          const color = isDarkMode ? grey[600] : grey[500];
          let icon = <CircleIcon style={{ marginRight: 0.5, width: 20, color: color }} />;
          for (const launchInfo of node.launchInfo.values()) {
            if (launchInfo.cmd?.includes("ros2 run")) {
              icon = (
                <Tooltip
                  key={`icon-${node.id}`}
                  title={`Executable '${launchInfo.executable}' or package not found`}
                  placement="left"
                  disableInteractive
                >
                  <NewReleasesTwoToneIcon style={{ marginRight: 0.5, width: 20, color: color }} />
                </Tooltip>
              );
            }
          }

          return icon;
        }

        default: {
          const color = isDarkMode ? red[600] : red[500];
          return <CircleIcon style={{ marginRight: 0.5, width: 20, color: color }} />;
        }
      }
    },
    []
  );

  const fromTag: (tag: TTag) => React.JSX.Element = (tag) => {
    return (
      <Tooltip
        key={tag.id}
        title={`${tag.tooltip}`}
        placement="left"
        disableInteractive
        onClick={(event) => {
          if (tag.onClick) tag.onClick(event);
        }}
      >
        {typeof tag.data === "string" ? (
          <div>
            <Tag text={tag.data} color={tag.color} />
          </div>
        ) : (
          tag.data && <tag.data style={{ fontSize: "inherit", color: tag.color }} />
        )}
      </Tooltip>
    );
  };

  useCustomEventListener(EVENT_NODE_DIAGNOSTIC, (data: TEventNodeDiagnostic) => {
    if (data.node.name === node.name) {
      setDiagnosticColor(node.diagnostic?.getColor(isDarkMode) || getDiagnosticColor(DiagnosticLevel.OK, isDarkMode));
    }
  });

  useCustomEventListener(EVENT_NODE_LIFECYCLE, (data: TEventNodeLifecycle) => {
    if (data.lifecycle.id === node.id && data.provider.id === node.providerId) {
      const info = `Lifecycle for ${node.name} updated`;
      logCtx.info(info, JSON.stringify(data.lifecycle), info);
      setRequestingLifecycle(false);
      setLifecycle(data.lifecycle);
    }
  });

  useCustomEventListener(EVENT_NODE_CMD_STATE, (data: TEventNodeCmdState) => {
    if (data.provider.id !== node.providerId) return;
    if (data.node.name !== node.name) return;
    setCmdState(data.state);
  });

  // useCustomEventListener(EVENT_NODE_COMPOSABLE, (data: TEventNodeComposable) => {
  //   if (data.provider.id === node.providerId && data.composable.containerName) {
  //     if (data.composable.nodeId === node.id) {
  //       setComposableTag({
  //         id: "Manager",
  //         data: "Manager",
  //         color: getTagColor(data.composable.containerName),
  //         tooltip: "Manager of a composable nodes",
  //       } as TTag);
  //     } else if (data.composable.nodes.includes(node.name)) {
  //       setComposableTag({
  //         id: "Nodelet",
  //         data: "Nodelet",
  //         color: getTagColor(data.composable.containerName),
  //         tooltip: `Composable node, container: ${data.composable.containerName}`,
  //       } as TTag);
  //     }
  //   }
  // });

  useEffect(() => {
    const provider = rosCtx.getProviderById(node.providerId as string, true);
    setLifecycle(provider?.getLifecycleForNode(node.id));

    setLabelText(nodeNameWithoutNamespace(node));
    setTimerPeriod(
      node.launchInfo?.values().reduce((list: number[], li: LaunchNodeInfo) => {
        if (li.timer_period && li.timer_period > 0) {
          list.push(li.timer_period);
        }
        return list;
      }, [])
    );
    setSigKillTimeout(
      node.launchInfo?.values().reduce((list: number[], li: LaunchNodeInfo) => {
        if (li.sigkill_timeout && li.sigkill_timeout > 0) {
          list.push(li.sigkill_timeout);
        }
        return list;
      }, [])
    );
    // set composition node tag, in case no launch info is available
    const ci = provider?.getComposableForNode(node.id, node.name);
    if (ci?.containerName === node.name) {
      setComposableTag({
        id: "Manager",
        data: "Manager",
        color: getTagColor(ci.containerName),
        tooltip: "Manager of a composable nodes",
      } as TTag);
    } else if (ci) {
      setComposableTag({
        id: "Nodelet",
        data: "Nodelet",
        color: getTagColor(ci.containerName),
        tooltip: `Composable node, container: ${ci.containerName}`,
      } as TTag);
    }
    // create composition tag from launch file
    for (const launchInfo of node.launchInfo.values()) {
      if (launchInfo.composable_container) {
        if (launchInfo.composable_container === launchInfo.node_name) {
          setComposableTag({
            id: "Manager",
            data: "Manager",
            color: getTagColor(launchInfo.composable_container),
            tooltip: "Manager of a composable nodes",
          } as TTag);
        } else {
          setComposableTag({
            id: "Nodelet",
            data: "Nodelet",
            color: getTagColor(launchInfo.composable_container),
            tooltip: `Composable node, container: ${launchInfo.composable_container}`,
          } as TTag);
        }
      }
    }

    // create sameId tag
    if (provider) {
      // mark nodes with same GUID
      if (node.guid && provider.sameIdDict[node.guid]?.length > 1) {
        setSameIdTag({
          id: node.guid,
          data: FingerprintIcon,
          color: colorFromHostname(node.guid),
          tooltip: `Nodes with same id ${node.guid}`,
          onClick: (event: React.MouseEvent) => {
            emitFilterNodes({ id: node.guid || "" });
            event?.stopPropagation();
          },
        } as TTag);
      }
    }

    // create association count
    const associatedNodeNames = getAssociatedNodeNames(node);
    setAssociations(associatedNodeNames);
    setCmdState(node.cmdState);
  }, [node]);

  /** Returns all associated node names recursively (max depth 10), excluding the start node */
  const getAssociatedNodeNames: (startNode: RosNode) => string[] = useCallback(
    (startNode) => {
      const provider = rosCtx.getProviderById(startNode.providerId);
      if (!provider) return [];
      return provider.getAssociatedNodes(startNode).map((node) => node.name);
    },
    [rosCtx]
  );

  const nodeIcon = useMemo(
    () => getNodeIcon(node, cmdState, diagnosticColor, isDarkMode, lifecycle, requestingLifecycle),
    [node, cmdState, isDarkMode, lifecycle, diagnosticColor, requestingLifecycle]
  );

  const createNode = useMemo(() => {
    return (
      <StyledTreeItem
        itemId={itemId}
        // onDoubleClick={(event) => onDoubleClick(event, labelText, itemId)}
        sx={{
          [`& .${treeItemClasses.content}`]: {
            paddingLeft: "8px",
          },
        }}
        // onClick={onClick}
        onDoubleClick={(event) => {
          if (onDoubleClick) {
            onDoubleClick(event, itemId);
            event.stopPropagation();
          }
        }}
        onMouseDown={(event) => {
          if (event.button === 1) {
            if (onMiddleClick) {
              onMiddleClick(event, itemId);
              event.stopPropagation();
            }
          }
        }}
        label={
          <Stack
            direction="row"
            sx={{ display: "flex", alignItems: "center", justifyItems: "center", paddingLeft: 0.0 }}
          >
            <Stack
              direction="row"
              sx={{ flexGrow: 1, alignItems: "center" }}
              onContextMenu={(event) => {
                event.preventDefault();
                setContextMenu(
                  contextMenu === null
                    ? {
                        mouseX: event.clientX + 2,
                        mouseY: event.clientY - 6,
                      }
                    : null
                );
              }}
            >
              {nodeIcon}
              {(node.screens || []).length > 1 && (
                <OverflowMenu
                  icon={
                    node.status === RosNodeStatus.RUNNING ? (
                      <Tooltip
                        title={
                          <Box sx={{ maxWidth: 480 }}>
                            <Typography variant="subtitle2" sx={{ fontWeight: 700, mb: 0.5 }}>
                              Multiple Screens
                            </Typography>
                            <Typography variant="body2" sx={{ mb: 1 }}>
                              More than one screen was found for this node. This can happen when nodes do not shut down
                              on the SIGTERM signal. This is especially common with Python nodes: the SIGTERM handler
                              has to be installed <em>before</em> rclpy.init(), so that rclpy chains into it and
                              additionally wakes up the wait set (otherwise the Python handler would only run after
                              rcl_wait() returns).
                            </Typography>
                            <Box
                              component="pre"
                              sx={{
                                m: 0,
                                mb: 1,
                                p: 1,
                                borderRadius: 1,
                                bgcolor: "rgba(0, 0, 0, 0.4)",
                                fontFamily: "monospace",
                                fontSize: "0.75rem",
                                whiteSpace: "pre",
                                overflowX: "auto",
                              }}
                            >
                              {`def _sigterm_handler(signum, frame):
    raise KeyboardInterrupt

signal.signal(signal.SIGTERM, _sigterm_handler)
rclpy.init()`}
                            </Box>
                            <Typography variant="body2" sx={{ mb: 0.5 }}>
                              Alternatively, add the following parameter to the node configuration to force a kill after
                              the given timeout (in milliseconds):
                            </Typography>
                            <Box
                              component="pre"
                              sx={{
                                m: 0,
                                p: 1,
                                borderRadius: 1,
                                bgcolor: "rgba(0, 0, 0, 0.4)",
                                fontFamily: "monospace",
                                fontSize: "0.75rem",
                                whiteSpace: "pre",
                                overflowX: "auto",
                              }}
                            >
                              {`<param name="mas/kill_on_stop" value="300" />`}
                            </Box>
                          </Box>
                        }
                        slotProps={{ tooltip: { sx: { maxWidth: "none" } } }}
                      >
                        <DynamicFeedOutlinedIcon sx={{ color: "warning", fontSize: "inherit" }} />
                      </Tooltip>
                    ) : (
                      <Tooltip title="Ghost Screens" disableInteractive>
                        <DynamicFeedOutlinedIcon sx={{ color: "warning", fontSize: "inherit" }} />
                      </Tooltip>
                    )
                  }
                  options={[
                    {
                      name: "Show screens",
                      key: "show-screens",
                      onClick: async (): Promise<void> => {
                        emitShowScreens({ nodes: [node] });
                      },
                    },
                    {
                      name: "Kill screens",
                      key: "kill-screens",
                      onClick: async (): Promise<void> => {
                        emitKillNodes({ nodes: [node] });
                      },
                    },
                  ]}
                  id={`multiple-screens-menu-${node.id}`}
                />
              )}
              {/* {node.status === RosNodeStatus.RUNNING && (node.screens || []).length > 1 && (
                <Tooltip title="Multiple Screens" placement="left">
                  <DynamicFeedOutlinedIcon color="warning" style={{ fontSize: "inherit" }} />
                </Tooltip>
              )}
              {node.status !== RosNodeStatus.RUNNING && (node.screens || []).length > 1 && (
                <Tooltip title="Ghost Screens" placement="left">
                  <DynamicFeedOutlinedIcon color="warning" style={{ fontSize: "inherit" }} />
                </Tooltip>
              )} */}
              <Stack direction="row" sx={{ userSelect: "none", paddingLeft: 0.5, alignItems: "center" }}>
                <Typography variant="body2" sx={{ fontSize: "inherit", userSelect: "none" }}>
                  {namespacePart}
                </Typography>
                <Typography variant="body2" sx={{ fontSize: "inherit", fontWeight: "bold", userSelect: "none" }}>
                  {labelText}
                </Typography>
                {node.countSameName > 1 && (
                  <Tooltip
                    title={`${node.countSameName} nodes with the same name have been defined. Only the first node will be started on play!`}
                    placement="top"
                    disableInteractive
                  >
                    <Badge
                      badgeContent={node.countSameName}
                      style={{
                        color: "error",
                        left: 15,
                      }}
                    />
                  </Tooltip>
                )}
              </Stack>
            </Stack>
            <Stack
              direction="row"
              sx={{ display: "flex", alignItems: "center", justifyItems: "center", paddingLeft: 0.0 }}
            >
              {associations.length > 0 && (
                <Tooltip
                  title={
                    <>
                      <Typography variant="body2">Associations [{associations.length}]:</Typography>
                      {associations.map((association) => {
                        return (
                          <Typography key={`association-${association}`} variant="body2">
                            {" "}
                            - {association}
                          </Typography>
                        );
                      })}
                    </>
                  }
                  disableInteractive
                >
                  <PlaylistPlayIcon>{associations}</PlaylistPlayIcon>
                </Tooltip>
              )}
              {composableTag && fromTag(composableTag)}
              {sameIdTag && fromTag(sameIdTag)}
              {node.tags.map((tag: TTag) => (
                <Tooltip
                  key={tag.id}
                  title={`${tag.tooltip}`}
                  placement="left"
                  disableInteractive
                  onClick={(event) => {
                    if (tag.onClick) {
                      tag.onClick(event);
                    }
                  }}
                >
                  {typeof tag.data === "string" ? (
                    <div>
                      <Tag text={tag.data} color={tag.color} />
                    </div>
                  ) : (
                    tag.data && <tag.data style={{ fontSize: "inherit", color: tag.color }} />
                  )}
                </Tooltip>
              ))}
              {node.getRosLoggersCount() > 0 && (
                <Tooltip title="User changed logging level" placement="left">
                  <IconButton
                    size="small"
                    onClick={(event) => {
                      if (onShowLoggersClick) {
                        onShowLoggersClick(event, itemId);
                      }
                    }}
                  >
                    <SettingsInputCompositeOutlinedIcon style={{ fontSize: "inherit", rotate: "90deg" }} />
                  </IconButton>
                </Tooltip>
              )}
              {node.status !== RosNodeStatus.RUNNING && timerPeriod.length > 0 && (
                <Tooltip
                  title={`Delayed start due to configuration ${JSON.stringify(timerPeriod)} sec`}
                  placement="left"
                >
                  <ScheduleSendIcon sx={{ color: "warning", fontSize: "inherit" }} />
                </Tooltip>
              )}
              {(node.status === RosNodeStatus.RUNNING || node.status === RosNodeStatus.ONLY_SCREEN) &&
                sigKillTimeout.length > 0 && (
                  <Tooltip
                    title={`sigkill timeout after stop command ${JSON.stringify(sigKillTimeout)} ms`}
                    placement="left"
                  >
                    <AutoDeleteIcon sx={{ color: "warning", fontSize: "inherit" }} />
                  </Tooltip>
                )}
              {node.status === RosNodeStatus.RUNNING && (node.screens || []).length < 1 && (
                <Tooltip title="No Screens" placement="left">
                  <DesktopAccessDisabledOutlinedIcon sx={{ fontSize: "inherit" }} />
                </Tooltip>
              )}
              {showLaunchFile &&
                node.launchInfo.size > 1 &&
                [...node.launchInfo.values()].map((launchInfo) => {
                  const fileExtension = getFileExtension(launchInfo.launch_name as string);
                  const color = colorFromHostname(launchInfo.launch_name || "");
                  return (
                    <Tooltip
                      key={launchInfo.launch_name}
                      title={
                        <Stack sx={{ padding: 0, margin: 0 }}>
                          <Typography sx={{ fontWeight: "bold", fontSize: "inherit" }}>
                            {getFileName(launchInfo.launch_name || "")}
                          </Typography>
                          <Typography sx={{ fontWeight: "bold", fontSize: "inherit" }}>Path:</Typography>
                          <div>{launchInfo.launch_name}</div>
                          {launchInfo.launch_name?.localeCompare(launchInfo.file_name || "") !== 0 && (
                            <Stack>
                              <Typography sx={{ fontWeight: "bold", fontSize: "inherit" }}>
                                node within the included file:
                              </Typography>
                              <div>{launchInfo.file_name}</div>
                            </Stack>
                          )}
                        </Stack>
                      }
                      placement="left"
                    >
                      <Box sx={{ ml: "0.5em", width: 15, height: 18 }}>
                        <FileIcon
                          extension={fileExtension}
                          labelUppercase
                          {...{
                            color: grey[300],
                            labelColor: color,
                            type: fileExtension === "py" ? "code" : "settings",
                          }}
                        />
                      </Box>
                    </Tooltip>
                  );
                })}
              {showLaunchFile && node.launchInfo.size === 0 && !node.system_node && (
                <Tooltip title="There is no launch file available to restart the node." placement="left">
                  <Box sx={{ ml: "0.5em", width: 15, height: 18 }}>
                    <FileIcon
                      labelUppercase
                      {...{
                        color: red[300],
                        labelColor: "red",
                        type: "settings",
                      }}
                    />
                  </Box>
                </Tooltip>
              )}
            </Stack>
            <Menu
              open={contextMenu != null}
              onClose={() => setContextMenu(null)}
              anchorReference="anchorPosition"
              anchorPosition={contextMenu != null ? { top: contextMenu.mouseY, left: contextMenu.mouseX } : undefined}
            >
              {getLifecycleMenuItems(node, lifecycle)}
            </Menu>
          </Stack>
        }
        {...other}
      />
    );
  }, [
    itemId,
    contextMenu,
    showLaunchFile,
    node,
    sigKillTimeout,
    lifecycle,
    timerPeriod,
    nodeIcon,
    isDarkMode,
    composableTag,
    onDoubleClick,
    onMiddleClick,
    labelText,
    associations,
    sameIdTag,
    namespacePart,
    onShowLoggersClick,
  ]);

  return createNode;
}
