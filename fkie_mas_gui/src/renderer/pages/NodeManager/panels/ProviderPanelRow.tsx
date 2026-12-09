import CheckIcon from "@mui/icons-material/Check";
import DeleteOutlineOutlinedIcon from "@mui/icons-material/DeleteOutlineOutlined";
import DeveloperBoardIcon from "@mui/icons-material/DeveloperBoard";
import HighlightOffIcon from "@mui/icons-material/HighlightOff";
import JoinFullIcon from "@mui/icons-material/JoinFull";
import MemoryIcon from "@mui/icons-material/Memory";
import NetworkCheckIcon from "@mui/icons-material/NetworkCheck";
import StorageIcon from "@mui/icons-material/Storage";
import TextSnippetOutlinedIcon from "@mui/icons-material/TextSnippetOutlined";
import UpgradeIcon from "@mui/icons-material/Upgrade";
import VerticalAlignBottomIcon from "@mui/icons-material/VerticalAlignBottom";
import WarningAmberIcon from "@mui/icons-material/WarningAmber";
import {
  Button,
  CircularProgress,
  IconButton,
  LinearProgress,
  Link,
  Stack,
  TableCell,
  TableRow,
  Tooltip,
  Typography,
} from "@mui/material";
import { useDebounceCallback } from "@react-hook/debounce";
import { useCallback, useEffect, useMemo, useReducer, useState } from "react";
import { useCustomEventListener } from "react-custom-events";
import semver from "semver";
import { LAYOUT_TABS } from "@/renderer/components/layout";
import { useAutoUpdateContext } from "@/renderer/context/AutoUpdateContext";
import { useNavigationContext } from "@/renderer/hooks/useNavigationContext";
import { useRosContext } from "@/renderer/hooks/useRosContext";
import { useSetting } from "@/renderer/hooks/useSetting";
import { useSettingsContext } from "@/renderer/hooks/useSettingsContext";
import { useUpdateRunAs } from "@/renderer/hooks/useUpdateRunAs";
import { RosNode } from "@/renderer/models";
import { ConnectionState, Provider } from "@/renderer/providers";
import {
  EventProviderActivity,
  EventProviderDelay,
  EventProviderState,
  EventProviderWarnings,
  TEventDiagnostics,
} from "@/renderer/providers/events";
import {
  EVENT_PROVIDER_ACTIVITY,
  EVENT_PROVIDER_DELAY,
  EVENT_PROVIDER_STATE,
  EVENT_PROVIDER_WARNINGS,
  EVENT_SYSTEM_DIAGNOSTICS,
} from "@/renderer/providers/eventTypes";
import { CmdTypes } from "@/types";
import { emitSelectTab } from "../../../components/layout/events";
import { EMenuProvider } from "./OverflowMenuProvider";

type TDiagValue = { key: string; value: string };
type TDiagStatus = {
  level: number;
  name: string;
  message: string;
  hardware_id: string;
  values: TDiagValue[];
};

function diagValue(status: TDiagStatus, key: string): string | undefined {
  return status.values?.find((v) => v.key === key)?.value;
}

/** Convert diagnostic values into a usage percentage, if possible */
function diagUsagePercent(status: TDiagStatus): number | undefined {
  const free = diagValue(status, "Free [%]");
  if (free !== undefined) return 100.0 - Number.parseFloat(free);
  const max = diagValue(status, "Max [%]");
  if (max !== undefined) return Number.parseFloat(max);
  const avg = diagValue(status, "Avg [%]");
  if (avg !== undefined) return Number.parseFloat(avg);
  return undefined;
}

function diagIcon(status: TDiagStatus, color: string): React.JSX.Element {
  const name = (status.name || "").toLowerCase();
  const sx = { fontSize: "inherit", color: color };
  if (name.includes("cpu")) return <DeveloperBoardIcon sx={sx} />;
  if (name.includes("memory")) return <MemoryIcon sx={sx} />;
  if (name.includes("hdd") || name.includes("disk")) return <StorageIcon sx={sx} />;
  return <NetworkCheckIcon sx={sx} />;
}

function getDelayColor(delay: number): string {
  if (delay < 0.1) {
    return "green";
  }
  if (delay < 0.5) {
    return "orange";
  }
  return "red";
}

function formatDelay(delay: number): string {
  const dp = delay > 0 ? delay : delay * -1.0;
  if (dp < 0.001) {
    return `${(dp * 1000.0).toFixed(1)}ms`;
  }
  if (dp < 0.5) {
    return `${(dp * 1000.0).toFixed(0)}ms`;
  }
  return `${dp.toFixed(0)}s`;
}

function getDiagnosticColor(status: TDiagStatus): string {
  if (status.level >= 3) return "grey";
  if (status.level >= 2) return "red";
  if (status.level === 1) return "orange";
  return "green";
}

interface ProviderPanelRowProps {
  provider: Provider;
}

export default function ProviderPanelRow(props: ProviderPanelRowProps): React.JSX.Element {
  const { provider } = props;
  const auCtx = useAutoUpdateContext();
  const rosCtx = useRosContext();
  const navCtx = useNavigationContext();
  const settingsCtx = useSettingsContext();
  const [providersActivity, setProvidersActivity] = useState(false);
  const [updated, forceUpdate] = useReducer((x) => x + 1, 0);
  const [colorizeHosts] = useSetting<boolean>("colorizeHosts");
  const [dedicatedTabsFor] = useSetting<string>("dedicatedTabsFor");
  const [systemDiagnostics, setSystemDiagnostics] = useState<TDiagStatus[]>([]);
  const { runAsUser } = useUpdateRunAs();

  // periodically request diagnostics from the provider
  useEffect(() => {
    const requestDiagnostics = (): void => {
      if (provider.isAvailable()) {
        provider.updateSystemDiagnostics(null);
      }
    };
    requestDiagnostics();
    // const timer = setInterval(requestDiagnostics, DIAGNOSTICS_UPDATE_PERIOD);
    // return () => clearInterval(timer);
  }, [provider]);

  const closeProviderHandler = useCallback(
    async (providerId: string) => {
      const provider = rosCtx.getProviderById(providerId);
      if (provider) {
        provider.close();
      }
    },
    [rosCtx]
  );

  const showDaemonLog = useCallback(async (provider: Provider): Promise<void> => {
    await window.commandExecutor?.execTerminal(
      provider.isLocalHost ? null : { host: provider.host() },
      "'show daemon log'",
      `ros2 run fkie_mas_daemon mas-remote-node.py --show_ros_log /mas/_daemon_${provider.connection.domainId}_{HOST}`
    );
  }, []);

  const handleJoinProvider = useCallback(
    async (provider: Provider): Promise<void> => {
      await rosCtx.connectToProvider(provider);
    },
    [rosCtx]
  );

  const debouncedCallbackUpdateDelay = useDebounceCallback(() => {
    forceUpdate();
  }, 1000);

  useCustomEventListener(EVENT_PROVIDER_ACTIVITY, (data: EventProviderActivity) => {
    if (data.provider.id === provider.id) {
      setProvidersActivity(data.active);
    }
  });

  useCustomEventListener(EVENT_PROVIDER_DELAY, (data: EventProviderDelay) => {
    if (data.provider.id === provider.id) {
      debouncedCallbackUpdateDelay();
    }
  });

  useCustomEventListener(EVENT_PROVIDER_WARNINGS, (data: EventProviderWarnings) => {
    if (data.provider.id === provider.id) {
      forceUpdate();
    }
  });

  useCustomEventListener(EVENT_PROVIDER_STATE, (data: EventProviderState) => {
    if (data.provider.id === provider.id) {
      forceUpdate();
    }
  });

  useCustomEventListener(EVENT_SYSTEM_DIAGNOSTICS, (data: TEventDiagnostics) => {
    if (data.provider.id === provider.id) {
      const status = (data.diagnostics?.status || []) as unknown as TDiagStatus[];
      setSystemDiagnostics(status);
      forceUpdate();
    }
  });

  const onProviderMenuClick = useCallback(
    async (actionType: EMenuProvider, provider: Provider): Promise<void> => {
      if (actionType === EMenuProvider.INFO) {
        const nodes = Array.from(rosCtx.nodeMap)
          .filter((value: [string, RosNode]) => {
            return value[0].startsWith(provider.id);
          })
          .map((value) => {
            return value[0];
          });
        navCtx.setSelected("provider-panel", [provider.id, ...nodes], true);
        if (dedicatedTabsFor === "HOSTS") {
          emitSelectTab({ tabId: `${LAYOUT_TABS.DOMAIN}-${provider.id}` });
          emitSelectTab({ tabId: `${LAYOUT_TABS.NODES}-${provider.id}` });
        } else {
          emitSelectTab({ tabId: `${LAYOUT_TABS.DOMAIN}-${provider.connection.domainId}` });
          emitSelectTab({ tabId: `${LAYOUT_TABS.NODES}-${provider.connection.domainId}` });
        }
        return;
      }
      if (actionType === EMenuProvider.DELETE) {
        // rosCtx.removeProvider(providerId);
      }
    },
    [rosCtx.nodeMap, dedicatedTabsFor, navCtx.setSelected]
  );

  const generateDiagnosticsView = useCallback((): React.JSX.Element | null => {
    if (!provider.isAvailable() || systemDiagnostics.length === 0) return null;
    const criticalDiagnostics = systemDiagnostics.filter((status) => getDiagnosticColor(status) !== "green");
    return (
      <Stack direction="row" spacing="0.1em" sx={{ alignItems: "center" }}>
        {criticalDiagnostics.map((status) => {
          const color = getDiagnosticColor(status);
          const usage = diagUsagePercent(status);
          return (
            <Tooltip
              key={status.name}
              placement="bottom"
              disableInteractive
              title={
                <div>
                  <Typography sx={{ fontWeight: "bold", fontSize: "inherit" }}>
                    {status.name}
                    {usage !== undefined && !Number.isNaN(usage) ? `: ${usage.toFixed(1)}%` : ""}
                  </Typography>
                  <Typography sx={{ fontSize: "inherit" }}>{status.message}</Typography>
                  {status.values?.map((item) => (
                    <Stack key={item.key} direction="row" spacing="0.2em">
                      <Typography sx={{ fontSize: "inherit", fontWeight: "bold" }}>{item.key}:</Typography>
                      <Typography sx={{ fontSize: "inherit" }}>{item.value}</Typography>
                    </Stack>
                  ))}
                </div>
              }
            >
              <IconButton
                size="small"
                onClick={() => {
                  onProviderMenuClick(EMenuProvider.INFO, provider);
                }}
              >
                {diagIcon(status, color)}
              </IconButton>
            </Tooltip>
          );
        })}
      </Stack>
    );
  }, [provider, systemDiagnostics, onProviderMenuClick]);

  const generateStatusView = useCallback(
    (provider: Provider): React.JSX.Element => {
      switch (provider.connectionState) {
        case ConnectionState.STATES.SERVER_CONNECTED:
        case ConnectionState.STATES.SUBSCRIPTIONS_REGISTERED:
        case ConnectionState.STATES.CONNECTING:
          setTimeout(() => {
            forceUpdate();
          }, 3000);
          return (
            <Stack direction="row" spacing="0.5em" sx={{ alignItems: "center", paddingRight: "0.5em" }}>
              <Tooltip title="Connecting" placement="bottom" disableInteractive>
                <span style={{ color: "blue" }}>connecting</span>
              </Tooltip>

              <CircularProgress size="1em" />
              <Tooltip title="cancel" placement="bottom" disableInteractive>
                <IconButton
                  onClick={() => {
                    closeProviderHandler(provider.id);
                  }}
                  size="small"
                >
                  <HighlightOffIcon fontSize="inherit" />
                </IconButton>
              </Tooltip>
            </Stack>
          );
        case ConnectionState.STATES.STARTING:
          setTimeout(() => {
            forceUpdate();
          }, 3000);
          return (
            <Stack direction="row" spacing="0.5em" sx={{ alignItems: "center", paddingRight: "0.5em" }}>
              <div style={{ color: "blue" }}>{provider.connectionState}</div>
              <CircularProgress size="1em" />
            </Stack>
          );
        case ConnectionState.STATES.CONNECTED:
          return (
            <Stack direction="row" sx={{ alignItems: "center" }}>
              {/* <div style={{ color: 'green' }}>{provider.connectionState}</div> */}
              <CheckIcon style={{ color: "green", fontSize: "0.6em" }} />

              <Tooltip title="Disconnect" placement="bottom" disableInteractive>
                <IconButton
                  onClick={() => {
                    closeProviderHandler(provider.id);
                  }}
                  size="small"
                >
                  <HighlightOffIcon fontSize="inherit" />
                </IconButton>
              </Tooltip>
            </Stack>
          );
        case ConnectionState.STATES.AUTHZ:
          return (
            <Stack direction="row" sx={{ alignItems: "center" }}>
              <Tooltip title={`Can't access remote host! Wrong SSH credentials?`} placement="bottom" disableInteractive>
                <Button
                  color="error"
                  style={{ textTransform: "none" }}
                  onClick={() => {
                    // TODO: add information panel how to configure SSH
                  }}
                  variant="text"
                  size="small"
                >
                  <Typography noWrap variant="body2">
                    {provider.connectionState}
                  </Typography>
                </Button>
              </Tooltip>
              {/* <Tooltip title="Start daemon" placement="bottom" disableInteractive>
              <IconButton
                sx={{ color: "default" }}
                onClick={() => {
                  handleStartProvider(provider);
                }}
              >
                <PlayCircleOutlineIcon fontSize="inherit" />
              </IconButton>
            </Tooltip> */}
            </Stack>
          );
        case ConnectionState.STATES.LOST:
        case ConnectionState.STATES.UNSUPPORTED:
        case ConnectionState.STATES.UNREACHABLE:
        case ConnectionState.STATES.ERRORED: {
          return (
            <Stack direction="row" sx={{ alignItems: "center", justifyContent: "center" }}>
              {window.commandExecutor && rosCtx.rosInfo?.version === "2" && (
                <Tooltip title="Show daemon log" placement="bottom" disableInteractive>
                  <IconButton
                    color="default"
                    onClick={() => {
                      showDaemonLog(provider);
                    }}
                  >
                    <TextSnippetOutlinedIcon fontSize="inherit" />
                  </IconButton>
                </Tooltip>
              )}

              <Tooltip title="Join to running daemon" placement="bottom" disableInteractive>
                <IconButton
                  color="default"
                  onClick={() => {
                    handleJoinProvider(provider);
                  }}
                >
                  <JoinFullIcon fontSize="inherit" />
                </IconButton>
              </Tooltip>
            </Stack>
          );
        }
        default:
          return (
            <Stack direction="row" sx={{ alignItems: "center" }}>
              <div style={{ color: "grey" }}>{provider.connectionState}</div>
              {window.commandExecutor && rosCtx.rosInfo?.version === "2" && (
                <Tooltip title="Show daemon log" placement="bottom" disableInteractive>
                  <IconButton
                    color="default"
                    onClick={() => {
                      showDaemonLog(provider);
                    }}
                  >
                    <TextSnippetOutlinedIcon fontSize="inherit" />
                  </IconButton>
                </Tooltip>
              )}
              <Tooltip title="Join to running daemon" placement="bottom" disableInteractive>
                <IconButton
                  color="default"
                  onClick={() => {
                    handleJoinProvider(provider);
                  }}
                >
                  <JoinFullIcon sx={{ fontSize: "inherit" }} />
                </IconButton>
              </Tooltip>
            </Stack>
          );
      }
    },
    [closeProviderHandler, handleJoinProvider, rosCtx.rosInfo, showDaemonLog]
  );

  const generateWarningsView = useCallback(
    (provider: Provider): React.JSX.Element | null => {
      if (!provider.warnings) return null;
      const warnings = provider.warnings.filter((group) => (group.warnings || []).length > 0);
      if (warnings.length > 0) {
        return (
          <Tooltip
            title={`Provider reports warning for ${warnings.map((item) => item.id)}`}
            placement="bottom"
            disableInteractive
          >
            <IconButton
              sx={{ color: "default" }}
              onClick={() => {
                onProviderMenuClick(EMenuProvider.INFO, provider);
              }}
            >
              <WarningAmberIcon sx={{ color: "warning", fontSize: "inherit" }} />
            </IconButton>
          </Tooltip>
        );
      }
      return null;
    },
    [onProviderMenuClick]
  );

  const getHostStyle = useCallback(
    (provider: Provider) => {
      if (colorizeHosts) {
        return {
          borderLeftStyle: "solid",
          borderLeftColor: rosCtx.providerColor(provider.id),
          borderLeftWidth: "0.6em",
        };
      }
      return {};
    },
    [colorizeHosts, rosCtx.providerColor]
  );

  const isOlderVersion = useCallback((): boolean => {
    try {
      if (provider.getDaemonReleaseVersion().indexOf("unknown") > -1) {
        return true;
      }
      return semver.gt(settingsCtx.MIN_VERSION_DAEMON, provider.getDaemonReleaseVersion());
    } catch {
      // no output on version errors
    }
    return false;
  }, [settingsCtx.MIN_VERSION_DAEMON, provider]);

  const isNewerVersion = useCallback((): boolean => {
    try {
      if (semver.major(settingsCtx.MIN_VERSION_DAEMON) < semver.major(provider.getDaemonReleaseVersion())) {
        return true;
      }
    } catch {
      // no output on version errors
    }
    return false;
  }, [settingsCtx.MIN_VERSION_DAEMON, provider]);

  const getVersionColor = useCallback((): string => {
    try {
      if (provider.getDaemonReleaseVersion().indexOf("unknown") > -1) {
        return "grey";
      }
      if (semver.major(settingsCtx.MIN_VERSION_DAEMON) !== semver.major(provider.getDaemonReleaseVersion())) {
        return "red";
      }
      if (semver.minor(settingsCtx.MIN_VERSION_DAEMON) !== semver.minor(provider.getDaemonReleaseVersion())) {
        return "HotPink";
      }
      if (semver.patch(settingsCtx.MIN_VERSION_DAEMON) !== semver.patch(provider.getDaemonReleaseVersion())) {
        return "orange";
      }
    } catch {
      // no output on version errors
    }
    return "grey";
  }, [settingsCtx.MIN_VERSION_DAEMON, provider]);

  const createTableRow = useMemo(() => {
    const domainTitle = provider.rosVersion === "2" ? "ROS_DOMAIN_ID" : "Network ID";
    return (
      <TableRow
        key={provider.id}
        sx={{ ariaLabel: updated }}
        style={{
          display: "flex",
          padding: 0,
        }}
      >
        <TableCell
          style={{
            padding: 2,
            flexGrow: 1,
            flexShrink: 1,
            minWidth: 20,
            overflow: "hidden",
          }}
          sx={getHostStyle(provider)}
        >
          <Stack direction="row" spacing="0.2em" sx={{ alignItems: "center", flexGrow: 1 }}>
            {/* {provider.isLocalHost && <OverflowMenuExternalApps provider={provider} />} */}
            <Tooltip
              title={
                <div>
                  <Typography sx={{ fontWeight: "bold", fontSize: "inherit" }}>{provider.name()}</Typography>
                  {provider.isLocalHost && (
                    <Typography sx={{ fontWeight: "bold", fontSize: "inherit" }}>&gt;localhost&lt;</Typography>
                  )}
                  <Stack direction="row" spacing={"0.2em"}>
                    <Typography sx={{ fontWeight: "bold", fontSize: "inherit" }}>{domainTitle}:</Typography>
                    <Typography sx={{ fontSize: "inherit" }}>{provider.connection.domainId}</Typography>
                  </Stack>
                  <Stack direction="row" spacing={"0.2em"}>
                    <Typography sx={{ fontWeight: "bold", fontSize: "inherit" }}>daemon websocket port:</Typography>
                    <Typography sx={{ fontSize: "inherit" }}>{provider.connection.port}</Typography>
                  </Stack>
                  <Stack direction="row" spacing={"0.2em"}>
                    <Typography sx={{ fontWeight: "bold", fontSize: "inherit" }}>COLCON_PREFIX_PATH:</Typography>
                    <Typography sx={{ fontSize: "inherit" }}>{`${provider.systemEnv.COLCON_PREFIX_PATH}`}</Typography>
                  </Stack>{" "}
                  <Stack direction="row" spacing={"0.2em"}>
                    <Typography sx={{ fontSize: "inherit" }}>{provider.additionInfo}</Typography>
                  </Stack>
                </div>
              }
              placement="bottom-start"
              disableInteractive
            >
              <Stack direction="row" spacing="0.2em" sx={{ alignItems: "center", flexGrow: 1 }}>
                <Link
                  noWrap
                  href="#"
                  underline="none"
                  onClick={() => {
                    onProviderMenuClick(EMenuProvider.INFO, provider);
                  }}
                  sx={{ color: "inherit", flexShrink: 1, minWidth: 20, overflow: "hidden", textOverflow: "ellipsis" }}
                >
                  <Typography
                    variant="body2"
                    sx={{ flexShrink: 1, minWidth: 20, overflow: "hidden", textOverflow: "ellipsis" }}
                  >
                    {provider.name()}
                  </Typography>
                </Link>
                {provider.isLocalHost && (
                  <Typography
                    variant="body2"
                    sx={{
                      color: "grey",
                      flexShrink: 1,
                      minWidth: 20,
                      overflow: "hidden",
                      textOverflow: "ellipsis",
                      whiteSpace: "nowrap",
                    }}
                  >
                    - localhost
                  </Typography>
                )}
                {providersActivity && (
                  <Stack sx={{ minWidth: "2em" }}>
                    <LinearProgress sx={{ marginTop: "0.3em", color: "inherit" }} variant="query" />
                  </Stack>
                )}
              </Stack>
            </Tooltip>
          </Stack>
        </TableCell>
        <TableCell
          style={{
            padding: 0,
          }}
        >
          {provider.isAvailable() && (
            <Tooltip title="websocket delay from the host" placement="bottom-start" disableInteractive>
              <Typography
                variant="body2"
                sx={{
                  color: getDelayColor(provider.currentDelay),
                  paddingTop: "0.5em",
                  paddingLeft: "0.5em",
                  paddingRight: "0.5em",
                  fontSize: "0.8em",
                }}
              >
                {formatDelay(provider.currentDelay)}
              </Typography>
            </Tooltip>
          )}
        </TableCell>
        <TableCell style={{ padding: 0 }}>
          {isOlderVersion() && (
            <Tooltip
              title={`daemon has older version ${provider.getDaemonReleaseVersion()}, required: ${settingsCtx.MIN_VERSION_DAEMON}, open terminal for update`}
              placement="bottom-start"
              disableInteractive
            >
              <IconButton
                edge="start"
                onClick={(event) => {
                  // open terminal for update
                  navCtx.openTerminal({
                    type: CmdTypes.CMD,
                    providerId: provider.id,
                    cmd: auCtx.getUpdateCli(false, true, runAsUser),
                    externalKeyModifier: event.nativeEvent.shiftKey,
                    forceOpenTerminal: event.nativeEvent.ctrlKey,
                    insideDomainLayout: false,
                  });
                }}
              >
                <UpgradeIcon style={{ fontSize: "inherit", color: getVersionColor() }} />
              </IconButton>
            </Tooltip>
          )}
          {isNewerVersion() && (
            <Tooltip
              title={`daemon has a newer version ${provider.getDaemonReleaseVersion()} with broken changes. This GUI requires ${settingsCtx.MIN_VERSION_DAEMON}. In case of problems, please open a terminal and downgrade the daemon version.`}
              placement="bottom-start"
              disableInteractive
            >
              <IconButton
                edge="start"
                onClick={(event) => {
                  // open terminal for update

                  navCtx.openTerminal({
                    type: CmdTypes.TERMINAL,
                    providerId: provider.id,
                    externalKeyModifier: event.nativeEvent.shiftKey,
                    forceOpenTerminal: event.nativeEvent.ctrlKey,
                    insideDomainLayout: false,
                  });
                }}
              >
                <VerticalAlignBottomIcon sx={{ fontSize: "inherit", color: getVersionColor() }} />
              </IconButton>
            </Tooltip>
          )}
        </TableCell>
        <TableCell style={{ padding: 0 }}>{generateDiagnosticsView()}</TableCell>
        <TableCell style={{ padding: 0 }}>{generateWarningsView(provider)}</TableCell>
        <TableCell style={{ padding: 0 }}>{generateStatusView(provider)}</TableCell>
        <TableCell style={{ padding: 0 }}>
          {![
            ConnectionState.STATES.SERVER_CONNECTED,
            ConnectionState.STATES.SUBSCRIPTIONS_REGISTERED,
            ConnectionState.STATES.STARTING,
            ConnectionState.STATES.CONNECTING,
            ConnectionState.STATES.CONNECTED,
          ].includes(provider.connectionState as string) && (
            <Tooltip title="Remove host" placement="bottom" disableInteractive>
              <IconButton
                color="error"
                onClick={() => {
                  rosCtx.removeProvider(provider.id);
                }}
                size="small"
              >
                <DeleteOutlineOutlinedIcon fontSize="inherit" />
              </IconButton>
            </Tooltip>
          )}
        </TableCell>
      </TableRow>
    );
  }, [
    provider,
    providersActivity,
    updated,
    // systemDiagnostics,
    auCtx.getUpdateCli,
    generateDiagnosticsView,
    generateWarningsView,
    generateStatusView,
    getHostStyle,
    getVersionColor,
    isNewerVersion,
    isOlderVersion,
    navCtx.openTerminal,
    onProviderMenuClick,
    rosCtx.removeProvider,
    settingsCtx.MIN_VERSION_DAEMON,
  ]);

  return createTableRow;
}
