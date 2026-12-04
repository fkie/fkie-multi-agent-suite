import ExpandMoreIcon from "@mui/icons-material/ExpandMore";
import { Box, Button, Stack, Tooltip, Typography } from "@mui/material";
import { useCallback, useEffect, useMemo, useState } from "react";
import { useCustomEventListener } from "react-custom-events";
import JsonView from "react18-json-view";
import CopyButton from "@/renderer/components/UI/CopyButton";
import SearchBar from "@/renderer/components/UI/SearchBar";
import Tag from "@/renderer/components/UI/Tag";
import { useAppState } from "@/renderer/hooks/useAppState";
import { useNavigationContext } from "@/renderer/hooks/useNavigationContext";
import { useRosContext } from "@/renderer/hooks/useRosContext";
import { useSetting } from "@/renderer/hooks/useSetting";
import { SystemWarning } from "@/renderer/models";
import { envFromSystemEnv } from "@/renderer/models/ProviderLaunchConfiguration";
import { Provider } from "@/renderer/providers";
import { EventProviderWarnings } from "@/renderer/providers/events";
import { EVENT_PROVIDER_WARNINGS } from "@/renderer/providers/eventTypes";
import { generateUniqueId, tsStr } from "@/renderer/utils";
import { envEntryToStr, JSONObject, TSystemInfo } from "@/types";

/** filter dictionaries with system information by given filter */
function filterNestObject(item: TSystemInfo | JSONObject | null, filter: string): TSystemInfo | JSONObject | null {
  if (!item) return item;
  return Object.keys(item).reduce((object, key) => {
    let addKey = false;
    let nested = item[key];
    switch (typeof nested) {
      case "object":
        nested = filterNestObject(item[key], filter);
        if (!["{}", "null"].includes(JSON.stringify(nested))) {
          addKey = true;
        }
        break;
      case "string":
        if (nested?.toLocaleLowerCase().includes(filter)) {
          addKey = true;
        }
        break;
      case "number":
        if (nested.toString().toLocaleLowerCase().includes(filter)) {
          addKey = true;
        }
        break;
      case "function":
        nested = nested();
        if (nested?.toLocaleLowerCase().includes(filter)) {
          addKey = true;
        }
        break;
      default:
        break;
    }
    if (key.toLocaleLowerCase().includes(filter)) {
      addKey = true;
    }
    if (addKey) {
      Object.assign(object, { [key]: nested });
      return object;
    }
    return object;
  }, {});
}

interface SystemInformationPanelProps {
  providerId?: string;
}

export default function SystemInformationPanel(props: SystemInformationPanelProps): React.JSX.Element | null {
  const { providerId = "" } = props;

  const navCtx = useNavigationContext();
  const rosCtx = useRosContext();

  const { value: showProviderDetails, set: setShowProviderDetails } = useAppState<boolean>(
    "details-panel",
    "show-provider",
    true,
    {
      version: 1,
      migrateFrom: {
        localStorageKey: "DetailsPanel:showProviderDetails",
      },
    }
  );

  const [systemInfoContent, setSystemInfoContent] = useState<TSystemInfo | null>(null);
  const [provider, setProvider] = useState<Provider | undefined>();
  const [providerDetails, setProviderDetails] = useState<JSONObject | TSystemInfo | null>(null);
  const [providerWarnings, setProviderWarnings] = useState<SystemWarning[]>([]);
  const [filter, setFilter] = useState("");
  const [useDarkMode] = useSetting<boolean>("useDarkMode");
  const [colorizeHosts] = useSetting<boolean>("colorizeHosts");
  const [backgroundColor] = useSetting<string>("backgroundColor");

  useEffect(() => {
    if (provider?.isLocalHost) {
      setSystemInfoContent(filterNestObject(rosCtx.systemInfo, filter));
    }
  }, [provider, filter, rosCtx.systemInfo]);

  const updateWarnings: () => void = useCallback(() => {
    if (!provider) return;
    // join warnings to one list
    let warnings: SystemWarning[] = [];
    for (const w of provider.warnings) {
      warnings = [...warnings, ...(w.warnings || [])];
    }
    setProviderWarnings(warnings);
  }, [provider]);

  useCustomEventListener(EVENT_PROVIDER_WARNINGS, (data: EventProviderWarnings) => {
    if (provider?.id === data.provider.id) {
      updateWarnings();
    }
  });

  useEffect(() => {
    if (provider) {
      const infoContent: JSONObject = {};
      infoContent.URI = `${provider.host()}:${provider.connection.port}`;
      infoContent.ROS_VERSION = provider.rosState.ros_version ? provider.rosState.ros_version : "unknown";
      infoContent.ROS_DISTRO = provider.rosState.ros_distro ? provider.rosState.ros_distro : "unknown";
      if (provider.rosState.ros_version === "1") {
        infoContent.ROS_MASTER_URI = provider.rosState.masteruri ? provider.rosState.masteruri : "unknown";
      }
      if (provider.rosState.ros_version === "2") {
        infoContent.ROS_DOMAIN_ID = provider.rosState.ros_domain_id ? provider.rosState.ros_domain_id : "default";
        infoContent.RMW_IMPLEMENTATION = provider.systemEnv.RMW_IMPLEMENTATION
          ? provider.systemEnv.RMW_IMPLEMENTATION
          : "default";
      } else {
        infoContent.NETWORK_ID = provider.rosState.ros_domain_id ? provider.rosState.ros_domain_id : "unknown";
      }
      infoContent.COLCON_PREFIX_PATH = provider.systemEnv.COLCON_PREFIX_PATH;
      infoContent["System Information"] = JSON.parse(JSON.stringify(provider.systemInfo));
      infoContent["System Environment"] = JSON.parse(JSON.stringify(provider.systemEnv));
      // infoContent['Platform details'] = provider.platform_details;
      infoContent.Hostnames = provider.hostnames;
      if (provider.errorDetails) {
        infoContent["Last error"] = provider.errorDetails;
      }
      const versionDate = provider.daemonVersion.date ? ` (${provider.daemonVersion.date})` : "";
      infoContent["Daemon version"] = `${provider.daemonVersion.version}${versionDate}`;
      setProviderDetails(filterNestObject(infoContent, filter));
      updateWarnings();
    }
  }, [provider, filter, updateWarnings]);

  useEffect(() => {
    setProvider(rosCtx.getProviderById(providerId));
  }, [providerId, rosCtx]);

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

  const createProviderDetailsView = useMemo(() => {
    if (!provider) return null;
    const rmwImplementation = provider.systemEnv.RMW_IMPLEMENTATION as string;
    const colconPrefixPath = provider.systemEnv.COLCON_PREFIX_PATH as string;
    let envPrefix = "";
    if (provider) {
      envPrefix = provider.startConfiguration?.getEnvPrefix() || "";
      if (!envPrefix) {
        envPrefix = envFromSystemEnv(provider.systemEnv)
          .map((entry) => envEntryToStr(entry))
          .join(" ");
      }
    }
    return (
      <Stack key={providerId} sx={{ alignItems: "left", marginBottom: 1.5 }}>
        <Stack sx={{ ...getHostStyle(provider.id), paddingTop: 0, marginBottom: 0.5 }}>
          <Typography
            variant="subtitle1"
            color="#fff"
            style={{
              // cursor: "pointer",
              backgroundColor: "#16a085",
            }}
            align="center"
          >
            <Stack spacing={0} sx={{ fontWeight: "bold", m: 0, paddingTop: "0.2em" }}>
              <Typography variant="subtitle2" align="center">
                {provider.connection.uri}
              </Typography>
              <Box>
                {provider.name()} <CopyButton value={`${provider?.name()}`} />
              </Box>
            </Stack>
          </Typography>
        </Stack>
        <Stack spacing={0.5}>
          <Stack direction="row" spacing={0.5}>
            <Tag
              color={provider.daemon ? "default" : "error"}
              title="daemon:"
              // title={`${RosNodeStatusInfo[node.status]}`}
              text={provider.daemon ? "running" : "not running"}
              wrap
            />
          </Stack>
          <Stack direction="row" spacing={0.5}>
            <Tag
              color={provider.discovery ? "default" : "warning"}
              title="discovery:"
              // title={`${RosNodeStatusInfo[node.status]}`}
              text={provider.discovery ? "running" : "not running"}
              wrap
            />
          </Stack>
          <Stack direction="row" spacing={0.5}>
            <Tag
              color={provider.daemon ? "default" : "error"}
              title="nodes:"
              text={`${navCtx.selection.selectedNodes.length}`}
              wrap
            />
          </Stack>
          {rmwImplementation && (
            <Stack direction="row" spacing={0.5}>
              <Tag
                color={"default"}
                title="RMW_IMPLEMENTATION:"
                // title={`${RosNodeStatusInfo[node.status]}`}
                text={rmwImplementation}
                wrap
              />
            </Stack>
          )}
          {colconPrefixPath && (
            <Stack direction="row" spacing={0.5}>
              <Tag
                color={"default"}
                title="COLCON_PREFIX_PATH:"
                // title={`${RosNodeStatusInfo[node.status]}`}
                text={colconPrefixPath}
                wrap
              />
            </Stack>
          )}
          {provider.hostnames && (
            <Stack direction="row" spacing={0.5}>
              <Tag
                color={"default"}
                title="host:"
                // title={`${RosNodeStatusInfo[node.status]}`}
                text={JSON.stringify(provider.hostnames)}
                wrap
              />
            </Stack>
          )}
          {envPrefix && (
            <Tooltip title={envPrefix} disableInteractive>
              <Stack direction="row" spacing={0.5}>
                <Tag
                  color={"default"}
                  title="env:"
                  // title={`${RosNodeStatusInfo[node.status]}`}
                  text={envPrefix}
                  copyButtonPrefix={envPrefix}
                  wrap
                />
              </Stack>
            </Tooltip>
          )}
          <Box sx={{ backgroundColor: backgroundColor, height: "100%", overflow: "auto" }}>
            <Stack direction="column" spacing="0.5em" sx={{ alignItems: "left" }}>
              {providerWarnings.length > 0 && (
                <Stack sx={{ width: "100%" }}>
                  <Typography variant="caption" sx={{ fontWeight: "bold" }}>
                    Warnings
                  </Typography>
                  {providerWarnings.map((item) => {
                    return (
                      <Stack key={generateUniqueId()} sx={{ width: "100%" }}>
                        <Stack direction="row" spacing={1}>
                          {item.timestamp && (
                            <Typography variant="body1" color="#ff9800" sx={{ fontSize: "0.9em" }}>
                              {tsStr(new Date(item.timestamp * 1000 || 0))}:
                            </Typography>
                          )}
                          <Typography variant="body1" color="#ff9800" sx={{ fontSize: "0.9em" }}>
                            {item.msg}
                          </Typography>
                        </Stack>
                        <Typography variant="body1" color="#ff9800" sx={{ fontSize: "0.8em", paddingLeft: 1 }}>
                          {item.details}
                        </Typography>
                        {item.hint && (
                          <Typography variant="body1" sx={{ fontSize: "0.9em", fontStyle: "italic", paddingLeft: 1 }}>
                            Hint: {item.hint}
                          </Typography>
                        )}
                      </Stack>
                    );
                  })}
                </Stack>
              )}
              <Stack
                direction="row"
                sx={{ alignItems: "center" }}
                onClick={() => {
                  setShowProviderDetails((prev) => !prev);
                }}
              >
                <ExpandMoreIcon
                  style={{ transform: `${showProviderDetails ? "" : "rotate(-90deg)"}` }}
                  fontSize="small"
                />
                <Button
                  size="small"
                  color="inherit"
                  style={{
                    textTransform: "none",
                  }}
                >
                  <Typography variant="caption" sx={{ fontWeight: "bold" }}>
                    Details:
                  </Typography>
                </Button>
              </Stack>
              {showProviderDetails && (providerDetails || systemInfoContent) && (
                <SearchBar
                  onSearch={(value) => setFilter(value.toLocaleLowerCase())}
                  placeholder="filter"
                  defaultValue=""
                  autoFocus={false}
                />
              )}
              {showProviderDetails && providerDetails && (
                <JsonView
                  src={providerDetails}
                  dark={useDarkMode}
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
                    if (params.indexOrName === undefined) return false;
                    return true;
                  }}
                />
              )}
              {showProviderDetails && systemInfoContent && (
                <Stack sx={{ width: "100%" }}>
                  <Typography variant="caption" sx={{ fontWeight: "bold" }}>
                    This System Information
                  </Typography>
                  <JsonView
                    src={systemInfoContent}
                    dark={useDarkMode}
                    theme="a11y"
                    enableClipboard={false}
                    ignoreLargeArray={false}
                    // collapseObjectsAfterLength={3}
                    displaySize={"collapsed"}
                    collapsed={(params: {
                      node: Record<string, unknown> | Array<unknown>; // Object or array
                      indexOrName: number | string | undefined;
                      depth: number;
                      size: number; // Object's size or array's length
                    }) => {
                      if (params.indexOrName === undefined) return false;
                      return true;
                    }}
                  />
                </Stack>
              )}
            </Stack>
          </Box>
        </Stack>
      </Stack>
    );
  }, [
    navCtx.selection,
    provider,
    showProviderDetails,
    providerDetails,
    systemInfoContent,
    useDarkMode,
    providerWarnings,
    backgroundColor,
    getHostStyle,
    providerId,
    setShowProviderDetails,
  ]);

  return createProviderDetailsView;
}
