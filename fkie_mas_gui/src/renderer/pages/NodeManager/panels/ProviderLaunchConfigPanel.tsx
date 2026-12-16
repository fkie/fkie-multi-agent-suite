import { NumberField, useAppState } from "@app-settings/renderer";
import CheckBoxIcon from "@mui/icons-material/CheckBox";
import CheckBoxOutlineBlankIcon from "@mui/icons-material/CheckBoxOutlineBlank";
import ChevronRightIcon from "@mui/icons-material/ChevronRight";
import DeleteIcon from "@mui/icons-material/Delete";
import ExpandMoreIcon from "@mui/icons-material/ExpandMore";
import InfoOutlinedIcon from "@mui/icons-material/InfoOutlined";
import SaveIcon from "@mui/icons-material/Save";
import {
  Alert,
  AlertTitle,
  Autocomplete,
  Box,
  Button,
  Checkbox,
  Divider,
  FormControlLabel,
  FormGroup,
  Link,
  Radio,
  RadioGroup,
  Stack,
  TextField,
  Tooltip,
  Typography,
} from "@mui/material";
import MuiAccordion, { AccordionProps } from "@mui/material/Accordion";
import MuiAccordionDetails from "@mui/material/AccordionDetails";
import MuiAccordionSummary from "@mui/material/AccordionSummary";
import { styled, useTheme } from "@mui/material/styles";
import { HTMLAttributes, useCallback, useEffect, useMemo, useReducer, useRef, useState } from "react";
import { CopyButton } from "@/renderer/components/UI";
import { useRosContext } from "@/renderer/hooks/useRosContext";
import { ProviderLaunchConfiguration } from "@/renderer/models";
import {
  CYCLONE_ALLOW_MULTICAST,
  CYCLONE_MAX_PARTICIPANTS,
  CYCLONE_SELECTIONS,
  CycloneAllowMulticast,
  CycloneEnvSelection,
  CycloneMaxParticipants,
  RMW_SELECTIONS,
  RmwSelection,
  TProviderLaunchParams,
  WS_SELECTIONS,
  WsSelection,
  ZENOH_DAEMON_SELECTIONS,
  ZENOH_SELECTIONS,
  ZenohDaemonEnvSelection,
  ZenohEnvSelection,
} from "@/renderer/models/ProviderLaunchConfiguration";
import { emitCloseComponent } from "../../../components/layout/events";

function host2host(host: string | THostIp): THostIp {
  if (Object.keys(host).includes("host")) {
    return host as THostIp;
  }
  return { host: host } as THostIp;
}

function host2string(host: string | THostIp): string {
  if (Object.keys(host).includes("host")) {
    return `${(host as THostIp).host}`;
  }
  return host as string;
}

function host2label(host: string | THostIp): string {
  if (Object.keys(host).includes("host")) {
    const ho: THostIp = host as THostIp;
    return `${ho.host}${ho.ip ? ` | ${ho.ip}` : ""}`;
  }
  return host as string;
}

const AccordionAdv = styled((props: AccordionProps) => <MuiAccordion disableGutters elevation={0} square {...props} />)(
  () => ({
    border: "none",
    ".MuiAccordionSummary-content": { margin: 0 },
    "&:before": {
      display: "none",
    },
    paddingTop: "9px",
  })
);

const Accordion = styled((props: AccordionProps) => <MuiAccordion disableGutters elevation={0} square {...props} />)(
  ({ theme }) => ({
    border: "none",
    ".MuiAccordionSummary-content": { margin: 0 },
    "&:before": {
      display: "none",
    },
    "&:hover": { backgroundColor: theme.palette.action.hover },
  })
);

const AccordionSummary = styled(MuiAccordionSummary)(() => ({
  paddingTop: 0,
  margin: 0,
  minHeight: 26,
  // borderTop: '1px solid rgba(0, 0, 0, .125)',
}));

const AccordionDetails = styled(MuiAccordionDetails)(() => ({
  paddingTop: 0,
  // borderTop: '1px solid rgba(0, 0, 0, .125)',
}));

type THostIp = { host: string; ip?: string };
const icon = <CheckBoxOutlineBlankIcon fontSize="small" />;
const checkedIcon = <CheckBoxIcon fontSize="small" />;

interface ProviderLaunchConfigPanelProps {
  config: ProviderLaunchConfiguration;
}

export default function ProviderLaunchConfigPanel(props: ProviderLaunchConfigPanelProps): React.JSX.Element {
  const { config } = props;

  const rosCtx = useRosContext();
  const grey = useTheme().palette.neutral[7];
  const launchCfgRef = useRef<ProviderLaunchConfiguration>(config);
  const launchCfg = launchCfgRef.current;
  const [_valuesChanged, forceValuesUpdate] = useReducer((x) => x + 1, 0);

  const { set: setStartConfigurations } = useAppState<TProviderLaunchParams[]>("hosts", "configurations", [], {
    version: 1,
  });

  const [openTerminalTooltip, setOpenTerminalTooltip] = useState(false);
  const [startCmdDaemon, setStartCmdDaemon] = useState<string>("");
  const [startCmdDiscovery, setStartCmdDiscovery] = useState<string>("");
  const [startCmdTtyd, setStartCmdTtyd] = useState<string>("");
  const [startCmdZenohOverride, setStartCmdZenohOverride] = useState<string>("");
  const [startCmdZenohDaemon, setStartCmdZenohDaemon] = useState<string>("");
  const [tsList, setTSList] = useState<string[]>([]);
  const [topicList, setTopicList] = useState<string[]>([]);
  const defaultHost: string = config?.params.host || "localhost";
  const [selectedHost, setSelectedHost] = useState<THostIp | null>({ host: defaultHost });
  const [selectedZenohHosts, setSelectedZenohHosts] = useState<THostIp[]>(
    launchCfg?.params.rmw.zenoh?.remoteHosts.map((hostname) => {
      return {
        host: hostname,
      };
    }) || []
  );
  // Host is invalid if the input is empty (selectedHost is null or has no host/ip)
  const isHostInvalid = !(selectedHost?.host || selectedHost?.ip);
  const [selectedRmw, setSelectedRmw] = useState<RmwSelection>(launchCfg.params.rmw.selected || "RMW_IMPLEMENTATION");
  const [selectedWs, setSelectedWs] = useState<WsSelection>(launchCfg.params.workspace ?? "");
  const [selectedZenohEnv, setSelectedZenohEnv] = useState<ZenohEnvSelection>(
    launchCfg.params.rmw.zenoh?.overrideEnv || ""
  );
  const [selectedZenohDaemonEnv, setSelectedZenohDaemonEnv] = useState<ZenohEnvSelection>(
    launchCfg.params.rmw.zenoh?.overrideDaemonEnv || ""
  );
  const [selectedCycloneEnv, setSelectedCycloneEnv] = useState<CycloneEnvSelection>(
    launchCfg.params.rmw.cyclone?.overrideEnv || ""
  );
  const [cycloneAllowMulticast, setCycloneAllowMulticast] = useState<CycloneAllowMulticast>(
    launchCfg.params.rmw.cyclone?.allowMulticast || "default"
  );
  const [cycloneMaxParticipants, setCycloneMaxParticipants] = useState<CycloneMaxParticipants>(
    launchCfg.params.rmw.cyclone?.maxParticipants || "default"
  );
  const [envOverride, setEnvOverride] = useState<string>(
    launchCfg.params.rmw.current === "rmw_fastrtps_cpp"
      ? launchCfg.params.rmw.fastrtps?.overrideEnv || ""
      : launchCfg.params.rmw.current === "rmw_connextdds"
        ? launchCfg.params.rmw.connext?.overrideEnv || ""
        : ""
  );
  const [hostList, setHostList] = useState<THostIp[]>([{ ip: "127.0.0.1", host: "localhost" }]);
  const [robotHostInputValue, setRobotHostInputValue] = useState("");

  const [inputMasterUri, setInputMasterUri] = useState(
    launchCfg?.params.ros1MasterUri.uri ? launchCfg?.params.ros1MasterUri.uri : "default"
  );
  const { value: optionsMasterUri, set: setOptionsMasterUri } = useAppState<string[]>(
    "hosts",
    "option-masteruri",
    ["http://{HOST}:11311"],
    {
      version: 1,
      migrateFrom: {
        localStorageKey: "ConnectToProviderModal:optionsMasterUri",
      },
    }
  );

  const { value: startCmdInfoExpanded, set: setStartCmdInfoExpanded } = useAppState<boolean>(
    "hosts",
    "option-expand-cmd-info",
    true,
    {
      version: 1,
      migrateFrom: {
        localStorageKey: "ConnectToProviderModal:startCmdInfoExpanded",
      },
    }
  );

  const zenohConfigOverrideEnv: string | null = useMemo(() => {
    const value = rosCtx.systemInfo?.environment?.ZENOH_CONFIG_OVERRIDE;
    return value && value.length > 0 ? value : null;
  }, [rosCtx.systemInfo]);

  // the environment is only valid for the local host
  // biome-ignore lint/correctness/useExhaustiveDependencies: different trigger to update isLocalHost
  const isLocalHost = useMemo(() => {
    const host = launchCfg.params.host;
    return !host || host === "localhost" || host === "127.0.0.1";
  }, [launchCfg.params.host, _valuesChanged]);

  const showZenohEnvWarning = !!zenohConfigOverrideEnv && isLocalHost;

  // biome-ignore lint/correctness/useExhaustiveDependencies: should run on mount
  useEffect(() => {
    updateStartParameter();
    updateTopics();
  }, []);

  useEffect(() => {
    launchCfg.params.host = selectedHost?.host || selectedHost?.ip || "";
    forceValuesUpdate();
  }, [selectedHost, launchCfg.params]);

  const saveLaunchConfiguration = useCallback(
    (config: ProviderLaunchConfiguration) => {
      setStartConfigurations((prev) => {
        const idx = prev.findIndex((c) => c.id === config.params.id);
        const next = [...prev];

        if (idx !== -1) {
          // replace
          next[idx] = config.params;
        } else {
          // add new
          next.push(config.params);
        }

        // sort
        return next.sort((a, b) => a.host.localeCompare(b.host));
      });
    },
    [setStartConfigurations]
  );

  const deleteLaunchConfiguration = useCallback(
    (configId: string) => {
      setStartConfigurations((prev) => {
        return prev.filter((c) => c.id !== configId);
      });
    },
    [setStartConfigurations]
  );

  function updateTopics(): void {
    // trigger add new provider
    const newAcTsSet = new Set<string>();
    const newAcTopicSet = new Set<string>();
    for (const prov of rosCtx.providers) {
      for (const node of prov.rosNodes) {
        newAcTsSet.add(`${node.name}/*`);
        newAcTopicSet.add(`${node.name}/*`);
        for (const topic of node.publishers || []) {
          newAcTsSet.add(topic.name);
          newAcTsSet.add(topic.msg_type);
          newAcTopicSet.add(topic.name);
        }
        for (const topic of node.subscribers || []) {
          newAcTsSet.add(topic.name);
          newAcTsSet.add(topic.msg_type);
          newAcTopicSet.add(topic.name);
        }
        for (const service of node.services || []) {
          newAcTsSet.add(service.name);
          newAcTsSet.add(service.msg_type);
        }
      }
    }
    setTSList(Array.from(newAcTsSet));
    setTopicList(Array.from(newAcTopicSet));
  }

  useEffect(() => {
    if (!rosCtx.systemInfo) return;
    if (!rosCtx.systemInfo.hosts) return;

    // update list of hosts
    const hostListLocal: THostIp[] = [];
    const hostSystem = rosCtx.systemInfo.hosts;
    // only add valid ipv4 addresses
    const ipv4format =
      /^(25[0-5]|2[0-4][0-9]|[01]?[0-9][0-9]?)\.(25[0-5]|2[0-4][0-9]|[01]?[0-9][0-9]?)\.(25[0-5]|2[0-4][0-9]|[01]?[0-9][0-9]?)\.(25[0-5]|2[0-4][0-9]|[01]?[0-9][0-9]?)$/;
    for (const h of hostSystem) {
      const ip = h[0];
      if (ip.match(ipv4format)) {
        const lastName = h[1].split(" ").pop();
        hostListLocal.push({ ip, host: lastName });
      }
    }
    hostListLocal.sort((a, b) => -b.host.localeCompare(a.host));
    if (hostListLocal.length === 0) {
      hostListLocal.push({ ip: "127.0.0.1", host: "localhost" });
    }
    setHostList(hostListLocal);
  }, [rosCtx.systemInfo]);

  function getRobotHosts(): string[] {
    const robotHosts: string[] = [];
    for (const h of launchCfg.params.discovery.robotHosts || []) {
      robotHosts.push(h);
    }
    // add temporal values to the list as well
    if (robotHostInputValue.length > 0) robotHosts.push(robotHostInputValue);
    return robotHosts;
  }

  const updateStartParameter = useCallback((): void => {
    setStartCmdDaemon(launchCfg.daemonStartCmd().message);
    setStartCmdDiscovery(launchCfg.masterDiscoveryStartCmd().message);
    setStartCmdTtyd(launchCfg.terminalStartCmd().message);
    setStartCmdZenohOverride(launchCfg.getEnv().join(" "));
    setStartCmdZenohDaemon(launchCfg.getZenohDaemonCmd().message);
    forceValuesUpdate();
  }, [launchCfg]);

  const setRosVersion = useCallback(
    (rosVersion: string): void => {
      launchCfg.params.rosVersion = rosVersion;
      updateStartParameter();
    },
    [launchCfg, updateStartParameter]
  );

  function setMasterUri(masterUri: string): void {
    launchCfg.params.ros1MasterUri.uri = masterUri === "http://{HOST}:11311" ? "default" : masterUri;
    updateStartParameter();
  }

  function setName(name: string): void {
    launchCfg.params.name = name;
    updateStartParameter();
  }

  function setNetworkId(domainId: number): void {
    launchCfg.params.domainId = domainId;
    updateStartParameter();
  }

  function setPort(port: number): void {
    launchCfg.params.port = port;
    updateStartParameter();
  }

  function setHeartbeatHz(hz: number): void {
    launchCfg.params.discovery.heartbeatHz = hz;
    updateStartParameter();
  }

  function setRobotHostValues(robotHosts: string[]): void {
    launchCfg.params.discovery.robotHosts = robotHosts;
    updateStartParameter();
  }

  function setDoNotSync(doNotSync: string[]): void {
    launchCfg.params.sync.doNotSync = doNotSync;
    updateStartParameter();
  }

  function setSyncTopics(syncTopics: string[]): void {
    launchCfg.params.sync.syncTopics = syncTopics;
    updateStartParameter();
  }

  function setTerminalPath(path: string): void {
    launchCfg.params.terminal.path = path;
    updateStartParameter();
  }

  function setTerminalPort(port: number): void {
    launchCfg.params.terminal.port = port;
    updateStartParameter();
  }

  useEffect(() => {
    launchCfg.params.workspace = selectedWs;
    updateStartParameter();
  }, [selectedWs, launchCfg, updateStartParameter]);

  useEffect(() => {
    const fromEnv = selectedRmw === "RMW_IMPLEMENTATION";
    if (fromEnv) {
      launchCfg.params.rmw.current = rosCtx.rosInfo?.rmwImplementation as RmwSelection;
      launchCfg.params.rmw.selected = selectedRmw;
    } else {
      launchCfg.params.rmw.current = selectedRmw;
      launchCfg.params.rmw.selected = selectedRmw;
    }
    if (launchCfg.params.rmw.current === "rmw_zenoh_cpp") {
      if (launchCfg.params.rmw.zenoh.startDaemon === undefined) {
        launchCfg.params.rmw.zenoh.startDaemon = true;
      }
    }
    if (launchCfg.params.rmw.current === "rmw_fastrtps_cpp") {
      setEnvOverride(launchCfg.params.rmw.fastrtps.overrideEnv);
    }
    if (launchCfg.params.rmw.current === "rmw_connextdds") {
      setEnvOverride(launchCfg.params.rmw.connext.overrideEnv);
    }
    updateStartParameter();
  }, [selectedRmw, launchCfg, rosCtx.rosInfo?.rmwImplementation, updateStartParameter]);

  useEffect(() => {
    launchCfg.params.rmw.zenoh.overrideEnv = selectedZenohEnv;
    updateStartParameter();
  }, [selectedZenohEnv, launchCfg, updateStartParameter]);

  useEffect(() => {
    launchCfg.params.rmw.zenoh.overrideDaemonEnv = selectedZenohDaemonEnv;
    updateStartParameter();
  }, [selectedZenohDaemonEnv, launchCfg, updateStartParameter]);

  useEffect(() => {
    launchCfg.params.rmw.zenoh.remoteHosts = selectedZenohHosts.map((item) => item.host || item.ip || "");
    updateStartParameter();
  }, [selectedZenohHosts, launchCfg, updateStartParameter]);

  useEffect(() => {
    launchCfg.params.rmw.cyclone.overrideEnv = selectedCycloneEnv;
    updateStartParameter();
  }, [selectedCycloneEnv, launchCfg, updateStartParameter]);

  useEffect(() => {
    launchCfg.params.rmw.cyclone.allowMulticast = cycloneAllowMulticast;
    updateStartParameter();
  }, [cycloneAllowMulticast, launchCfg, updateStartParameter]);

  useEffect(() => {
    launchCfg.params.rmw.cyclone.maxParticipants = cycloneMaxParticipants;
    updateStartParameter();
  }, [cycloneMaxParticipants, launchCfg, updateStartParameter]);

  useEffect(() => {
    if (launchCfg.params.rmw.current === "rmw_fastrtps_cpp") {
      launchCfg.params.rmw.fastrtps.overrideEnv = envOverride;
    } else if (launchCfg.params.rmw.current === "rmw_connextdds") {
      launchCfg.params.rmw.connext.overrideEnv = envOverride;
    }
    updateStartParameter();
  }, [envOverride, launchCfg, updateStartParameter]);

  const createHostSelector = useMemo(() => {
    return (
      <Autocomplete
        id="autocomplete-host-search"
        size="small"
        fullWidth={true}
        autoHighlight
        clearOnEscape
        disableListWrap
        handleHomeEndKeys={false}
        noOptionsText="host not found"
        options={hostList}
        getOptionLabel={(option: string | THostIp) => host2label(option)}
        freeSolo
        // This prevents warnings on invalid autocomplete values
        value={selectedHost}
        renderInput={(params) => (
          <TextField
            {...params}
            variant="standard"
            label="hostname | ip"
            placeholder=" hostname | ip "
            error={isHostInvalid}
            onBlur={(event) => {
              if (event.target.value) {
                setSelectedHost({ host: event.target.value.split(" ")[0] });
              }
            }}
          />
        )}
        renderOption={(props, option) => {
          return (
            <Stack {...(props as HTMLAttributes<HTMLDivElement>)} key={option.host} direction="row">
              <Typography sx={{ ml: 0 }} noWrap>
                {`${option.host} | ${option.ip}`}
              </Typography>
            </Stack>
          );
        }}
        onInputChange={(_event, newInputValue) => {
          setSelectedHost(newInputValue ? { host: newInputValue.split(" ")[0] } : null);
        }}
      />
    );
  }, [hostList, selectedHost, isHostInvalid]);

  const createWorkspaceSelector = useMemo(() => {
    return (
      <Stack
        direction="row"
        spacing={1}
        style={{ flexGrow: 1, alignItems: "center" }} // optional: horizontales Scrollen erlauben
      >
        <Autocomplete
          id="autocomplete-ws"
          size="small"
          autoHighlight
          handleHomeEndKeys={false}
          options={WS_SELECTIONS}
          value={selectedWs}
          sx={{ minWidth: 250 }} // optional: horizontales Scrollen erlauben
          renderInput={(params) => <TextField {...params} variant="standard" label="source workspace" />}
          onInputChange={(_event, newInputValue) => {
            setSelectedWs(newInputValue as WsSelection);
          }}
        />

        {selectedWs === "" && !rosCtx.rosInfo?.distro && (
          <Typography color="warning" style={{ whiteSpace: "nowrap", flexGrow: 1, fontSize: "0.9em" }}>
            No sourced ROS environment found. Source it in your ~/.bashrc or select which setup file to source.
          </Typography>
        )}
        {rosCtx.rosInfo?.distro && (
          <Typography color="primary" style={{ whiteSpace: "nowrap", flexGrow: 1, fontSize: "0.9em" }}>
            {`ROS distro (local): ${rosCtx.rosInfo?.distro}`}
          </Typography>
        )}
        {selectedWs !== "" && (
          <Typography color="secondary" style={{ whiteSpace: "nowrap", flexGrow: 1, fontSize: "0.9em" }}>
            {`Adds 'source ${selectedWs}' to the start environment.`}
          </Typography>
        )}
      </Stack>
    );
  }, [selectedWs, rosCtx.rosInfo]);

  const createRMWSelector = useMemo(() => {
    return (
      <Stack
        direction="row"
        spacing={1}
        style={{ flexGrow: 1, alignItems: "center" }} // optional: horizontales Scrollen erlauben
      >
        <Autocomplete
          id="autocomplete-rmw"
          size="small"
          autoHighlight
          handleHomeEndKeys={false}
          options={RMW_SELECTIONS}
          value={selectedRmw}
          sx={{ minWidth: 250 }} // optional: horizontales Scrollen erlauben
          renderInput={(params) => <TextField {...params} variant="standard" label="RMW_IMPLEMENTATION" />}
          onInputChange={(_event, newInputValue) => {
            setSelectedRmw(newInputValue as RmwSelection);
          }}
        />

        <Typography style={{ color: grey, whiteSpace: "nowrap", flexGrow: 1 }}>
          {selectedRmw === "RMW_IMPLEMENTATION"
            ? rosCtx.rosInfo?.rmwImplementation
              ? `from environment: ${rosCtx.rosInfo?.rmwImplementation}`
              : " RMW_IMPLEMENTATION (environment variable not set)"
            : ""}
        </Typography>
      </Stack>
    );
  }, [selectedRmw, rosCtx.rosInfo, grey]);

  const createZenohEnvSelector = useMemo(() => {
    return (
      <Stack
        direction="row"
        spacing={1}
        sx={{ flexGrow: 1, paddingRight: 2, alignItems: "center" }} // optional: horizontales Scrollen erlauben
      >
        <Autocomplete
          id="autocomplete-zenoh-env"
          size="small"
          autoHighlight
          freeSolo
          fullWidth
          handleHomeEndKeys={false}
          options={ZENOH_SELECTIONS}
          value={selectedZenohEnv}
          sx={{ minWidth: 250 }} // optional: horizontales Scrollen erlauben
          renderInput={(params) => (
            <TextField {...params} variant="standard" label="zenoh override node configuration" />
          )}
          onInputChange={(_event, newInputValue) => {
            setSelectedZenohEnv(newInputValue as ZenohEnvSelection);
          }}
        />
        {selectedZenohEnv === "remote" && (
          <Autocomplete
            id="autocomplete-zenoh-remote"
            size="small"
            fullWidth={true}
            multiple
            autoHighlight
            clearOnEscape
            disableListWrap
            handleHomeEndKeys={false}
            noOptionsText="host not found"
            options={hostList}
            getOptionLabel={(option: string | THostIp) => host2string(option)}
            freeSolo
            disableCloseOnSelect
            disablePortal
            // This prevents warnings on invalid autocomplete values
            value={selectedZenohHosts}
            renderInput={(params) => (
              <TextField
                {...params}
                variant="standard"
                label="remote zenoh hosts"
                placeholder="add"
                onBlur={(event) => {
                  if (event.target.value) {
                    setSelectedZenohHosts((prev) => [...prev, host2host(event.target.value)]);
                  }
                }}
              />
            )}
            onChange={(_event, newValue) => {
              setSelectedZenohHosts(newValue.map((item) => host2host(item)));
            }}
            // renderOption={(props, option) => {
            //   return (
            //     <Stack {...(props as HTMLAttributes<HTMLDivElement>)} key={option.host} direction="row">
            //       <Typography sx={{ ml: 0 }} noWrap>
            //         {`${option.host} | ${option.ip}`}
            //       </Typography>
            //     </Stack>
            //   );
            // }}
            // onInputChange={(_event, newInputValue) => {
            //   setSelectedZenohHosts(newInputValue ? { host: newInputValue.split(" ")[0] } : null);
            // }}
            renderOption={(props, option, { selected }) => (
              <li {...props} key={`${host2label(option)}`} style={{ height: "1.5em" }}>
                <Checkbox
                  icon={icon}
                  checkedIcon={checkedIcon}
                  style={{ marginRight: 8 }}
                  checked={selected}
                  size="small"
                />
                {`${host2label(option)}`}
              </li>
            )}
            slotProps={{
              listbox: {
                style: { maxHeight: 150 },
              },
              popper: {
                placement: "top-start",
              },
            }}
          />
        )}
      </Stack>
    );
  }, [selectedZenohEnv, selectedZenohHosts, hostList]);

  const createZenohDaemonEnvSelector = useMemo(() => {
    return (
      <Stack
        direction="row"
        spacing={1}
        sx={{ flexGrow: 1, paddingRight: 2, alignItems: "center" }} // optional: horizontales Scrollen erlauben
      >
        <Autocomplete
          id="autocomplete-zenoh-env"
          size="small"
          autoHighlight
          freeSolo
          fullWidth
          handleHomeEndKeys={false}
          options={ZENOH_DAEMON_SELECTIONS}
          value={selectedZenohDaemonEnv}
          sx={{ minWidth: 250 }} // optional: horizontales Scrollen erlauben
          renderInput={(params) => (
            <TextField {...params} variant="standard" label="zenoh override daemon configuration" />
          )}
          onInputChange={(_event, newInputValue) => {
            setSelectedZenohDaemonEnv(newInputValue as ZenohDaemonEnvSelection);
          }}
        />
      </Stack>
    );
  }, [selectedZenohDaemonEnv]);

  const createCycloneEnvSelector = useMemo(() => {
    return (
      <Stack
        direction="row"
        spacing={1}
        sx={{ flexGrow: 1, alignItems: "center", paddingRight: 2 }} // optional: horizontales Scrollen erlauben
      >
        <Autocomplete
          id="autocomplete-cyclone-env"
          size="small"
          autoHighlight
          freeSolo
          fullWidth
          handleHomeEndKeys={false}
          options={CYCLONE_SELECTIONS}
          value={selectedCycloneEnv}
          sx={{ minWidth: 250 }} // optional: horizontales Scrollen erlauben
          renderInput={(params) => <TextField {...params} variant="standard" label="cyclone override configuration" />}
          onInputChange={(_event, newInputValue) => {
            setSelectedCycloneEnv(newInputValue as CycloneEnvSelection);
          }}
        />
      </Stack>
    );
  }, [selectedCycloneEnv]);

  const createEnvOverride = useMemo(() => {
    return (
      <Stack
        direction="row"
        spacing={1}
        sx={{ flexGrow: 1, alignItems: "center", paddingRight: 2 }} // optional: horizontales Scrollen erlauben
      >
        <Autocomplete
          id="autocomplete-env-override"
          size="small"
          autoHighlight
          freeSolo
          fullWidth
          handleHomeEndKeys={false}
          options={[]}
          value={envOverride}
          sx={{ minWidth: 250 }} // optional: horizontales Scrollen erlauben
          renderInput={(params) => <TextField {...params} variant="standard" label="override environment" />}
          onInputChange={(_event, newInputValue) => {
            setEnvOverride(newInputValue);
          }}
        />
      </Stack>
    );
  }, [envOverride]);

  // Domain ID is valid only for integers in range 0..99 (-1 marks "not set")
  const domainId = launchCfg.params.domainId;
  const isDomainIdInvalid = !Number.isInteger(domainId) || domainId < 0 || domainId > 99;

  // Collect all reasons why saving is currently not possible
  const saveBlockers: string[] = [];
  if (isHostInvalid) saveBlockers.push("No host selected");
  if (isDomainIdInvalid) saveBlockers.push("Invalid domain ID (allowed: 0-99)");
  const canSave = saveBlockers.length === 0;

  return (
    <Stack spacing={1} sx={{ pr: 1, pl: 1, height: "100%", overflow: "auto" }}>
      {/* Sticky header: stays visible while the rest of the panel is scrolled */}
      <Stack
        direction="row"
        spacing="1em"
        sx={{
          position: "sticky",
          top: 0,
          zIndex: 10,
          backgroundColor: (theme) => theme.palette.background.default,
          alignItems: "center",
          pt: 1,
          pb: 1,
        }}
      >
        <Button
          type="button"
          variant="outlined"
          color="primary"
          sx={{ height: "3em", textAlign: "center", flexShrink: 0 }}
          onClick={() => {
            saveLaunchConfiguration(launchCfg);
            emitCloseComponent({ id: launchCfg.params.id });
          }}
          endIcon={<SaveIcon />}
          disabled={!canSave}
        >
          Save
        </Button>

        {/* Warnings are shown right next to the save button while saving is blocked */}
        {!canSave ? (
          <Alert severity="warning" variant="outlined" sx={{ py: 0, flexGrow: 1, minWidth: 0, alignItems: "center" }}>
            {saveBlockers.map((msg) => (
              <Typography key={msg} variant="body2">
                {msg}
              </Typography>
            ))}
          </Alert>
        ) : (
          <Box sx={{ flexGrow: 1 }} />
        )}

        <Button
          type="button"
          variant="outlined"
          color="error"
          sx={{ height: "3em", textAlign: "center", flexShrink: 0 }}
          onClick={() => {
            deleteLaunchConfiguration(launchCfg.params.id);
            emitCloseComponent({ id: launchCfg.params.id });
          }}
          endIcon={<DeleteIcon />}
        >
          Delete
        </Button>
      </Stack>{" "}
      <Stack>
        <TextField
          id="name"
          // min={0}
          // max={99}
          label="Name"
          size="small"
          variant="outlined"
          style={{ minWidth: "9em" }}
          // fullWidth
          onChange={(e) => setName(`${e.target.value}`)}
          value={launchCfg.params.name || ""}
        />
      </Stack>
      {createHostSelector}
      <Stack direction="row" spacing="0.5em">
        <Stack sx={{ flexGrow: 1 }}>
          <Stack direction="row" spacing="0.5em" sx={{ alignItems: "center", margin: "0.5em" }}>
            <RadioGroup
              row
              aria-labelledby="ros-version-select-group-label"
              name="ros-version-select-group"
              value={launchCfg.params.rosVersion}
              onChange={(event) => {
                setRosVersion(event.target.value);
              }}
            >
              <FormControlLabel value="1" control={<Radio />} label="ROS1" />
              <FormControlLabel value="2" control={<Radio />} label="ROS2" />
            </RadioGroup>

            <NumberField
              id="domain-id"
              label="Domain ID"
              error={isDomainIdInvalid}
              min={0}
              max={99}
              style={{ minWidth: "9em" }}
              onChange={(value) => {
                // Empty input is stored as -1 (invalid), so the field turns red
                setNetworkId(value);
              }}
              // Never display -1, show an empty field instead
              value={domainId}
            />
            <Tooltip
              title={
                <div>
                  <Stack direction="column">
                    <Typography sx={{ fontWeight: "bold", fontSize: "inherit", paddingBottom: "0.5em" }}>
                      Port for websocket of the mas daemon
                    </Typography>
                    <Typography sx={{ fontSize: "inherit" }}>Default port (0):</Typography>
                    <Typography sx={{ fontSize: "inherit" }}>ROS2: 35430+ROS_DOMAIN_ID</Typography>
                  </Stack>
                </div>
              }
              placement="bottom"
              disableInteractive
            >
              <NumberField
                id="port"
                min={0}
                max={65535}
                label="Daemon Port"
                style={{ minWidth: "9em" }}
                // fullWidth
                onChange={(value) => setPort(value)}
                value={launchCfg.params.port}
              />
            </Tooltip>
          </Stack>
          <FormControlLabel
            control={
              <Checkbox
                checked={launchCfg.params.autoConnect}
                onChange={(event) => {
                  launchCfg.params.autoConnect = event.target.checked;
                  updateStartParameter();
                }}
              />
            }
            label="Connect on startup or refresh"
            labelPlacement="end"
          />
          {window.commandExecutor && (
            <Stack>
              <Stack
                direction="column"
                // divider={<Divider orientation="horizontal" />}
              >
                <FormGroup
                  aria-label="position"
                  row
                  sx={{ "&:hover": { backgroundColor: (theme) => theme.palette.action.hover } }}
                >
                  <FormControlLabel
                    control={
                      <Checkbox
                        checked={launchCfg.params.daemon.enable}
                        onChange={(event) => {
                          launchCfg.params.daemon.enable = event.target.checked;
                          updateStartParameter();
                        }}
                      />
                    }
                    label="Start Daemon Node"
                    labelPlacement="end"
                  />
                </FormGroup>
                {launchCfg.params.rosVersion === "2" && (
                  <FormGroup aria-label="position" row>
                    <FormControlLabel
                      control={
                        <Checkbox
                          checked={launchCfg.params.discovery.enable}
                          onChange={(event) => {
                            launchCfg.params.discovery.enable = event.target.checked;
                            updateStartParameter();
                          }}
                        />
                      }
                      label="Start Discovery Node"
                      labelPlacement="end"
                    />
                  </FormGroup>
                )}
                {launchCfg.params.rosVersion === "1" && (
                  <Accordion
                    disableGutters
                    elevation={0}
                    sx={{
                      "&:before": {
                        display: "none",
                      },
                    }}
                  >
                    <AccordionSummary
                      expandIcon={<ExpandMoreIcon />}
                      aria-controls="discovery_panel-content"
                      id="discovery_panel-header"
                      sx={{ pl: 0 }}
                    >
                      <Stack direction="row">
                        <FormGroup
                          aria-label="position"
                          row
                          onClick={(event) => {
                            event.stopPropagation();
                          }}
                        >
                          <FormControlLabel
                            control={
                              <Checkbox
                                checked={launchCfg.params.discovery.enable}
                                onChange={(event) => {
                                  launchCfg.params.discovery.enable = event.target.checked;
                                  updateStartParameter();
                                }}
                              />
                            }
                            label="Start Discovery Node"
                            labelPlacement="end"
                          />
                        </FormGroup>
                        <Stack direction="column">
                          <Typography
                            noWrap
                            variant="body2"
                            sx={{
                              color: grey,
                              fontWeight: "inherit",
                              flexGrow: 1,
                              ml: 0.5,
                            }}
                          >
                            {`Heartbeat Hz: ${launchCfg.params.discovery.heartbeatHz}`}
                          </Typography>
                          <Typography
                            noWrap
                            variant="body2"
                            sx={{
                              color: grey,
                              fontWeight: "inherit",
                              flexGrow: 1,
                              ml: 0.5,
                            }}
                          >
                            {`Robot Hosts: [${getRobotHosts().join(",")}]`}
                          </Typography>
                        </Stack>
                      </Stack>
                    </AccordionSummary>
                    <AccordionDetails>
                      <Stack direction="column" divider={<Divider orientation="vertical" />}>
                        <TextField
                          type="number"
                          id="heartbeat-hz"
                          label="Heartbeat Hz"
                          size="small"
                          variant="outlined"
                          fullWidth
                          onChange={(e) => setHeartbeatHz(Number(`${e.target.value}`))}
                          value={launchCfg.params.discovery.heartbeatHz}
                          disabled={!launchCfg.params.discovery.enable}
                        />
                        <Autocomplete
                          handleHomeEndKeys={false}
                          disabled={!launchCfg.params.discovery.enable}
                          disablePortal
                          multiple
                          id="auto-complete-robot-hosts"
                          size="small"
                          options={hostList}
                          freeSolo
                          sx={{ margin: 0 }}
                          getOptionLabel={(option: string | THostIp) => host2label(option)}
                          renderInput={(params) => (
                            <TextField
                              {...params}
                              variant="outlined"
                              label="Add Robot Hosts"
                              placeholder="..."
                              fullWidth
                            />
                          )}
                          value={launchCfg.params.discovery.robotHosts}
                          onChange={(_event, newValue) => {
                            setRobotHostValues(newValue.map((item) => host2string(item)));
                          }}
                          inputValue={robotHostInputValue}
                          onInputChange={(_event, newInputValue) => {
                            setRobotHostInputValue(newInputValue);
                          }}
                          disableCloseOnSelect
                          renderOption={(props, option, { selected }) => (
                            <li {...props} key={`${host2label(option)}`} style={{ height: "1.5em" }}>
                              <Checkbox
                                icon={icon}
                                checkedIcon={checkedIcon}
                                // style={{ marginRight: 8 }}
                                checked={selected}
                                size="small"
                              />
                              {`${host2label(option)}`}
                            </li>
                          )}
                          slotProps={{
                            listbox: {
                              style: { maxHeight: 150 },
                            },
                            popper: {
                              placement: "top-start",
                            },
                          }}
                        />
                      </Stack>
                    </AccordionDetails>
                  </Accordion>
                )}
                {launchCfg.params.rosVersion === "1" && (
                  <Accordion
                    disableGutters
                    elevation={0}
                    sx={{
                      "&:before": {
                        display: "none",
                      },
                    }}
                  >
                    <AccordionSummary
                      // disabled={!startSystemNodes}
                      expandIcon={<ExpandMoreIcon />}
                      aria-controls="sync_panel-content"
                      id="sync_panel-header"
                      sx={{ pl: 0 }}
                    >
                      <Stack direction="row">
                        <FormGroup
                          aria-label="position"
                          row
                          onClick={(event) => {
                            event.stopPropagation();
                          }}
                        >
                          <FormControlLabel
                            // disabled={!startSystemNodes}
                            control={
                              <Checkbox
                                checked={launchCfg.params.sync.enable}
                                onChange={(event) => {
                                  launchCfg.params.sync.enable = event.target.checked;
                                  updateStartParameter();
                                }}
                              />
                            }
                            label="Start Master Sync"
                            labelPlacement="end"
                          />
                        </FormGroup>
                        <Stack direction="column" sx={{ display: "grid" }}>
                          <Typography
                            noWrap
                            variant="body2"
                            sx={{
                              color: grey,
                              fontWeight: "inherit",
                              flexGrow: 1,
                              ml: 0.5,
                            }}
                          >
                            {`DoNotSync: [${launchCfg.params.sync.doNotSync.join()}]`}
                          </Typography>
                          <Typography
                            noWrap
                            variant="body2"
                            sx={{
                              color: grey,
                              fontWeight: "inherit",
                              flexGrow: 1,
                              ml: 0.5,
                            }}
                          >
                            {`SyncTopics: [${launchCfg.params.sync.syncTopics.join()}]`}
                          </Typography>
                        </Stack>
                      </Stack>
                    </AccordionSummary>
                    <AccordionDetails>
                      <Stack direction="column" divider={<Divider orientation="vertical" />}>
                        <Autocomplete
                          handleHomeEndKeys={false}
                          disablePortal
                          multiple
                          id="auto-complete-do-not-sync"
                          size="small"
                          options={tsList}
                          freeSolo
                          sx={{ margin: 0 }}
                          renderInput={(params) => <TextField {...params} variant="outlined" label="do not sync" />}
                          value={launchCfg.params.sync.doNotSync}
                          onChange={(_event, newValue) => {
                            setDoNotSync(newValue);
                          }}
                          // disableCloseOnSelect
                        />
                        <Autocomplete
                          handleHomeEndKeys={false}
                          disablePortal
                          multiple
                          id="auto-complete-sync-topics"
                          size="small"
                          options={topicList}
                          freeSolo
                          sx={{ margin: 0 }}
                          renderInput={(params) => <TextField {...params} variant="outlined" label="sync topics" />}
                          value={launchCfg.params.sync.syncTopics}
                          onChange={(_event, newValue) => {
                            setSyncTopics(newValue);
                          }}
                          // disableCloseOnSelect
                        />
                      </Stack>
                    </AccordionDetails>
                  </Accordion>
                )}
                <Accordion
                  disableGutters
                  elevation={0}
                  sx={{
                    "&:before": {
                      display: "none",
                    },
                  }}
                >
                  <AccordionSummary
                    expandIcon={<ExpandMoreIcon />}
                    aria-controls="terminal_panel-content"
                    id="terminal_panel-header"
                    sx={{ pl: 0, margin: 0 }}
                    style={{ margin: 0 }}
                  >
                    <Stack direction="row">
                      <Stack
                        direction="row"
                        style={{ marginLeft: 0, paddingLeft: 0, paddingRight: 5 }}
                        sx={{ justifyItems: "center", alignItems: "center" }}
                      >
                        <Checkbox
                          style={{ marginLeft: 0, paddingLeft: 0 }}
                          checked={launchCfg.params.terminal.enable}
                          onClick={(event) => {
                            event.stopPropagation();
                          }}
                          onChange={(event) => {
                            launchCfg.params.terminal.enable = event.target.checked;
                            updateStartParameter();
                          }}
                        />
                        <Typography>Start Terminal Manager</Typography>

                        <Tooltip
                          title={
                            <>
                              <Typography variant="body1">Install TTYD in the host using:</Typography>
                              <Stack direction="row" sx={{ mt: 1, justifyContent: "center" }}>
                                <Typography variant="body2">sudo snap install ttyd --classic</Typography>
                                <CopyButton value="sudo snap install ttyd --classic" />
                              </Stack>
                              <Link
                                href="https://github.com/tsl0922/ttyd"
                                target="_blank"
                                sx={{ color: "inherit", mt: 2 }}
                              >
                                See https://github.com/tsl0922/ttyd
                              </Link>
                            </>
                          }
                          // PopperProps={{
                          //   disablePortal: true,
                          // }}
                          disableFocusListener
                          disableHoverListener
                          disableTouchListener
                          open={openTerminalTooltip}
                          placement="bottom-start"
                        >
                          <Stack
                            sx={{ marginLeft: "3px" }}
                            onClick={(event) => {
                              setOpenTerminalTooltip(!openTerminalTooltip);
                              event.stopPropagation();
                            }}
                          >
                            <InfoOutlinedIcon
                              sx={{
                                fontSize: "inherit",
                                color: "DodgerBlue",
                              }}
                            />
                          </Stack>
                        </Tooltip>
                      </Stack>
                      <Stack direction="column" sx={{ display: "grid" }}>
                        <Typography
                          variant="body2"
                          sx={{
                            color: grey,
                            fontWeight: "inherit",
                            flexGrow: 1,
                            ml: 0.5,
                          }}
                        >
                          {`Path: ${launchCfg.params.terminal.path}`}
                        </Typography>
                        <Typography
                          variant="body2"
                          sx={{
                            color: grey,
                            fontWeight: "inherit",
                            flexGrow: 1,
                            ml: 0.5,
                          }}
                        >
                          {`Port: ${launchCfg.params.terminal.port}`}
                        </Typography>
                      </Stack>
                    </Stack>
                  </AccordionSummary>
                  <AccordionDetails>
                    <TextField
                      type="string"
                      id="terminal-path"
                      label="Path"
                      size="small"
                      variant="outlined"
                      fullWidth
                      onChange={(e) => setTerminalPath(`${e.target.value}`)}
                      value={launchCfg.params.terminal.path}
                      disabled={!launchCfg.params.terminal.enable}
                    />
                    <TextField
                      type="number"
                      id="terminal-port"
                      label="Port"
                      size="small"
                      variant="outlined"
                      fullWidth
                      onChange={(e) => setTerminalPort(Number(`${e.target.value}`))}
                      value={launchCfg.params.terminal.port}
                      disabled={!launchCfg.params.terminal.enable}
                    />
                  </AccordionDetails>
                </Accordion>
                {launchCfg.params.rosVersion === "1" && (
                  <Accordion>
                    <AccordionSummary
                      expandIcon={<ExpandMoreIcon />}
                      aria-controls="discovery_panel-content"
                      id="master-uri-header"
                      sx={{ pl: 0 }}
                    >
                      <Stack direction="row">
                        <FormGroup
                          aria-label="position"
                          row
                          onClick={(event) => {
                            event.stopPropagation();
                          }}
                        >
                          <FormControlLabel
                            control={
                              <Checkbox
                                size="small"
                                checked={launchCfg.params.ros1MasterUri.enable}
                                onChange={(event) => {
                                  launchCfg.params.ros1MasterUri.enable = event.target.checked;
                                  updateStartParameter();
                                }}
                              />
                            }
                            label={
                              <Tooltip
                                title={"The new ROS_MASTER_URI is prefixed when system nodes are started."}
                                placement="bottom"
                                disableInteractive
                              >
                                <Typography>ROS_MASTER_URI</Typography>
                              </Tooltip>
                            }
                            labelPlacement="end"
                          />
                        </FormGroup>
                        <Stack direction="column" sx={{ display: "grid", alignContent: "center" }}>
                          <Typography
                            noWrap
                            variant="body2"
                            sx={{
                              color: grey,
                              fontWeight: "inherit",
                              flexGrow: 1,
                              ml: 0.5,
                            }}
                          >
                            {`${launchCfg.params.ros1MasterUri.uri}`}
                          </Typography>
                        </Stack>
                      </Stack>
                    </AccordionSummary>
                    <AccordionDetails>
                      <Stack direction="column" divider={<Divider orientation="vertical" />}>
                        <Tooltip
                          title={
                            <>
                              <Typography variant="body2">Enter: save entry</Typography>
                              <Typography variant="body2">Delete: remove selected entry from options list</Typography>
                            </>
                          }
                          placement="bottom"
                          disableInteractive
                        >
                          <Autocomplete
                            disableListWrap
                            handleHomeEndKeys={false}
                            autoHighlight
                            value={inputMasterUri}
                            options={optionsMasterUri}
                            isOptionEqualToValue={(option, value) =>
                              option === value || (option === "http://{HOST}:11311" && value === "default")
                            }
                            getOptionLabel={(option) => option}
                            onInputChange={(_e, newValue) => {
                              setMasterUri(newValue);
                              setInputMasterUri(newValue);
                            }}
                            size="small"
                            fullWidth
                            freeSolo
                            renderInput={(params) => (
                              <TextField
                                {...params}
                                // label="ROS_MASTER_URI"
                                variant="outlined"
                                onKeyDown={(e) => {
                                  if (e.key === "Enter" && optionsMasterUri.indexOf(inputMasterUri) === -1) {
                                    // add to options
                                    setOptionsMasterUri((prev) => [
                                      ...prev.filter((item) => item !== inputMasterUri),
                                      inputMasterUri,
                                    ]);
                                  }
                                  if (e.key === "Delete") {
                                    // remove entry from options
                                    setOptionsMasterUri((prev) => [
                                      ...prev.filter(
                                        (item) => item !== inputMasterUri || item === "http://{HOST}:11311"
                                      ),
                                    ]);
                                  }
                                }}
                              />
                            )}
                          />
                        </Tooltip>
                      </Stack>
                    </AccordionDetails>
                  </Accordion>
                )}
                <Divider />
                <Box sx={{ flexGrow: 1, minWidth: 0, overflowX: "auto" }}>{createWorkspaceSelector}</Box>
                <Divider />
                <Box sx={{ flexGrow: 1, minWidth: 0, overflowX: "auto" }}>{createRMWSelector}</Box>

                {launchCfg.params.rmw.current === "rmw_zenoh_cpp" && (
                  <Box>
                    <Box sx={{ flexGrow: 1, minWidth: 0, overflowX: "auto" }}>{createZenohEnvSelector}</Box>

                    {(launchCfg.params.rmw.zenoh.overrideEnv !== "multicast" ||
                      !ZENOH_SELECTIONS.includes(
                        launchCfg.params.rmw.zenoh.overrideEnv as (typeof ZENOH_SELECTIONS)[number]
                      )) && (
                      <Stack direction="column" spacing={0.5}>
                        <FormGroup
                          aria-label="position"
                          row
                          sx={{ "&:hover": { backgroundColor: (theme) => theme.palette.action.hover } }}
                        >
                          <FormControlLabel
                            control={
                              <Checkbox
                                size="small"
                                checked={!!launchCfg.params.rmw.zenoh.startDaemon}
                                onChange={(event) => {
                                  launchCfg.params.rmw.zenoh.startDaemon = event.target.checked;
                                  updateStartParameter();
                                }}
                              />
                            }
                            label={"start zenoh daemon"}
                            labelPlacement="end"
                          />
                          {!!launchCfg.params.rmw.zenoh.startDaemon && !showZenohEnvWarning && (
                            <Tooltip
                              title="ZENOH_CONFIG_OVERRIDE may change the daemon configuration."
                              placement="top"
                              disableInteractive
                            >
                              <Stack
                                direction="row"
                                spacing={0.5}
                                sx={{
                                  px: 0.75,
                                  py: 0.25,
                                  borderRadius: 1,
                                  color: (theme) => theme.palette.info.dark,
                                  alignItems: "center",
                                }}
                              >
                                <InfoOutlinedIcon fontSize="inherit" />
                                <Typography variant="caption" sx={{ fontWeight: "bold" }}>
                                  Make sure that ZENOH_CONFIG_OVERRIDE is unset or set correctly
                                </Typography>
                              </Stack>
                            </Tooltip>
                          )}

                          {!!launchCfg.params.rmw.zenoh.startDaemon && showZenohEnvWarning && (
                            <Alert
                              severity="warning"
                              variant="outlined"
                              sx={{ mt: 1, mb: 1, "& .MuiAlert-message": { minWidth: 0, width: "100%" } }}
                              action={<CopyButton value={zenohConfigOverrideEnv as string} fontSize="inherit" />}
                            >
                              <AlertTitle sx={{ mb: 0.5 }}>ZENOH_CONFIG_OVERRIDE is set in the environment</AlertTitle>
                              <Typography variant="body2">
                                The environment variable may conflict with the zenoh override configuration selected
                                above.
                              </Typography>
                              <Typography
                                variant="body2"
                                component="pre"
                                sx={{
                                  fontFamily: "monospace",
                                  mt: 0.5,
                                  p: 1,
                                  borderRadius: 1,
                                  backgroundColor: (theme) => theme.palette.action.hover,
                                  whiteSpace: "pre-wrap",
                                  wordBreak: "break-word",
                                }}
                              >
                                {zenohConfigOverrideEnv}
                              </Typography>
                            </Alert>
                          )}
                        </FormGroup>
                        {!!launchCfg.params.rmw.zenoh.startDaemon && (
                          <Box sx={{ flexGrow: 1, minWidth: 0, overflowX: "auto" }}>{createZenohDaemonEnvSelector}</Box>
                        )}
                      </Stack>
                    )}
                  </Box>
                )}
                {launchCfg.params.rmw.current === "rmw_cyclonedds_cpp" && (
                  <Stack direction="column">
                    <Box sx={{ flexGrow: 1, minWidth: 0, overflowX: "auto" }}>{createCycloneEnvSelector}</Box>
                    {selectedCycloneEnv && (
                      <Stack direction="column">
                        <Autocomplete
                          id="autocomplete-cyclone-allow-multicast"
                          size="small"
                          autoHighlight
                          freeSolo={false}
                          fullWidth
                          handleHomeEndKeys={false}
                          options={CYCLONE_ALLOW_MULTICAST}
                          value={cycloneAllowMulticast}
                          sx={{ minWidth: 250 }} // optional: horizontales Scrollen erlauben
                          renderInput={(params) => (
                            <TextField {...params} variant="standard" label="cyclone allow multicast" />
                          )}
                          onInputChange={(_event, newInputValue) => {
                            setCycloneAllowMulticast(newInputValue as CycloneAllowMulticast);
                          }}
                        />
                        <Autocomplete
                          id="autocomplete-cyclone-max-participants"
                          size="small"
                          autoHighlight
                          freeSolo
                          fullWidth
                          handleHomeEndKeys={false}
                          options={CYCLONE_MAX_PARTICIPANTS}
                          value={cycloneMaxParticipants}
                          sx={{ minWidth: 250 }} // optional: horizontales Scrollen erlauben
                          renderInput={(params) => (
                            <TextField {...params} variant="standard" label="cyclone max participants" />
                          )}
                          onInputChange={(_event, newInputValue) => {
                            setCycloneMaxParticipants(newInputValue as CycloneMaxParticipants);
                          }}
                        />
                      </Stack>
                    )}
                  </Stack>
                )}
                {launchCfg.params.rmw.current === "rmw_fastrtps_cpp" && createEnvOverride}
                {launchCfg.params.rmw.current === "rmw_connextdds" && createEnvOverride}
              </Stack>
              <Divider />
              <AccordionAdv
                disabled={!window.commandExecutor}
                expanded={startCmdInfoExpanded}
                onChange={(_event, expanded) => {
                  setStartCmdInfoExpanded(expanded);
                }}
              >
                <AccordionSummary
                  // no expandIcon: the chevron on the left is the only indicator
                  aria-controls="start-commands"
                  id="start-commands"
                  sx={{ pl: 0, paddingBottom: 0 }}
                >
                  <Stack direction="row" spacing="0.3em" sx={{ alignItems: "center" }}>
                    <ChevronRightIcon
                      fontSize="inherit"
                      sx={{
                        // rotate 90° when expanded (right = closed, down = open)
                        transform: startCmdInfoExpanded ? "rotate(90deg)" : "rotate(0deg)",
                        transition: (theme) =>
                          theme.transitions.create("transform", { duration: theme.transitions.duration.shortest }),
                      }}
                    />
                    <Typography variant="subtitle1">Start commands:</Typography>
                  </Stack>
                </AccordionSummary>
                <AccordionDetails>
                  <Stack
                    direction="column"
                    // divider={<Divider orientation="horizontal" />}
                  >
                    {launchCfg.params.daemon.enable && (
                      <Stack direction="row">
                        <Stack spacing={1}>
                          <CopyButton value={startCmdDaemon} fontSize="inherit" />
                          <Tooltip title="copy only environment prefix" disableInteractive>
                            <span>
                              <CopyButton value={startCmdZenohOverride} fontSize="0.7em" />
                            </span>
                          </Tooltip>
                        </Stack>
                        <Typography
                          variant="body2"
                          component="pre"
                          sx={{
                            fontFamily: "monospace",
                            padding: 1,
                            borderRadius: 1,
                            overflowWrap: "break-word",
                            wordBreak: "break-word",
                            whiteSpace: "pre-wrap",
                          }}
                        >
                          {startCmdDaemon}
                        </Typography>
                      </Stack>
                    )}
                    {launchCfg.params.discovery.enable && (
                      <Stack direction="row" sx={{ alignItems: "start" }}>
                        <CopyButton value={startCmdDiscovery} fontSize="inherit" />
                        <Typography
                          variant="body2"
                          component="pre"
                          sx={{
                            fontFamily: "monospace",
                            padding: 1,
                            borderRadius: 1,
                            overflowWrap: "break-word",
                            wordBreak: "break-word",
                            whiteSpace: "pre-wrap",
                          }}
                        >
                          {startCmdDiscovery}
                        </Typography>
                      </Stack>
                    )}
                    {launchCfg.params.terminal.enable && (
                      <Stack direction="row" sx={{ alignItems: "start" }}>
                        <CopyButton value={startCmdTtyd} fontSize="inherit" />
                        <Typography
                          variant="body2"
                          component="pre"
                          sx={{
                            fontFamily: "monospace",
                            padding: 1,
                            borderRadius: 1,
                            overflowWrap: "break-word",
                            wordBreak: "break-word",
                            whiteSpace: "pre-wrap",
                          }}
                        >
                          {startCmdTtyd}
                        </Typography>
                      </Stack>
                    )}
                    {startCmdZenohDaemon && (
                      <Stack direction="row" sx={{ alignItems: "start" }}>
                        <CopyButton value={startCmdZenohDaemon} fontSize="inherit" />
                        <Typography
                          variant="body2"
                          component="pre"
                          sx={{
                            fontFamily: "monospace",
                            padding: 1,
                            borderRadius: 1,
                            overflowWrap: "break-word",
                            wordBreak: "break-word",
                            whiteSpace: "pre-wrap",
                          }}
                        >
                          {startCmdZenohDaemon}
                        </Typography>
                      </Stack>
                    )}
                  </Stack>
                </AccordionDetails>
              </AccordionAdv>
            </Stack>
          )}
        </Stack>
      </Stack>{" "}
    </Stack>
  );
}
