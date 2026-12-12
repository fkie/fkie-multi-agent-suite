import DeleteForeverIcon from "@mui/icons-material/DeleteForever";
import EditNoteIcon from "@mui/icons-material/EditNote";
import RemoveCircleOutlinedIcon from "@mui/icons-material/RemoveCircleOutlined";
import StarIcon from "@mui/icons-material/Star";
import StarOutlinedIcon from "@mui/icons-material/StarOutlined";
import StorageOutlinedIcon from "@mui/icons-material/StorageOutlined";
import {
  Alert,
  Autocomplete,
  Box,
  Button,
  ButtonGroup,
  CircularProgress,
  Divider,
  FormControl,
  IconButton,
  Stack,
  TextField,
  Tooltip,
  Typography,
} from "@mui/material";
import { useCallback, useEffect, useMemo, useRef, useState } from "react";
import { useSetting } from "@/lib/app-settings/renderer";
import ProviderSelector from "@/renderer/components/UI/ProviderSelector";
import { useLoggingActions } from "@/renderer/context/LoggingContext";
import { useNavigationContext } from "@/renderer/hooks/useNavigationContext";
import { useRosContext } from "@/renderer/hooks/useRosContext";
import { TRunNodeHistoryEntry, useRunNodeHistory } from "@/renderer/hooks/useRunNodeHistory";
import { Provider } from "@/renderer/providers";
import { delay } from "@/renderer/utils";
import { CmdTypes } from "@/types";

/** ROS 2 name rule for a single node name or namespace segment */
const NAME_REGEX = /^[A-Za-z_][A-Za-z0-9_]*$/;

/** Number of attempts to find the log file of the started node */
const LOG_POLL_ATTEMPTS = 5;
const LOG_POLL_DELAY_MS = 1000;

/** True if the provider is connected and runs ROS 2 (module level: stable reference for ProviderSelector). */
export function isRunNodeCapable(provider: Provider): boolean {
  return provider.isAvailable() && provider.rosState.ros_version === "2";
}

/** Splits a command line into arguments, supports single and double quotes. */
export function splitArgs(input: string): { args: string[]; error?: string } {
  const args: string[] = [];
  let current = "";
  let quote: string | null = null;
  let hasToken = false;
  for (let i = 0; i < input.length; i += 1) {
    const ch = input[i];
    if (quote) {
      if (ch === quote) {
        quote = null;
      } else if (ch === "\\" && quote === '"' && (input[i + 1] === '"' || input[i + 1] === "\\")) {
        i += 1;
        current += input[i];
      } else {
        current += ch;
      }
    } else if (ch === '"' || ch === "'") {
      quote = ch;
      hasToken = true;
    } else if (/\s/.test(ch)) {
      if (hasToken) {
        args.push(current);
        current = "";
        hasToken = false;
      }
    } else {
      current += ch;
      hasToken = true;
    }
  }
  if (quote) return { args: [], error: "unterminated quote" };
  if (hasToken) args.push(current);
  return { args };
}

function parseNamespace(ns: string): { segments: string[]; valid: boolean } {
  const segments = ns
    .split("/")
    .map((s) => s.trim())
    .filter((s) => s.length > 0);
  return { segments, valid: segments.every((s) => NAME_REGEX.test(s)) };
}

interface RunNodePanelProps {
  providerId?: string;
}

export default function RunNodePanel(props: RunNodePanelProps): React.JSX.Element {
  const { providerId = "" } = props;
  const logCtx = useLoggingActions();
  const rosCtx = useRosContext();
  const navCtx = useNavigationContext();
  const [colorizeHosts] = useSetting<boolean>("colorizeHosts");
  const { entries: history, addEntry, updateMeta, deleteEntry, deleteNonFavorites } = useRunNodeHistory();

  const [currentProviderId, setCurrentProviderId] = useState<string>(providerId);
  const [packageName, setPackageName] = useState<string>("");
  const [binary, setBinary] = useState<string>("");
  const [nodeName, setNodeName] = useState<string>("");
  const [namespace, setNamespace] = useState<string>("");
  const [args, setArgs] = useState<string>("");
  const [rosArgs, setRosArgs] = useState<string>("");
  const [prefix, setPrefix] = useState<string>("");

  const [packageOptions, setPackageOptions] = useState<string[]>([]);
  const [executableOptions, setExecutableOptions] = useState<string[]>([]);
  const [loadingPackages, setLoadingPackages] = useState<boolean>(false);
  const [attempted, setAttempted] = useState<boolean>(false);
  const [submitting, setSubmitting] = useState<boolean>(false);
  const [statusText, setStatusText] = useState<string>("");
  const [historyEditMode, setHistoryEditMode] = useState<boolean>(false);

  const mountedRef = useRef<boolean>(true);
  useEffect(() => {
    mountedRef.current = true;
    return () => {
      mountedRef.current = false;
    };
  }, []);

  const provider = currentProviderId ? rosCtx.getProviderById(currentProviderId, true) : undefined;
  const hasCapableProvider = rosCtx.providers.some(isRunNodeCapable);

  useEffect(() => {
    if (history.length === 0) setHistoryEditMode(false);
  }, [history]);

  // load package names of the provider
  useEffect(() => {
    setLoadingPackages(false);
    if (!provider) {
      setPackageOptions([]);
      return undefined;
    }
    let cancelled = false;
    const load = async (): Promise<void> => {
      let list = provider.packages;
      if (list.length === 0) {
        setLoadingPackages(true);
        try {
          list = await provider.getPackageList(false);
        } finally {
          if (!cancelled) setLoadingPackages(false);
        }
      }
      if (cancelled) return;
      setPackageOptions(Array.from(new Set(list.map((p) => p.name))).sort());
    };
    load().catch((error) => {
      console.warn("[RunNodePanel] could not load packages:", error);
    });
    return () => {
      cancelled = true;
    };
  }, [provider]);

  // load executables of the selected package
  useEffect(() => {
    const pkg = packageName.trim();
    if (!provider || !pkg || !packageOptions.includes(pkg)) {
      setExecutableOptions([]);
      return undefined;
    }
    let cancelled = false;
    provider
      .getPackageExecutables(pkg)
      .then((list) => {
        if (!cancelled) setExecutableOptions([...list].sort());
      })
      .catch((error) => {
        console.warn("[RunNodePanel] could not load executables:", error);
      });
    return () => {
      cancelled = true;
    };
  }, [provider, packageName, packageOptions]);

  // validation
  const nsInfo = useMemo(() => parseNamespace(namespace), [namespace]);
  const errors = useMemo(() => {
    const name = nodeName.trim();
    let nameError = "";
    if (!name) nameError = "required";
    else if (!NAME_REGEX.test(name)) nameError = "invalid name (letters, digits, underscore)";
    return {
      packageName: packageName.trim() ? "" : "required",
      binary: binary.trim() ? "" : "required",
      nodeName: nameError,
      namespace: nsInfo.valid ? "" : "invalid namespace",
    };
  }, [packageName, binary, nodeName, nsInfo.valid]);
  const hasErrors = Object.values(errors).some((e) => e.length > 0);

  /** Required errors appear after the first start attempt, format errors immediately. */
  const showError = (field: keyof typeof errors, value: string): string =>
    attempted || value.length > 0 ? errors[field] : "";

  const fromHistory = useCallback((entry: TRunNodeHistoryEntry): void => {
    setPackageName(entry.packageName);
    setBinary(entry.binary);
    setNodeName(entry.nodeName);
    setNamespace(entry.namespace);
    setArgs(entry.args);
    setRosArgs(entry.rosArgs);
    setPrefix(entry.prefix);
  }, []);

  /** Polls for the log file of the started node (registration needs some time). */
  async function waitForLog(prov: Provider, fullName: string): Promise<boolean> {
    for (let attempt = 1; attempt <= LOG_POLL_ATTEMPTS; attempt += 1) {
      await delay(LOG_POLL_DELAY_MS);
      const reply = await prov.getLogPaths([fullName]);
      if (reply.success && reply.paths.length > 0) return true;
      console.debug(`[RunNodePanel] log of ${fullName} not found, attempt ${attempt}/${LOG_POLL_ATTEMPTS}`);
    }
    return false;
  }

  async function handleStart(): Promise<void> {
    setAttempted(true);
    if (!provider || !isRunNodeCapable(provider)) {
      logCtx.warn("No connected ROS 2 provider selected", "", "no provider");
      return;
    }
    if (hasErrors) return;
    const parsedArgs = splitArgs(args);
    const parsedRosArgs = splitArgs(rosArgs);
    if (parsedArgs.error || parsedRosArgs.error) {
      logCtx.warn("Invalid arguments", parsedArgs.error || parsedRosArgs.error || "", "invalid arguments");
      return;
    }

    const name = nodeName.trim();
    const pkg = packageName.trim();
    const bin = binary.trim();
    const fullName = `/${[...nsInfo.segments, name].join("/")}`;

    setSubmitting(true);
    setStatusText(`Starting ${pkg}/${bin} as ${fullName} ...`);
    try {
      await provider.delayRosUpdate();
      const result = await provider.rosRun({
        package: pkg,
        binary: bin,
        name,
        ns: nsInfo.segments.length > 0 ? `/${nsInfo.segments.join("/")}` : undefined,
        args: parsedArgs.args,
        ros_args: parsedRosArgs.args,
        prefix: prefix.trim() || undefined,
      });
      if (!result.result) {
        setStatusText(`Failed: ${result.message}`);
        logCtx.error(`Could not start ${pkg}/${bin} on ${provider.name()}`, `${result.message}`, "run node failed");
        return;
      }

      addEntry({
        label: "",
        favorite: false,
        packageName: pkg,
        binary: bin,
        nodeName: name,
        namespace: nsInfo.segments.join("/"),
        args: args.trim(),
        rosArgs: rosArgs.trim(),
        prefix: prefix.trim(),
        createdAt: Date.now(),
      });
      logCtx.success(`Started ${pkg}/${bin} as ${fullName}`, `${result.message}`, `started ${fullName}`);
      setStatusText(`Started ${fullName}, waiting for the log ...`);

      const logFound = await waitForLog(provider, fullName);
      if (logFound) {
        await navCtx.openTerminal({ type: CmdTypes.LOG, providerId: provider.id, node: fullName });
        setStatusText(`Started ${fullName}`);
      } else {
        setStatusText(`Started ${fullName}, log not found`);
        logCtx.warn(`Log of ${fullName} not found`, "The node may have terminated immediately", "log not found");
      }
    } catch (error) {
      const message = error instanceof Error ? error.message : String(error);
      setStatusText(`Failed: ${message}`);
      logCtx.error(`Could not start ${pkg}/${bin}`, message, "run node failed");
    } finally {
      if (mountedRef.current) setSubmitting(false);
    }
  }

  function createHistoryButton(entry: TRunNodeHistoryEntry): React.JSX.Element {
    const title = `${entry.packageName}/${entry.binary}${entry.namespace ? ` ns:/${entry.namespace}` : ""}`;
    return (
      <Tooltip key={`run-history-button-${entry.id}`} title={title} placement="right" disableInteractive>
        <Button
          onClick={(event) => {
            fromHistory(entry);
            event.stopPropagation();
          }}
          startIcon={<StorageOutlinedIcon />}
          size="small"
          sx={{ justifyContent: "flex-start", textTransform: "none" }}
        >
          {/* Ellipsis only works on a block-like child, not on the raw text node */}
          <Box component="span" sx={{ overflow: "hidden", textOverflow: "ellipsis", whiteSpace: "nowrap" }}>
            {entry.label || entry.nodeName}
          </Box>
        </Button>
      </Tooltip>
    );
  }

  function createHistoryEditItem(entry: TRunNodeHistoryEntry): React.JSX.Element {
    return (
      <Stack key={`run-history-edit-${entry.id}`} direction="row" spacing="0.5em">
        <Tooltip title="favorite entries are not automatically deleted" placement="bottom" disableInteractive>
          <IconButton
            onClick={(event) => {
              updateMeta(entry.id, { favorite: !entry.favorite });
              event.stopPropagation();
            }}
            size="small"
          >
            {entry.favorite ? <StarIcon sx={{ color: "orange" }} /> : <StarOutlinedIcon />}
          </IconButton>
        </Tooltip>
        <TextField
          variant="standard"
          size="small"
          defaultValue={entry.label || entry.nodeName}
          onBlur={(event) => {
            if (event.target.value && event.target.value !== entry.label) {
              updateMeta(entry.id, { label: event.target.value });
            }
          }}
        />
        <IconButton
          color="error"
          onClick={(event) => {
            deleteEntry(entry.id);
            event.stopPropagation();
          }}
          size="small"
        >
          <RemoveCircleOutlinedIcon />
        </IconButton>
      </Stack>
    );
  }

  const hostStyle = useMemo((): object => {
    if (currentProviderId && colorizeHosts) {
      return {
        flexGrow: 1,
        borderTopStyle: "solid",
        borderTopColor: rosCtx.providerColor(currentProviderId),
        borderTopWidth: "0.3em",
      };
    }
    return { flexGrow: 1 };
  }, [currentProviderId, colorizeHosts, rosCtx]);

  return (
    <Box sx={hostStyle} style={{ height: "100%", overflow: "auto" }}>
      <Stack spacing={1} sx={{ margin: 0.5 }}>
        <FormControl sx={{ m: 1, width: "100%" }} variant="standard">
          <ProviderSelector
            defaultProvider={currentProviderId}
            setSelectedProvider={setCurrentProviderId}
            filter={isRunNodeCapable}
          />
        </FormControl>
        {!hasCapableProvider && (
          <Alert severity="warning" style={{ minWidth: 0 }}>
            No connected ROS 2 provider available.
          </Alert>
        )}

        <Autocomplete
          freeSolo
          size="small"
          options={packageOptions}
          loading={loadingPackages}
          inputValue={packageName}
          onInputChange={(_event, value) => setPackageName(value)}
          renderInput={(params) => (
            <TextField
              {...params}
              label="package"
              variant="standard"
              error={!!showError("packageName", packageName)}
              helperText={showError("packageName", packageName)}
            />
          )}
        />
        <Autocomplete
          freeSolo
          size="small"
          options={executableOptions}
          inputValue={binary}
          onInputChange={(_event, value) => setBinary(value)}
          renderInput={(params) => (
            <TextField
              {...params}
              label="executable"
              variant="standard"
              error={!!showError("binary", binary)}
              helperText={showError("binary", binary)}
            />
          )}
        />
        <Stack direction="row" spacing={1}>
          <TextField
            size="small"
            variant="standard"
            label="node name"
            fullWidth
            value={nodeName}
            onChange={(event) => setNodeName(event.target.value)}
            error={!!showError("nodeName", nodeName)}
            helperText={showError("nodeName", nodeName)}
          />
          <TextField
            size="small"
            variant="standard"
            label="namespace"
            fullWidth
            value={namespace}
            onChange={(event) => setNamespace(event.target.value)}
            error={!!showError("namespace", namespace)}
            helperText={showError("namespace", namespace)}
          />
        </Stack>
        <TextField
          size="small"
          variant="standard"
          label="arguments"
          fullWidth
          value={args}
          onChange={(event) => setArgs(event.target.value)}
        />
        <TextField
          size="small"
          variant="standard"
          label="ROS arguments (after --ros-args)"
          fullWidth
          value={rosArgs}
          onChange={(event) => setRosArgs(event.target.value)}
        />
        <TextField
          size="small"
          variant="standard"
          label="prefix (e.g. gdb -ex run --args)"
          fullWidth
          value={prefix}
          onChange={(event) => setPrefix(event.target.value)}
        />

        <Stack direction="row" spacing={1} sx={{ alignItems: "center" }}>
          {submitting ? (
            <CircularProgress size="1em" />
          ) : (
            <Button variant="outlined" color="primary" onClick={() => void handleStart()} disabled={!provider}>
              Run Node
            </Button>
          )}
          {statusText && (
            <Typography
              variant="body1"
              sx={{ fontFamily: "monospace", fontSize: "0.8em", overflowWrap: "anywhere", wordBreak: "break-word" }}
            >
              {statusText}
            </Typography>
          )}
        </Stack>

        {history.length > 0 && (
          <>
            <Divider />
            <Stack direction="column" spacing={1}>
              <ButtonGroup
                orientation="vertical"
                fullWidth
                size="small"
                sx={{ maxHeight: "30vh", overflowY: "auto", flexWrap: "nowrap" }}
              >
                <Tooltip title="edit history" enterDelay={500}>
                  <Button
                    color="primary"
                    onClick={(event) => {
                      setHistoryEditMode((prev) => !prev);
                      event.stopPropagation();
                    }}
                    size="small"
                  >
                    <EditNoteIcon />
                  </Button>
                </Tooltip>
                {!historyEditMode && history.map((entry) => createHistoryButton(entry))}
              </ButtonGroup>
              {historyEditMode && (
                <Stack direction="column">
                  <Stack direction="row">
                    <Tooltip title="Remove all non-favorite entries" enterDelay={500}>
                      <IconButton
                        color="error"
                        onClick={(event) => {
                          deleteNonFavorites();
                          event.stopPropagation();
                        }}
                        size="small"
                      >
                        <DeleteForeverIcon />
                      </IconButton>
                    </Tooltip>
                  </Stack>
                  {history.map((entry) => createHistoryEditItem(entry))}
                </Stack>
              )}
            </Stack>
          </>
        )}
      </Stack>
    </Box>
  );
}
