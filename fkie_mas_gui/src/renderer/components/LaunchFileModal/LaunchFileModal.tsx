import { useLoggingActions } from "@app-logger/renderer";
import { useAppState } from "@app-settings/renderer";
import DeleteIcon from "@mui/icons-material/Delete";
import LockOutlinedIcon from "@mui/icons-material/LockOutlined";
import MoreHorizIcon from "@mui/icons-material/MoreHoriz";
import {
  Alert,
  AlertTitle,
  Autocomplete,
  Box,
  Button,
  CircularProgress,
  Dialog,
  DialogActions,
  DialogContent,
  DialogTitle,
  IconButton,
  Stack,
  TextField,
  Tooltip,
  Typography,
} from "@mui/material";
import { enqueueSnackbar } from "notistack";
import { HTMLAttributes, useCallback, useEffect, useRef, useState } from "react";
import { useAlwaysCurrentRef } from "@/renderer/hooks/useAlwaysCurrentRef";
import { useRosContext } from "@/renderer/hooks/useRosContext";
import {
  getFileName,
  LaunchArgument,
  LaunchFile,
  LaunchLoadReply,
  LaunchLoadRequest,
  PathItem,
} from "@/renderer/models";
import { getDir } from "@/renderer/models/FileItem";
import { Provider } from "@/renderer/providers";
import { ErrorAlertComponent } from "../UI";
import DraggablePaper from "../UI/DraggablePaper";

type ArgOption = { value: string; deletable: boolean; reason?: string };

interface LaunchArgumentWithHistory extends LaunchArgument {
  history: string[];
}

type TInfoMessage = {
  severity: "success" | "info" | "warning" | "error";
  message?: string;
};

interface LaunchFileModalProps {
  selectedProvider: string | undefined;
  selectedLaunchFile: PathItem;
  setSelectedLaunchFile: (path: PathItem | undefined) => void;
  onLaunchCallback: () => void;
  /** If set, the modal works in reload mode and prefills the dialog with these (currently used) values */
  reloadArgs?: LaunchArgument[];
}

function isPathParam(name: string, value: string): boolean {
  if (!value) {
    return true;
  }
  const lValue = value.toLocaleLowerCase();
  if (["true", "false"].includes(lValue)) {
    return false;
  }
  const lName = name.toLocaleLowerCase();
  if (lName.includes("frame")) {
    return false;
  }
  if (lName.includes("[")) {
    return false;
  }
  return Number.isNaN(Number(value));
}

export default function LaunchFileModal(props: LaunchFileModalProps): React.JSX.Element {
  const {
    selectedProvider = undefined,
    selectedLaunchFile,
    setSelectedLaunchFile,
    onLaunchCallback = (): void => {},
    reloadArgs,
  } = props;

  const rosCtx = useRosContext();
  const logCtx = useLoggingActions();
  const isReload = reloadArgs !== undefined;
  const [open, setOpen] = useState(true);
  const [loading, setLoading] = useState(false);
  const loadingRef = useAlwaysCurrentRef(loading);
  const [selectedLaunch, setSelectedLaunch] = useState<LaunchLoadReply | null>(null);
  const [messageLaunchLoaded, setMessageLaunchLoaded] = useState<TInfoMessage>({
    severity: "info",
  });
  const { value: argHistory, set: setArgHistory } = useAppState<{
    [key: string]: string[];
  }>(
    "packages",
    "args-history",
    {},
    {
      version: 1,
      migrateFrom: {
        localStorageKey: "history:loadLaunchArgs",
      },
      migrate: (oldValue, oldVersion) => {
        if (oldVersion === undefined) {
          return oldValue as { [key: string]: string[] };
        }
        return {};
      },
    }
  );
  const { value: lastOpenPath, set: setLastOpenPath } = useAppState<string>("packages", "last-open-path", "", {
    version: 1,
    migrateFrom: {
      localStorageKey: "lastOpenPath",
    },
  });
  const [currentArgs, setCurrentArgs] = useState<LaunchArgumentWithHistory[]>([]);
  const [scrollBar, setScrollBar] = useState<string>("auto");
  const [lastKey, setLastKey] = useState<string>("");
  // true while the launch file is unloaded only to read its current arguments
  const unloadedRef = useRef(false);
  const booleanWordRegex = /\b(true|false)\b/;

  // Make a request to provider and get Launch attributes like required arguments, status and paths
  // biome-ignore lint/correctness/useExhaustiveDependencies: prevent infinite loop, only want to run this when selectedLaunchFile changes
  const getLaunchFile = useCallback(
    async (file: string): Promise<void> => {
      const provider = rosCtx.getProviderById(selectedProvider || selectedLaunchFile.providerId || "", true);
      if (!provider?.isAvailable()) return;

      if (provider.launchLoadFile) {
        const rosPackage = "";
        const launch = "";
        const path = file;
        const args: LaunchArgument[] = [];
        const forceFirstFile = true;
        const requestArgs = true;
        const masteruri = "";
        const host = "";
        const request = new LaunchLoadRequest(
          rosPackage,
          launch,
          path,
          args,
          forceFirstFile,
          requestArgs,
          masteruri,
          host,
          isReload // request_loaded_args: current arguments of an already loaded file
        );

        setLoading(true);
        let result: LaunchLoadReply = await provider.launchLoadFile(request, false);

        // An old daemon ignores the flag and answers ALREADY_OPEN: legacy path with unload
        if (isReload && result.status.code === "ALREADY_OPEN") {
          logCtx.debug(`Daemon does not support request_loaded_args, unload [${getFileName(path)}] first`);
          if (!(await unloadForArgs(provider, path))) {
            setLoading(false);
            return;
          }
          result = await provider.launchLoadFile(request, false);
        }
        setLoading(false);
        if (!loadingRef.current) return;

        logCtx.debug(`Arguments of [${getFileName(path)}] requested`, `status: ${result.status.code}`);

        if (result.status.code === "ALREADY_OPEN") {
          if (isReload) {
            // should not happen after the unload, never show outdated arguments
            const msg = "Launch file is still loaded, current arguments could not be read";
            setMessageLaunchLoaded({ message: msg, severity: "error" });
            logCtx.error(`Reload of "${getFileName(path)}" failed`, msg, "arguments not re-read");
            return;
          }
          logCtx.warn(`Launch file [${getFileName(path)}] was already loaded`, `File: ${path}`, "already loaded");
          setMessageLaunchLoaded({ message: "Launch file was already loaded", severity: "warning" });
          setOpen(false);
          onLaunchCallback();
          provider.updateLaunchContent();
          return;
        }

        if (result.status.code === "PARAMS_REQUIRED") {
          setSelectedLaunch(() => result);

          // current values by name; removed arguments are dropped, new ones keep their default
          const currentValues = new Map<string, string>((reloadArgs ?? []).map((a) => [a.name, a.value as string]));

          const argList: LaunchArgumentWithHistory[] = [];
          for (const arg of result.args ?? []) {
            const previous = currentValues.get(arg.name);
            const hasPrevious = previous !== undefined && previous !== null && `${previous}` !== "";
            const argValue: string = hasPrevious
              ? `${previous}`
              : !arg.value
                ? (arg.default_value as string)
                : arg.value;
            let historyList = argHistory[arg.name] ?? [];
            historyList = [...new Set([...historyList, argValue])];
            if (historyList.length === 1) {
              if (`${argValue}`.toLocaleLowerCase().localeCompare("true") === 0) {
                historyList.push("False");
              } else if (`${argValue}`.toLocaleLowerCase().localeCompare("false") === 0) {
                historyList.push("True");
              }
            }
            argList.push({
              name: arg.name,
              value: argValue || "",
              history: historyList,
              choices: arg.choices,
              default_value: undefined,
              description: undefined,
            });
          }
          setCurrentArgs(argList);
          setMessageLaunchLoaded({ severity: "info" });
          return; // keep the dialog open, the user has to confirm
        }

        if (result.status.code === "OK") {
          // the file has no (required) arguments anymore and is loaded again
          unloadedRef.current = false;
          setOpen(false);
          setSelectedLaunch(null);
          logCtx.success(`Launch file [${getFileName(path)}] loaded`, `File: ${path}`, "launch file loaded");
          onLaunchCallback();
          provider.updateLaunchContent();
          return;
        }

        if (result.status.code === "ERROR" || result.status.code === "CONNECTION_ERROR") {
          setMessageLaunchLoaded({
            message: result.status.message,
            severity: "error",
          });
          logCtx.error(
            `Error on load "${getFileName(path)}"`,
            `Error message: ${result.status.message}`,
            result.status.message
          );
          return;
        }

        setOpen(true);
      } else {
        logCtx.error(
          `The provider [${selectedProvider}] does not support [launchLoadFile]`,
          "Please check your provider configuration",
          "not supported by provider"
        );
      }
    },
    [argHistory, rosCtx.initialized, rosCtx.providers, selectedProvider, selectedLaunchFile, reloadArgs]
  );

  /** Legacy fallback for daemons without request_loaded_args: unload the file to read its arguments. */
  const unloadForArgs = useCallback(
    async (provider: Provider, path: string): Promise<boolean> => {
      try {
        const unload = await provider.launchUnloadFile(
          new LaunchFile(path, provider.rosState.masteruri ?? "", provider.host())
        );
        const code = unload?.status?.code;
        if (code !== "OK" && code !== "FILE_NOT_FOUND") {
          const msg = `Could not unload launch file: ${unload?.status?.message ?? code ?? "no reply"}`;
          setMessageLaunchLoaded({ message: msg, severity: "error" });
          logCtx.error(`Reload of "${getFileName(path)}" failed`, msg, "reload failed");
          return false;
        }
        unloadedRef.current = code === "OK";
        return true;
      } catch (error: unknown) {
        setMessageLaunchLoaded({ message: `Could not unload launch file: ${error}`, severity: "error" });
        logCtx.error(`Reload of "${getFileName(path)}" failed`, `${error}`, "reload failed");
        return false;
      }
    },
    [logCtx]
  );

  // The user clicked on launch, fill arguments a make a request to provider
  // biome-ignore lint/correctness/useExhaustiveDependencies: only want to run this when selectedLaunchFile changes
  const launchSelectedFile = useCallback(async (): Promise<void> => {
    setOpen(false);
    if (!selectedLaunch) return;

    const provider = rosCtx.getProviderById(selectedProvider || selectedLaunchFile.providerId || "", true);
    if (!provider?.isAvailable()) return;

    if (provider.launchLoadFile) {
      const rosPackage = "";
      const launch = "";
      const path =
        selectedLaunch.paths && selectedLaunch.paths.length > 0 ? selectedLaunch.paths[0] : selectedLaunchFile.path;
      const forceFirstFile = true;
      const requestArgs = false;

      const args: LaunchArgument[] = [];

      for (const arg of currentArgs) {
        args.push(new LaunchArgument(arg.name, arg.value));
        let hList: string[] = argHistory[arg.name];
        if (hList !== undefined) {
          hList = hList.filter((value) => value != null && `${value}`.length > 0 && value !== arg.value);
        } else {
          hList = [];
        }
        hList.unshift(arg.value);
        hList = hList.slice(0, 10);
        argHistory[arg.name] = hList;
      }
      setArgHistory({ ...argHistory });

      // reload mode: delegate to the context, it handles logging, snackbars and changed nodes
      if (isReload) {
        // the file was unloaded to read its arguments -> plain load instead of reload
        const wasUnloaded = unloadedRef.current;
        unloadedRef.current = false;
        try {
          await rosCtx.reloadLaunchFile(provider.id, path, args, { alreadyUnloaded: wasUnloaded });
        } catch (error: unknown) {
          logCtx.error(`Reload of "${getFileName(path)}" failed`, `${error}`, "reload failed");
        }
        setSelectedLaunch(null);
        setSelectedLaunchFile(undefined);
        onLaunchCallback();
        return;
      }

      const request = new LaunchLoadRequest(
        rosPackage,
        launch,
        path,
        args,
        forceFirstFile,
        requestArgs,
        provider.rosState.masteruri ? provider.rosState.masteruri : "",
        provider.host()
      );

      setLoading(true);
      const resultLaunchLoadFile = await provider.launchLoadFile(request, false);
      setLoading(false);

      if (!resultLaunchLoadFile) {
        logCtx.error(
          "Invalid response for [launchLoadFile], check DAEMON screen output",
          "Please check your provider configuration",
          "not supported by provider"
        );
      } else if (resultLaunchLoadFile.status.code === "OK") {
        if (resultLaunchLoadFile.status.message) {
          logCtx.warn(
            `Launch file [${getFileName(path)}] loaded with warnings`,
            `File: ${path}\n${resultLaunchLoadFile.status.message}`,
            "loaded with warnings"
          );
        } else {
          logCtx.success(`Launch file [${getFileName(path)}] loaded`, `File: ${path}`, "launch file loaded");
        }
      } else if (resultLaunchLoadFile.status.code === "PARAMS_REQUIRED") {
        setMessageLaunchLoaded({
          message: "Please fill all arguments",
          severity: "info",
        });
      } else {
        setMessageLaunchLoaded({
          message: `Could not load file: ${resultLaunchLoadFile.status.message}`,
          severity: "error",
        });
        enqueueSnackbar(`Could not load file: ${path}`, {
          persist: true,
          anchorOrigin: { vertical: "top", horizontal: "right" },
          preventDuplicate: true,
          content: (key, message) => (
            <ErrorAlertComponent id={key} message={message} details={`${resultLaunchLoadFile.status.message}`} />
          ),
        });
        logCtx.error(
          `Could not load file: "${path}"`,
          `Error message: ${resultLaunchLoadFile.status.message}`,
          "could not load file"
        );
      }
    } else {
      logCtx.error(
        `The provider [${selectedProvider}] does not support [launchLoadFile]`,
        "Please check your provider configuration",
        "not supported by provider"
      );
    }

    setSelectedLaunch(null);
    setSelectedLaunchFile(undefined);
    onLaunchCallback();
  }, [currentArgs, argHistory, selectedLaunch, selectedProvider, logCtx.success, setSelectedLaunchFile, setArgHistory]);

  // biome-ignore lint/correctness/useExhaustiveDependencies: only want to run this when selectedLaunchFile changes
  useEffect(() => {
    if (selectedLaunchFile) setOpen(true);
    getLaunchFile(selectedLaunchFile.path);
  }, [selectedLaunchFile]);

  /** Reload mode only: if the file was unloaded to read its arguments, load it again with the old arguments. */
  const restoreUnloadedLaunch = useCallback(async (): Promise<void> => {
    if (!isReload || !unloadedRef.current) return;
    unloadedRef.current = false;
    const providerId = selectedProvider || selectedLaunchFile.providerId || "";
    try {
      await rosCtx.reloadLaunchFile(providerId, selectedLaunchFile.path, reloadArgs, { alreadyUnloaded: true });
    } catch (error: unknown) {
      logCtx.error(
        `Could not restore launch file "${getFileName(selectedLaunchFile.path)}"`,
        `${error}`,
        "restore failed"
      );
    }
  }, [isReload, selectedProvider, selectedLaunchFile, reloadArgs, rosCtx, logCtx]);

  function handleClose(reason: "backdropClick" | "escapeKeyDown" | "confirmed" | "cancel"): void {
    if (reason && reason === "backdropClick") return;
    setOpen(false);
    void restoreUnloadedLaunch();
  }

  // Build options per arg: declared choices (locked) + history entries (deletable)
  const buildOptions = (arg: LaunchArgumentWithHistory): ArgOption[] => {
    const seen = new Set<string>();
    const result: ArgOption[] = [];

    for (const choice of arg.choices ?? []) {
      if (choice && !seen.has(choice)) {
        seen.add(choice);
        result.push({
          value: choice,
          deletable: false,
          reason: "Declared as 'choice' in the launch file - cannot be removed.",
        });
      }
    }
    for (const entry of arg.history) {
      if (entry && !seen.has(entry)) {
        seen.add(entry);
        result.push({ value: entry, deletable: true });
      }
    }
    return result;
  };

  // Remove an entry from history AND from choices, reset the value if needed
  const deleteHistoryOption = useCallback(
    (argName: string, option: string): void => {
      setCurrentArgs((prev) =>
        prev.map((arg) => {
          if (arg.name !== argName) return arg;
          const history = arg.history.filter((value) => value !== option);
          const choices = arg.choices?.filter((value) => value !== option);
          const value = arg.value === option ? (history[0] ?? choices?.[0] ?? "") : arg.value;
          return { ...arg, history, choices, value };
        })
      );

      setArgHistory((prev) => {
        const next: Record<string, string[]> = {};
        for (const [key, value] of Object.entries(prev ?? {})) {
          const list = key === argName ? value.filter((val) => val !== option) : value;
          if (list.length > 0) next[key] = list;
        }
        return next;
      });
    },
    [setArgHistory]
  );

  const openFileDialog = useCallback(
    async (argName: string, argValue: string, openDirectory: boolean): Promise<void> => {
      let defaultPath = lastOpenPath;
      if (!defaultPath && argValue.startsWith("/")) {
        defaultPath = argValue;
      }
      const filePath = openDirectory
        ? await window.dialogManager?.openDirectory(defaultPath)
        : await window.dialogManager?.openFile(defaultPath);
      if (filePath) {
        setLastOpenPath(filePath);
        setCurrentArgs(
          currentArgs.map((arg) => {
            if (arg.name === argName) {
              arg.value = filePath;
            }
            return arg;
          })
        );
      }
    },
    [currentArgs, lastOpenPath, setLastOpenPath]
  );

  // Immutable update; persist "lastOpenPath" only on committed selections
  const updateArgValue = useCallback(
    (argName: string, newValue: string, commit: boolean): void => {
      setCurrentArgs((prev) => prev.map((item) => (item.name === argName ? { ...item, value: newValue } : item)));
      if (commit && isPathParam(argName, newValue)) {
        setLastOpenPath(newValue);
      }
    },
    [setLastOpenPath]
  );

  return (
    <Dialog
      open={open}
      onClose={(reason: "backdropClick" | "escapeKeyDown") => handleClose(reason)}
      fullWidth
      scroll="paper"
      PaperComponent={DraggablePaper}
      aria-labelledby="draggable-dialog-title"
      sx={{
        // Anchor the paper at the top so growing content only expands downwards
        "& .MuiDialog-container": {
          alignItems: "flex-start",
        },
      }}
      slotProps={{
        paper: {
          sx: {
            mt: "8vh",
            maxHeight: "84vh",
          },
        },
      }}
      onKeyUp={(event) => {
        if (lastKey === "Enter") {
          launchSelectedFile();
        } else setLastKey(event.key);
      }}
      onMouseUp={() => setLastKey("")}
    >
      <DialogTitle className="draggable-dialog-title" style={{ cursor: "move" }} id="draggable-dialog-title">
        {isReload ? "Reload launch file" : "Launch file"}
      </DialogTitle>
      <DialogContent sx={{ overflow: scrollBar }}>
        {selectedLaunch?.paths && selectedLaunch.paths.length > 0 && (
          <Stack sx={{ paddingBottom: 1 }}>
            <Typography variant="body2" sx={{ color: "grey", wordBreak: "break-all", overflow: "hidden" }}>
              {getDir(selectedLaunch.paths[0])}/<b>{getFileName(selectedLaunch.paths[0])}</b>
            </Typography>
          </Stack>
        )}
        {loading && (
          <Stack sx={{ py: 4, alignItems: "center", justifyContent: "center" }}>
            <CircularProgress />
            <Typography variant="body2" sx={{ mt: 1 }}>
              Requesting launch parameter...
            </Typography>
          </Stack>
        )}
        {!loading && selectedLaunch && (
          <Stack>
            <Stack>
              {currentArgs.map((arg) => {
                const options = buildOptions(arg);
                const optionValues = options.map((o) => o.value);
                return (
                  <Stack key={`stack-launch-load-${arg.name}`} direction="row">
                    <Autocomplete
                      key={`autocomplete-launch-load-${arg.name}`}
                      size="small"
                      fullWidth
                      freeSolo // allow arbitrary user input
                      autoSelect={false}
                      clearOnBlur={false}
                      selectOnFocus
                      autoHighlight
                      disableListWrap
                      handleHomeEndKeys={false}
                      options={optionValues}
                      inputValue={arg.value}
                      getOptionLabel={(option) => `${option}`}
                      value={arg.value}
                      renderInput={(params) => (
                        <TextField
                          {...params}
                          label={arg.name}
                          sx={{ color: "info" }}
                          variant="outlined"
                          margin="dense"
                          size="small"
                          error={booleanWordRegex.test(arg.value)}
                          helperText={
                            booleanWordRegex.test(arg.value)
                              ? "Use uppercase True/False, otherwise some eval statements may fail."
                              : ""
                          }
                        />
                      )}
                      renderOption={(optionProps, option) => {
                        const entry = options.find((o) => o.value === option);
                        const deletable = entry?.deletable ?? false;
                        // Reason shown instead of the delete button for non-removable entries
                        const reason =
                          entry?.reason ?? "This value is declared in the launch file and cannot be removed.";
                        return (
                          <Stack
                            {...(optionProps as HTMLAttributes<HTMLDivElement>)}
                            key={option}
                            direction="row"
                            sx={{ alignItems: "center" }}
                          >
                            <Typography sx={{ overflowWrap: "anywhere", width: "stretch" }}>{option}</Typography>
                            {/* Only history entries can be removed, declared choices stay */}
                            {deletable ? (
                              <IconButton
                                component="label"
                                size="small"
                                onMouseDown={(event) => {
                                  // prevent the option from being selected by the Autocomplete
                                  event.preventDefault();
                                  event.stopPropagation();
                                }}
                                onClick={(event) => {
                                  event.preventDefault();
                                  event.stopPropagation();
                                  deleteHistoryOption(arg.name, option);
                                }}
                              >
                                <DeleteIcon sx={{ fontSize: "1em" }} />
                              </IconButton>
                            ) : (
                              <Tooltip title={reason} disableInteractive>
                                <Box
                                  component="span"
                                  sx={{
                                    display: "inline-flex",
                                    alignItems: "center",
                                    justifyContent: "center",
                                    p: "5px", // matches IconButton size="small" padding
                                    cursor: "help",
                                    opacity: 0.6,
                                  }}
                                  onMouseDown={(event) => event.stopPropagation()}
                                  onClick={(event) => event.stopPropagation()}
                                >
                                  <LockOutlinedIcon sx={{ fontSize: "1em" }} />
                                </Box>
                              </Tooltip>
                            )}
                          </Stack>
                        );
                      }}
                      onChange={(_event, newArgValue) => updateArgValue(arg.name, (newArgValue as string) ?? "", true)}
                      onInputChange={(_event, newInputValue) => updateArgValue(arg.name, newInputValue, false)}
                      isOptionEqualToValue={(option, value) => {
                        return value === undefined || value === "" || option === value;
                      }}
                      onWheel={(event) => {
                        if (optionValues.length === 0) return;
                        const currentIndex = optionValues.indexOf(arg.value);
                        const direction = event.deltaY > 0 ? 1 : -1;
                        const base = currentIndex === -1 ? 0 : currentIndex;
                        const newIndex = Math.min(Math.max(base + direction, 0), optionValues.length - 1);
                        if (newIndex === currentIndex) return;

                        event.preventDefault();
                        // commit = true -> treated like a real selection (persists lastOpenPath)
                        updateArgValue(arg.name, optionValues[newIndex], true);
                      }}
                      onMouseEnter={() => {
                        setScrollBar("hidden");
                      }}
                      onMouseLeave={() => {
                        setScrollBar("auto");
                      }}
                    />

                    {isPathParam(arg.name, arg.value) && (
                      <Tooltip
                        title={
                          <div>
                            <Typography sx={{ fontWeight: "bold", fontSize: "inherit" }}>Select a file</Typography>
                            <Stack direction="row" spacing={"0.2em"}>
                              <Typography sx={{ fontWeight: "bold", fontSize: "inherit" }}>Shift:</Typography>
                              <Typography sx={{ fontSize: "inherit" }}>select a directory</Typography>
                            </Stack>
                          </div>
                        }
                        disableInteractive
                      >
                        <IconButton
                          component="label"
                          onClick={(event: React.MouseEvent) => {
                            openFileDialog(arg.name, arg.value, event.nativeEvent.shiftKey);
                          }}
                        >
                          <MoreHorizIcon />
                        </IconButton>
                      </Tooltip>
                    )}
                  </Stack>
                );
              })}
            </Stack>
          </Stack>
        )}
        {!loading && messageLaunchLoaded.message && (
          <Alert severity={messageLaunchLoaded.severity} style={{ minWidth: 0 }}>
            <AlertTitle>{messageLaunchLoaded.message.replaceAll("/", " / ")}</AlertTitle>
          </Alert>
        )}
      </DialogContent>
      <DialogActions>
        <Button
          color="secondary"
          onClick={() => {
            setOpen(false);
            loadingRef.current = false;
            setSelectedLaunch(null);
            void restoreUnloadedLaunch();
          }}
        >
          Cancel
        </Button>
        <Button autoFocus color="primary" onClick={launchSelectedFile} disabled={loading}>
          {isReload ? "Reload" : "Load"}
        </Button>
      </DialogActions>
    </Dialog>
  );
}
