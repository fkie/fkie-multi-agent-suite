import BorderColorIcon from "@mui/icons-material/BorderColor";
import ContentCopyIcon from "@mui/icons-material/ContentCopy";
import InputIcon from "@mui/icons-material/Input";
import RefreshIcon from "@mui/icons-material/Refresh";
import {
  Autocomplete,
  AutocompleteRenderInputParams,
  alpha,
  Box,
  ButtonGroup,
  IconButton,
  Stack,
  TextField,
  Tooltip,
  Typography,
} from "@mui/material";
import CircularProgress from "@mui/material/CircularProgress";
import { grey } from "@mui/material/colors";
import { HTMLAttributes, useCallback, useEffect, useMemo, useState } from "react";
import { useCustomEventListener } from "react-custom-events";
import { useListRef } from "react-window";
import LaunchFileModal from "@/renderer/components/LaunchFileModal/LaunchFileModal";
import { LAYOUT_TABS } from "@/renderer/components/layout";
import TreeDirectory from "@/renderer/components/PackageExplorer/TreeDirectory";
import { TPackageItemsTree, TPackageTree, TPackageTreeItem } from "@/renderer/components/PackageExplorer/types";
import { Tag } from "@/renderer/components/UI";
import VirtualizedListboxComponent from "@/renderer/components/UI/VirtualizedListboxComponent";
import { BUTTON_LOCATIONS, LAUNCH_FILE_EXTENSIONS } from "@/renderer/context/SettingsContext";
import { useAppState } from "@/renderer/hooks/useAppState";
import { useLoggingContext } from "@/renderer/hooks/useLoggingContext";
import { useNavigationContext } from "@/renderer/hooks/useNavigationContext";
import { useRosContext } from "@/renderer/hooks/useRosContext";
import { useSetting } from "@/renderer/hooks/useSetting";
import { getFileExtension, getFileName, PathItem, RosPackage } from "@/renderer/models";
import { ConnectionState } from "@/renderer/providers";
import { EventProviderState } from "@/renderer/providers/events";
import { EVENT_PROVIDER_STATE } from "@/renderer/providers/eventTypes";
import { emitSelectTab } from "../../../components/layout/events";
import InfoNoRunningDaemons from "./InfoNoRunningDaemons";

/**
 * Sorting function used for comparing two package items (files/directories)
 */
function comparePackageItems(a: ProviderPackage, b: ProviderPackage): number {
  if (a.providerId < b.providerId) {
    return -1;
  }
  if (a.providerId > b.providerId) {
    return 1;
  }
  if (a.rosPackage.path < b.rosPackage.path) {
    return -1;
  }
  if (a.rosPackage.path > b.rosPackage.path) {
    return 1;
  }
  return 0;
}

export class ProviderPackage {
  id: string;

  providerId: string;
  providerName: string;

  rosPackage: RosPackage;

  constructor(providerId: string, providerName: string, rosPackage: RosPackage) {
    this.id = `${providerId}-${rosPackage.name}`;
    this.providerId = providerId;
    this.providerName = providerName;
    this.rosPackage = rosPackage;
  }
}

export default function PackageExplorerPanel(): React.JSX.Element {
  const logCtx = useLoggingContext();
  const navCtx = useNavigationContext();
  const rosCtx = useRosContext();

  const [loading, setLoading] = useState(false);
  const [selectedFile, setSelectedFile] = useState<PathItem | undefined>(undefined);
  const [selectedLaunchFile, setSelectedLaunchFile] = useState<PathItem | undefined>();
  const [selectedPackage, setSelectedPackage] = useState<ProviderPackage | null>(null);

  const [packageList, setPackageList] = useState<ProviderPackage[]>([]);
  const [packageListFiltered, setPackageListFiltered] = useState<ProviderPackage[]>([]);
  const sortedPackageList = useMemo<ProviderPackage[]>(() => {
    return [...packageList].sort(comparePackageItems);
  }, [packageList]);
  const [ignoringNonRelevantPackageFiles, setIgnoringNonRelevantPackageFiles] = useState<boolean>(false);
  const [packageItemsTree, setPackageItemsTree] = useState<TPackageItemsTree>({});
  const [packageItemList, setPackageItemList] = useState<PathItem[]>([]);
  const [firstLaunchDirItem, setFirstLaunchDirItem] = useState<string>("");
  const [backgroundColor] = useSetting<string>("backgroundColor");
  const [colorizeHosts] = useSetting<boolean>("colorizeHosts");
  const [buttonLocation] = useSetting<string>("buttonLocation");
  const [launchHistoryLength] = useSetting<number>("launchHistoryLength");
  const [dedicatedTabsFor] = useSetting<string>("dedicatedTabsFor");
  const listboxApiRef = useListRef(null);
  const [highlightedId, setHighlightedId] = useState<string | null>(null);

  const { value: launchFileHistory, set: setLaunchFileHistory } = useAppState<PathItem[]>(
    "packages",
    "launch-history",
    [],
    {
      version: 1,
      migrateFrom: {
        localStorageKey: "PackageExplorer:launchFileHistory",
      },
      migrate: (oldValue, oldVersion) => {
        if (oldVersion === undefined) {
          if (!Array.isArray(oldValue)) return [];
          // Optional: validate structure of first element
          return oldValue as unknown as PathItem[];
        }
        return [];
      },
    }
  );

  async function updatePackageList(force: boolean = false): Promise<void> {
    if (!rosCtx.initialized) return;
    if (!rosCtx.providers) return;
    setLoading(true);
    // if providerId is valid we update only packages of this provider
    let newPackageList: ProviderPackage[] = [];

    for (const provider of rosCtx.providers) {
      if (provider.connectionState === ConnectionState.STATES.CONNECTED) {
        if (provider.packages.length === 0 || force) {
          const pl = await provider.getPackageList(force);
          newPackageList = [
            ...newPackageList,
            ...pl.map((rosPkg) => new ProviderPackage(provider.id, provider.name(), rosPkg)),
          ];
        } else {
          newPackageList = [
            ...newPackageList,
            ...(provider.packages?.map((rosPkg) => new ProviderPackage(provider.id, provider.name(), rosPkg)) || []),
          ];
        }
      }
    }
    setPackageList(newPackageList);

    if (selectedPackage) {
      void handleOnSelectPackage(selectedPackage);
    }
    setLoading(false);
  }

  // Update files when selected provider changes
  useEffect(() => {
    if (!rosCtx.initialized) return;
    if (!rosCtx.providers) return;
    updatePackageList();
  }, [rosCtx.initialized, rosCtx.providers]);

  useCustomEventListener(EVENT_PROVIDER_STATE, (data: EventProviderState) => {
    if (data.newState === ConnectionState.STATES.CONNECTED) {
      updatePackageList();
    }
  });

  /**
   * Reset all states considering launch file history.
   */
  const updateStates = useCallback(() => {
    // if package selected, do not switch to history
    if (selectedPackage) {
      setPackageListFiltered(sortedPackageList);
      return;
    }
    const provPackageHistory: TPackageItemsTree = {};
    for (const prov of rosCtx.providers) {
      const provHistory = launchFileHistory.filter((file) => file.providerId === prov.id);
      if (provHistory.length > 0) {
        const pit: TPackageTreeItem[] = provHistory.map((curr) => {
          // update id of provider files
          curr.providerId = prov.id;
          curr.providerName = prov.name();
          return {
            providerId: prov.id,
            name: curr.name,
            children: [],
            file: curr,
            isDirectory: false,
            appendPackageName: true,
          } as TPackageTreeItem;
        });
        provPackageHistory[`${prov.name()}`] = [
          {
            providerId: prov.id,
            name: `${prov.name()}`,
            children: pit,
            file: undefined,
            isDirectory: false,
            appendPackageName: true,
          } as TPackageTreeItem,
        ];
      }
    }
    setPackageItemsTree(provPackageHistory);
    setPackageItemList(launchFileHistory);
    setIgnoringNonRelevantPackageFiles(false);

    setPackageListFiltered(sortedPackageList);
  }, [rosCtx.providers, launchFileHistory, selectedPackage, sortedPackageList]);

  // Reset states upon packageList or history modification.
  useEffect(() => {
    updateStates();
    // delete selection only if no package is selected
    if (!selectedPackage) {
      setSelectedFile(undefined);
    }
  }, [packageList, selectedPackage, launchFileHistory, updateStates]);

  /**
   * Callback function when a package is selected.
   */
  async function handleOnSelectPackage(newSelectedPackage: ProviderPackage | null): Promise<void> {
    if (!newSelectedPackage) return;

    const providerId = newSelectedPackage.providerId;
    const packagePath = newSelectedPackage.rosPackage.path;
    const packageName = newSelectedPackage.rosPackage.name;

    if (!packagePath) return;

    const provider = rosCtx.getProviderById(providerId, false);
    if (!provider || !provider.getPathList) return;

    let fl: PathItem[] = await provider.getPathList(`${packagePath}/`);

    // if file list is too large, we will have render problems
    // filter files to consider only relevant ones
    // try to filter/ignore unnecessary files
    fl = fl.filter((f) => {
      // ignore temporal directories
      // TODO: Make a setting parameter for this
      if (f.path.includes("/node_modules/")) return false;
      if (f.path.includes("/build/")) return false;
      if (f.path.includes("/__pycache__/")) return false;
      return true;
    });

    // if list of files still too large, keep only "relevant" file extensions
    // TODO: Do we need a setting for this number?
    if (fl.length > 100) {
      setIgnoringNonRelevantPackageFiles(true);

      // try to filter/ignore unnecessary files
      fl = fl.filter((f) => {
        // check file extension for "interesting" files
        const fileExtension = getFileExtension(f.path);
        return ["launch", "yaml", "md", "h", "hpp", "c", "cpp", "py", "xml", "txt", "sdf", "config", "cfg"].includes(
          fileExtension
        );
      });
    } else {
      setIgnoringNonRelevantPackageFiles(false);
    }

    const pathItemMap = new Map<string, PathItem>();

    // Add extra properties to file object.
    const itemList: PathItem[] = fl.map((f) => {
      f.name = getFileName(f.path);
      f.package = packageName;
      // remove the package path from the file path
      // replace the file name by file id, to prevent name collisions in subfolders
      f.relativePath = f.path.replace(`${packagePath}/`, "/").replace(f.name, f.id);
      if (f.type === "file") pathItemMap.set(f.id, f);
      return f;
    });

    const packageTree: TPackageTreeItem[] = [];
    const level: TPackageTree = { packageTree };

    // create a tree structure
    // reference: https://stackoverflow.com/questions/57344694/create-a-tree-from-a-list-of-strings-containing-paths-of-files-javascript
    let launchDirId: string = "";
    for (const item of itemList) {
      item.relativePath?.split("/").reduce((prev: TPackageTree, name, i, a) => {
        if (!prev[name]) {
          prev[name] = { packageTree: [] };
          const fItem = pathItemMap.get(name);
          if (fItem) {
            // file
            if (a[a.length - 2] === "launch") {
              launchDirId = item.id;
            }
            prev.packageTree.push({
              providerId: provider.id,
              name: fItem.name as string,
              children: [],
              file: fItem,
              isDirectory: false,
              appendPackageName: false,
            });
          } else {
            // directory
            prev.packageTree.push({
              providerId: provider.id,
              name: name,
              children: prev[name].packageTree,
              file: undefined,
              isDirectory: false,
              appendPackageName: false,
            });
          }
        } else if (i === a.length - 1) {
          // TODO: Allow duplicate filenames ?
          // Filenames should always be at the end of the array.
          // r.treeFile.push({ name, children: [] });
        }

        return prev[name];
      }, level);
    }

    const pit: TPackageItemsTree = {};
    pit[`${packageName}`] = packageTree;
    setPackageItemsTree(pit);
    setPackageItemList(itemList);
    if (launchDirId) {
      setFirstLaunchDirItem(launchDirId);
    }
  }

  /**
   * Callback when files on the tree are selected by the user
   */
  const handleSelect = useCallback(
    (itemId: string): void => {
      const callbackFile: PathItem | undefined = packageItemList.find((item) => item.id === itemId);
      if (callbackFile) {
        setSelectedFile(callbackFile);
      } else {
        setSelectedFile(undefined);
      }
    },
    [packageItemList]
  );

  function onEditFile(fileObj: PathItem | undefined, external: boolean): void {
    if (fileObj) {
      navCtx.openEditor({
        providerId: fileObj.providerId || "",
        rootLaunch: fileObj.path,
        path: fileObj.path,
        fileRange: null,
        launchArgs: [],
        topLevelLaunchArgs: [],
        externalKeyModifier: external,
      });
    }
  }

  /**
   * Callback when files are double-clicked by the user
   */
  const onFileDoubleClick = useCallback(
    (_label: string, itemId: string, _ctrlKey: boolean, shiftKey: boolean): void => {
      const callbackFile = packageItemList.find((item) => item.id === itemId);
      if (!callbackFile) return;

      // check if file is a launch
      const isFileLaunch = LAUNCH_FILE_EXTENSIONS.find((fe) => callbackFile.path.indexOf(fe) !== -1);
      if (isFileLaunch && shiftKey) {
        const packages = packageList.filter(
          (item) => item.providerId === callbackFile.providerId && item.rosPackage.name === callbackFile.package
        );
        if (packages.length > 0) {
          // select package containing history file
          setPackageListFiltered(packageList);
          setSelectedPackage({
            rosPackage: { name: callbackFile.package, path: packages[0].rosPackage.path },
            providerId: callbackFile.providerId,
            providerName: callbackFile.providerName,
          } as ProviderPackage);
          handleOnSelectPackage({
            rosPackage: { name: callbackFile.package, path: packages[0].rosPackage.path },
            providerId: callbackFile.providerId,
            providerName: callbackFile.providerName,
          } as ProviderPackage);
          return;
        }
        logCtx.error(`package ${callbackFile.package} not found! Try to reload list.`, "", "package not found");
        return;
      }
      if (isFileLaunch) {
        setSelectedLaunchFile({ ...callbackFile });
        setSelectedFile({ ...callbackFile });
        return;
      }

      // edit file using monaco editor panel
      onEditFile(callbackFile, shiftKey);
    },
    [packageItemList, packageList]
  );

  /**
   * Keep history of latest launched files.
   */
  const updateHistory = useCallback(() => {
    // Get provider for the currently selected launch file
    const provider = rosCtx.getProviderById(selectedLaunchFile?.providerId || "", true);
    if (!provider) {
      return;
    }

    setLaunchFileHistory((prevHistory: PathItem[]) => {
      const launchFile = selectedLaunchFile;
      if (!launchFile) {
        return prevHistory;
      }

      // History entries for this provider on this host
      const hostHistory = prevHistory.filter(
        (file) => file.host === provider.host() && file.providerId === provider.id
      );

      // All entries that belong to other hosts or other providers
      const otherHistory = prevHistory.filter(
        (file) => file.host !== provider.host() || file.providerId !== provider.id
      );

      // Check if this launch file (same provider + same path) already exists in host history
      const foundIdx = hostHistory.findIndex(
        (file) => file.path === launchFile.path && file.providerId === launchFile.providerId
      );
      if (foundIdx > -1) {
        // Remove old occurrence so we can re‑insert it at the front
        hostHistory.splice(foundIdx, 1);
      }

      // Insert the currently launched file at the front
      hostHistory.unshift(launchFile);

      // Limit history length per provider/host
      const trimmedHostHistory = hostHistory.slice(0, launchHistoryLength);

      // Merge provider/host‑specific history with all other entries
      const merged = [...trimmedHostHistory, ...otherHistory];

      // Ensure uniqueness by (providerId + path) across the whole merged list
      const unique = merged.filter((value, index, self) => {
        const key = `${value.providerId}:${value.path}`;
        return index === self.findIndex((t) => `${t.providerId}:${t.path}` === key);
      });

      return unique;
    });

    // Notify other components that a launch file has been opened
    if (dedicatedTabsFor === "HOSTS") {
      emitSelectTab({ tabId: `${LAYOUT_TABS.DOMAIN}-${provider.id}` });
      emitSelectTab({ tabId: `${LAYOUT_TABS.NODES}-${provider.id}` });
    } else {
      emitSelectTab({ tabId: `${LAYOUT_TABS.DOMAIN}-${provider.connection.domainId}` });
      emitSelectTab({ tabId: `${LAYOUT_TABS.NODES}-${provider.connection.domainId}` });
    }
  }, [rosCtx, selectedLaunchFile, launchHistoryLength, dedicatedTabsFor]);

  useEffect(() => {
    if (selectedLaunchFile) {
      updateHistory();
    }
  }, [selectedLaunchFile]);

  const getHostStyle = useCallback(
    function getHostStyle(providerId: string): object {
      if (colorizeHosts) {
        const hColor = rosCtx.providerColor(providerId);
        return {
          borderLeftStyle: "solid",
          borderLeftColor: hColor,
          borderLeftWidth: "0.6em",
        };
      }
      return {}; // { overflowWrap: "normal" };
    },
    [colorizeHosts, rosCtx.providerColor]
  );

  const createPackageSelector = useMemo(() => {
    return (
      <Autocomplete
        id="autocomplete-package-search"
        size="small"
        fullWidth
        autoHighlight
        clearOnEscape
        disableListWrap
        handleHomeEndKeys={false}
        noOptionsText="Package not found"
        options={packageListFiltered}
        slots={{
          listbox: VirtualizedListboxComponent,
        }}
        getOptionLabel={(option) => option.rosPackage.name}
        isOptionEqualToValue={(option, value) =>
          option.providerId === value.providerId && option.rosPackage.name === value.rosPackage.name
        }
        value={selectedPackage}
        renderInput={(params: AutocompleteRenderInputParams) => (
          <TextField
            {...params}
            label="Search Package"
            sx={{ color: "info", fontSize: "inherit" }}
            variant="outlined"
            margin="dense"
            size="small"
            slotProps={{
              // Keep htmlInput and inputLabel from params, otherwise the input ref is lost
              ...params.slotProps,
              input: {
                ...params.slotProps.input,
                endAdornment: (
                  <>
                    {loading ? <CircularProgress sx={{ color: "inherit" }} size={20} /> : null}
                    {params.slotProps.input.endAdornment}
                  </>
                ),
              },
            }}
          />
        )}
        onChange={(_event, newSelectedPackage: ProviderPackage | null) => {
          if (!newSelectedPackage) {
            setSelectedPackage(null);
            return;
          }
          setSelectedPackage(newSelectedPackage);
          void handleOnSelectPackage(newSelectedPackage);
        }}
        onHighlightChange={(_event, option, reason) => {
          if (!option) {
            setHighlightedId(null);
            return;
          }
          setHighlightedId(option.id);

          // Scroll only on keyboard navigation, the row may not be rendered yet
          if (reason === "keyboard") {
            const index = packageListFiltered.findIndex((p) => p.id === option.id);
            if (index >= 0) {
              listboxApiRef.current?.scrollToRow({ index, align: "auto", behavior: "instant" });
            }
          }
        }}
        renderOption={(props, option) => {
          // key must not be spread into JSX; merge style instead of overriding it
          const { key, style, ...optionProps } = props as HTMLAttributes<HTMLLIElement> & { key?: string };
          const isHighlighted = option.id === highlightedId;
          return (
            <Stack
              component="li"
              key={option.id}
              {...optionProps}
              direction="row"
              style={{ ...style, ...getHostStyle(option.providerId) }}
              sx={{
                cursor: "pointer",
                alignItems: "center",
                // Custom option has no default MUI focus styling
                backgroundColor: isHighlighted ? "action.focus" : undefined,
                "&[aria-selected='true']": { backgroundColor: "action.selected" },
              }}
            >
              <Tooltip title={`${option.rosPackage.name} | ${option.providerName}`} placement="top" disableInteractive>
                <Typography sx={{ ml: 0, fontWeight: "bold" }} noWrap>
                  {option.rosPackage.name}
                </Typography>
              </Tooltip>
            </Stack>
          );
        }}
      />
    );
  }, [packageListFiltered, selectedPackage, loading, getHostStyle, highlightedId, listboxApiRef]);

  const createReloadButton = useMemo(() => {
    return (
      <Tooltip
        title={
          <Stack spacing={0.5}>
            <Typography variant="body2" sx={{ fontWeight: "bold", fontSize: "inherit" }}>
              Reload package list
            </Typography>
            <Typography variant="caption" sx={{ display: "block", fontSize: "inherit" }}>
              Reloads the daemon environment.
            </Typography>
            <Typography variant="caption" sx={{ display: "block", fontSize: "inherit" }}>
              Clears the daemon caches for files, messages and service structs.
            </Typography>
          </Stack>
        }
        placement="bottom"
        disableInteractive
      >
        <IconButton
          size="small"
          onClick={() => {
            updatePackageList(true);
          }}
        >
          <RefreshIcon fontSize="inherit" />
        </IconButton>
      </Tooltip>
    );
  }, [selectedPackage, rosCtx.initialized, rosCtx.providers]);

  const createButtons = useMemo(() => {
    return (
      <ButtonGroup orientation="vertical" aria-label="launch file control group">
        <Tooltip title="Edit File" placement="bottom" disableInteractive>
          <span>
            <IconButton
              disabled={!selectedFile}
              size="small"
              aria-label="Edit File"
              onClick={(event) => {
                onEditFile(selectedFile, event.nativeEvent.shiftKey);
              }}
            >
              <BorderColorIcon fontSize="inherit" />
            </IconButton>
          </span>
        </Tooltip>
        <Tooltip title="Load" placement="bottom" disableInteractive>
          <span>
            <IconButton
              disabled={!(selectedFile && LAUNCH_FILE_EXTENSIONS.find((fe) => selectedFile.path.indexOf(fe) !== -1))}
              color="primary"
              size="small"
              aria-label="load"
              onClick={() => {
                setSelectedLaunchFile(selectedFile ? { ...selectedFile } : undefined);
              }}
            >
              <InputIcon fontSize="inherit" />
            </IconButton>
          </span>
        </Tooltip>
        <Tooltip title="Copy absolute path" placement="bottom" disableInteractive>
          <span>
            <IconButton
              disabled={!selectedFile?.path}
              size="small"
              aria-label="copy"
              onClick={() => {
                if (selectedFile?.path) {
                  navigator.clipboard.writeText(selectedFile.path);
                  logCtx.success(`${selectedFile.path} copied!`, "", "path copied");
                }
              }}
            >
              <ContentCopyIcon fontSize="inherit" />
            </IconButton>
          </span>
        </Tooltip>
      </ButtonGroup>
    );
  }, [packageListFiltered, selectedPackage, loading, selectedFile, logCtx]);

  return (
    <Stack
      sx={{ backgroundColor: backgroundColor, width: "100%", height: "100%" }}
      // paddingLeft="10px"
    >
      <Stack direction="row" sx={{ alignItems: "center", height: "3.5em" }}>
        {buttonLocation === BUTTON_LOCATIONS.LEFT && createReloadButton}
        {createPackageSelector}
        {buttonLocation === BUTTON_LOCATIONS.RIGHT && createReloadButton}
      </Stack>

      <Stack direction="row" sx={{ height: "calc(100% - 3.5em)" }}>
        {buttonLocation === BUTTON_LOCATIONS.LEFT && (
          <Box sx={{ boxShadow: `0px 0px 1px ${alpha(grey[600], 0.4)}`, flexDirection: "column", flexGrow: 1 }}>
            {createButtons}
          </Box>
        )}
        <Stack
          sx={{ width: "100%", overflow: "auto" }}
          direction="column"
          onKeyUp={(e) => {
            if (e.key === "Delete") {
              // remove launch file from history
              setLaunchFileHistory((prevHistory) => {
                if (selectedFile) {
                  return prevHistory.filter((file) => file.id !== selectedFile.id);
                }
                return prevHistory;
              });
            }
          }}
        >
          {(!rosCtx.providers || rosCtx.providers.length === 0) && <InfoNoRunningDaemons />}
          {ignoringNonRelevantPackageFiles && (
            <Tag
              key="ignore-non-relevant-packages"
              color="warning"
              title="Ignoring non-relevant package files"
              text="The folder contains too many files"
              direction="column"
              wrap
            />
          )}
          {Object.keys(packageItemsTree).length > 0 && (
            <TreeDirectory
              selectedPackage={selectedPackage?.rosPackage}
              providerId={selectedPackage?.providerId}
              providerName={selectedPackage?.providerName}
              packageItemsTree={packageItemsTree}
              selectedItem={firstLaunchDirItem}
              onNodeSelect={(itemId: string) => handleSelect(itemId)}
              onFileDoubleClick={(label: string, itemId: string, ctrlKey: boolean, shiftKey: boolean) =>
                onFileDoubleClick(label, itemId, ctrlKey, shiftKey)
              }
            />
          )}
        </Stack>
        {buttonLocation === BUTTON_LOCATIONS.RIGHT && (
          <Box sx={{ boxShadow: `0px 0px 1px ${alpha(grey[600], 0.4)}`, flexDirection: "column", flexGrow: 1 }}>
            {createButtons}
          </Box>
        )}
      </Stack>
      {selectedLaunchFile && (
        <LaunchFileModal
          selectedProvider={undefined}
          selectedLaunchFile={selectedLaunchFile}
          setSelectedLaunchFile={setSelectedLaunchFile}
          onLaunchCallback={() => {}}
        />
      )}
    </Stack>
  );
}
