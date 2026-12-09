import CloseIcon from "@mui/icons-material/Close";
import EditIcon from "@mui/icons-material/Edit";
import RefreshIcon from "@mui/icons-material/Refresh";
import WarningAmberIcon from "@mui/icons-material/WarningAmber";
import { Box, ListItemAvatar, Typography } from "@mui/material";
import { blue } from "@mui/material/colors";
import IconButton from "@mui/material/IconButton";
import List from "@mui/material/List";
import ListItem from "@mui/material/ListItem";
import ListItemButton from "@mui/material/ListItemButton";
import ListItemText from "@mui/material/ListItemText";
import Stack from "@mui/material/Stack";
import { useTheme } from "@mui/material/styles";
import Tooltip from "@mui/material/Tooltip";
import { useCallback } from "react";
import { useLoggingActions } from "@/renderer/context/LoggingContext";
import { useNavigationContext } from "@/renderer/hooks/useNavigationContext";
import { getFileName, LaunchContent } from "@/renderer/models";
import LongPressIconButton from "../UI/LongPressIconButton";

function compareLaunchFiles(a: LaunchContent, b: LaunchContent): number {
  if (getFileName(a.path) < getFileName(b.path)) {
    return -1;
  }
  if (getFileName(a.path) > getFileName(b.path)) {
    return 1;
  }
  return 0;
}

interface LaunchFileListProps {
  providerId: string;
  launchContentList: LaunchContent[];
  selectNodesFromLaunch: (providerId: string, launch: LaunchContent) => void;
  onRemoveLaunch: (providerId: string, path: string, masteruri: string) => void;
  onReloadLaunch: (providerId: string, path: string, masteruri: string, fullReload: boolean) => void;
  onMouseOver: (event: React.MouseEvent) => void;
}

export default function LaunchFileList(props: LaunchFileListProps): React.JSX.Element {
  const {
    providerId,
    launchContentList,
    selectNodesFromLaunch = (): void => {},
    onRemoveLaunch = (): void => {},
    onReloadLaunch = (): void => {},
    onMouseOver = (): void => {},
  } = props;

  const navCtx = useNavigationContext();
  const logCtx = useLoggingActions();
  const useDarkMode = useTheme().palette.mode === "dark";

  /**
   * Create and open a new panel with a [FileEditorPanel] for a given file path and host
   */
  const createFileEditorPanel = useCallback(
    async (provId: string, launchContent: LaunchContent, external: boolean): Promise<void> => {
      navCtx.openEditor({
        providerId: provId,
        rootLaunch: launchContent.path,
        path: launchContent.path,
        fileRange: null,
        launchArgs: launchContent.args || [],
        topLevelLaunchArgs: launchContent.args || [],
        externalKeyModifier: external,
      });
    },
    [navCtx]
  );

  /**
   * Create and open a new panel with a [LaunchFilePanel]
   */
  // const createLaunchFilePanel = useCallback(
  //   (provId, launchContent) => {
  //     const provider = rosCtx.getProviderById(provId);
  //     const launchName = getFileName(launchContent.path);
  //     emitCustomEvent(
  //       EVENT_OPEN_COMPONENT,
  //       eventOpenComponent(
  //         `launchFileInfo-${launchName}@${provider.name()}`,
  //         `${launchName}@${provider.name()}`,
  //         <LaunchFilePanel launchContent={launchContent} />,
  //         true,
  //         LAYOUT_TAB_SETS.BORDER_CENTER,
  //         new LayoutTabConfig(false, "info")
  //       )
  //     );
  //   },
  //   [rosCtx]
  // );

  function formatWarnings(data: string[]) {
    return (
      <Box>
        {data.map((entry) => {
          return (
            <Box key={`${entry}`} sx={{ mt: 1 }}>
              <Typography variant="body2">{entry}</Typography>
            </Box>
          );
        })}
      </Box>
    );
  }

  return (
    <Box>
      <List dense disablePadding onMouseOver={(event) => onMouseOver(event)}>
        {launchContentList.length > 0 &&
          launchContentList.sort(compareLaunchFiles).map((lc) => {
            if (!lc.path) return <div key={`${lc.path}`}>Invalid launch file</div>;
            const launchName = getFileName(lc.path);
            return (
              <ListItem
                key={`${providerId}_${lc.path}`}
                disablePadding
                onClick={() => {
                  selectNodesFromLaunch(providerId, lc);
                }}
                secondaryAction={
                  <Stack direction="row" spacing={0.1}>
                    {/* <Tooltip title="Information about launch file">
                    <IconButton
                      edge="end"
                      aria-label="Information about launch file"
                      onClick={(event) => {
                        createLaunchFilePanel(providerId, lc);
                        event.stopPropagation();
                      }}
                    >
                      <InfoOutlinedIcon style={{ fontSize: 'inherit' }} />
                    </IconButton>
                  </Tooltip> */}
                    <Tooltip
                      title={
                        <div>
                          <Typography sx={{ fontWeight: "bold", fontSize: "inherit" }}>Reload launch</Typography>
                          <Stack direction="row" spacing={"0.2em"}>
                            <Typography sx={{ fontWeight: "bold", fontSize: "inherit" }}>
                              Shift or long press:
                            </Typography>
                            <Typography sx={{ fontSize: "inherit" }}>full reload (re-read arguments)</Typography>
                          </Stack>
                        </div>
                      }
                      disableInteractive
                    >
                      {/* The span stops the click, which would otherwise bubble up to the ListItem (node selection) */}
                      <span>
                        <LongPressIconButton
                          size="small"
                          aria-label="Reload launch"
                          onClick={(event) => {
                            onReloadLaunch(providerId, lc.path, lc.masteruri || "", event.nativeEvent.shiftKey);
                            event.stopPropagation();
                          }}
                          onLongPress={() => onReloadLaunch(providerId, lc.path, lc.masteruri || "", true)}
                        >
                          <RefreshIcon sx={{ fontSize: "inherit" }} />
                        </LongPressIconButton>
                      </span>
                    </Tooltip>

                    <Tooltip title="Edit launch file">
                      <IconButton
                        edge="end"
                        aria-label="Edit launch file"
                        onClick={(event) => {
                          createFileEditorPanel(providerId, lc, event.nativeEvent.shiftKey);
                          event.stopPropagation();
                        }}
                      >
                        <EditIcon sx={{ fontSize: "inherit" }} />
                      </IconButton>
                    </Tooltip>

                    <Tooltip title="Unload launch file">
                      <IconButton
                        edge="end"
                        aria-label="Unload launch file"
                        onClick={(event) => {
                          onRemoveLaunch(providerId, lc.path, lc.masteruri || "");
                          event.stopPropagation();
                        }}
                      >
                        <CloseIcon sx={{ fontSize: "inherit" }} />
                      </IconButton>
                    </Tooltip>
                  </Stack>
                }
              >
                <ListItemButton dense>
                  {lc.warnings.length > 0 && (
                    <ListItemAvatar sx={{ minWidth: 24 }}>
                      <Tooltip
                        title={
                          <div>
                            <Typography sx={{ fontWeight: "bold", fontSize: "inherit" }}>
                              [{lc.warnings.length}] warnings while load launch file:
                            </Typography>
                            {formatWarnings(lc.warnings)}
                          </div>
                        }
                        placement="bottom"
                        // disableInteractive
                        slotProps={{
                          tooltip: {
                            sx: {
                              maxWidth: 1200,
                            },
                          },
                        }}
                      >
                        <IconButton
                          edge="end"
                          aria-label="load launch warnings"
                          onClick={(event) => {
                            navigator.clipboard.writeText(lc.warnings.join("\n"));
                            logCtx.info("Warnings copied to clipboard", "", "Warnings copied to clipboard");
                            event.stopPropagation();
                          }}
                        >
                          <WarningAmberIcon sx={{ color: "warning", fontSize: "inherit" }} />
                        </IconButton>
                      </Tooltip>
                    </ListItemAvatar>
                  )}
                  <ListItemText
                    primary={`${launchName} [${lc.nodes ? lc.nodes.length : 0}]`}
                    sx={{
                      color: useDarkMode ? blue[300] : blue[800],
                    }}
                  />
                </ListItemButton>
              </ListItem>
            );
          })}
      </List>
    </Box>
  );
}
