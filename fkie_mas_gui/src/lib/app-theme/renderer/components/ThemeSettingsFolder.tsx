import FolderOpenIcon from "@mui/icons-material/FolderOpen";
import RefreshIcon from "@mui/icons-material/Refresh";
import { IconButton, Stack, TextField, Tooltip } from "@mui/material";
import React from "react";
import { getThemeConfig, type ThemeLogger } from "../config";
import { useThemeImporter } from "../hooks/useThemeImporter";

export interface ThemeSettingsFolderProps {
  folder: string;
  onFolderChange: (folder: string) => void;
  logger: ThemeLogger;
}

export function ThemeSettingsFolder({ folder, onFolderChange, logger }: ThemeSettingsFolderProps): React.JSX.Element {
  const { scanFolder } = useThemeImporter({ logger, themeFolder: folder });
  const api = getThemeConfig().folderApi;

  const handleBrowse = async (): Promise<void> => {
    // Electron does not expand "~" in defaultPath
    const selected = await api?.openDirectory?.(folder.startsWith("/") ? folder : "");
    if (selected) onFolderChange(selected);
  };

  return (
    <Stack spacing={"0.7em"} sx={{ "&:hover": { backgroundColor: (theme) => theme.palette.action.hover } }}>
      {api && (
        <Stack direction="row" spacing={0.5} sx={{ alignItems: "center" }}>
          <TextField
            size="small"
            variant="outlined"
            fullWidth
            label="Theme folder"
            value={folder}
            onChange={(event) => onFolderChange(event.target.value)}
          />
          {api.openDirectory && (
            <Tooltip title="Browse" placement="bottom" disableInteractive>
              <IconButton onClick={() => void handleBrowse()}>
                <FolderOpenIcon fontSize="inherit" />
              </IconButton>
            </Tooltip>
          )}
          <Tooltip title="Rescan folder" placement="bottom" disableInteractive>
            <IconButton onClick={() => void scanFolder(true)}>
              <RefreshIcon fontSize="inherit" />
            </IconButton>
          </Tooltip>
        </Stack>
      )}
    </Stack>
  );
}
