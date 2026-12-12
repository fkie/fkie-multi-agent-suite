import FolderOpenIcon from "@mui/icons-material/FolderOpen";
import RefreshIcon from "@mui/icons-material/Refresh";
import { IconButton, Stack, TextField, Tooltip } from "@mui/material";
import React from "react";
import { useSetting } from "@/lib/app-settings/renderer";
import { useThemeImporter } from "@/renderer/hooks/useThemeImporter";

export default function ThemeSettingsFolder(): React.JSX.Element {
  const [themeFolder, setThemeFolder] = useSetting<string>("themeFolder", { debounce: true, debounceMs: 500 });
  const { scanFolder } = useThemeImporter();

  const hasFolderApi = Boolean(window.dialogManager?.listDirectory);

  const handleBrowse = async (): Promise<void> => {
    // Electron does not expand "~" in defaultPath
    const selected = await window.dialogManager?.openDirectory(themeFolder.startsWith("/") ? themeFolder : "");
    if (selected) setThemeFolder(selected);
  };

  return (
    <Stack spacing={"0.7em"} sx={{ "&:hover": { backgroundColor: (theme) => theme.palette.action.hover } }}>
      {hasFolderApi && (
        <Stack direction="row" spacing={0.5} sx={{ alignItems: "center" }}>
          <TextField
            size="small"
            variant="outlined"
            fullWidth
            label="Theme folder"
            value={themeFolder}
            onChange={(event) => setThemeFolder(event.target.value)}
          />
          <Tooltip title="Browse" placement="bottom" disableInteractive>
            <IconButton onClick={() => void handleBrowse()}>
              <FolderOpenIcon fontSize="inherit" />
            </IconButton>
          </Tooltip>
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
