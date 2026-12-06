import DeleteOutlinedIcon from "@mui/icons-material/DeleteOutlined";
import FileDownloadIcon from "@mui/icons-material/FileDownload";
import FileUploadIcon from "@mui/icons-material/FileUpload";
import { Box, Button, Link, MenuItem, Select, Stack, Typography } from "@mui/material";
import React, { useRef } from "react";
import { useAppThemeContext } from "@/renderer/context/AppThemeContext";
import { useLoggingContext } from "@/renderer/hooks/useLoggingContext";
import { useThemeImporter } from "@/renderer/hooks/useThemeImporter";
import { AppTheme } from "@/renderer/themes/cosmicTheme";
import { downloadTextFile, themeExportFileName, themeToExportJson } from "@/renderer/themes/themeIO";

function ThemeSwatch({ theme }: { theme: AppTheme }): React.JSX.Element {
  return (
    <Box
      component="span"
      sx={{ display: "inline-flex", mr: 1, border: 1, borderColor: "divider", borderRadius: 0.5, overflow: "hidden" }}
    >
      {[theme.colors.background, theme.colors.surface, theme.colors.accent].map((color, i) => (
        <Box
          key={`${
            // biome-ignore lint/suspicious/noArrayIndexKey: use index
            i
          }-${color}`}
          component="span"
          sx={{ width: 12, height: 16, bgcolor: color }}
        />
      ))}
    </Box>
  );
}

export default function ThemeSettings(): React.JSX.Element {
  const logCtx = useLoggingContext();
  const { themes, activeTheme, activeThemeId, setActiveThemeId, removeTheme } = useAppThemeContext();
  const { importFiles } = useThemeImporter();
  const fileInputRef = useRef<HTMLInputElement>(null);

  // an unknown id would make the Select warn: show "Automatic" instead
  const selectValue = themes.some((t) => t.id === activeThemeId) ? activeThemeId : "";

  const handleFiles = async (event: React.ChangeEvent<HTMLInputElement>): Promise<void> => {
    // copy first: the FileList is live and is emptied by resetting the input
    const files = Array.from(event.target.files ?? []);
    event.target.value = "";
    if (files.length > 0) await importFiles(files);
  };

  const handleExport = (): void => {
    try {
      downloadTextFile(themeExportFileName(activeTheme), themeToExportJson(activeTheme));
      logCtx.info(`Theme "${activeTheme.name}" exported.`, "", `Theme "${activeTheme.name}" exported.`);
    } catch (error) {
      logCtx.error("Theme export failed.", `${error}`, "Theme export failed.");
    }
  };

  const handleDelete = (): void => {
    if (activeTheme.builtin) return;
    if (!window.confirm(`Delete theme "${activeTheme.name}"?`)) return;
    try {
      removeTheme(activeTheme.id);
    } catch (error) {
      logCtx.error("Theme could not be deleted.", `${error}`, "Theme could not be deleted.");
    }
  };

  return (
    <Stack spacing={"0.7em"} sx={{ "&:hover": { backgroundColor: (theme) => theme.palette.action.hover } }}>
      <Typography sx={{ fontWeight: "bold" }}>Theme</Typography>
      <Typography sx={{ typography: "body2" }}>
        Import COSMIC theme files (.ron) or exported themes (.json), e.g from
        <Link
          href="https://cosmic-themes.org/"
          target="_blank"
          rel="noopener"
          sx={{ color: "inherit", mt: 0, ml: 0.5 }}
        >
          https://cosmic-themes.org/
        </Link>
      </Typography>

      <Stack direction="row" spacing={1} sx={{ alignItems: "center", flexWrap: "wrap", rowGap: 1 }}>
        <Select
          size="small"
          value={selectValue}
          onChange={(event) => setActiveThemeId(event.target.value)}
          sx={{ minWidth: "18em" }}
          displayEmpty
        >
          <MenuItem value="">Automatic (system preference)</MenuItem>
          {themes.map((t) => (
            <MenuItem key={t.id} value={t.id}>
              <ThemeSwatch theme={t} />
              {t.name}
            </MenuItem>
          ))}
        </Select>
        <Button
          size="small"
          variant="outlined"
          startIcon={<FileDownloadIcon />}
          onClick={() => fileInputRef.current?.click()}
        >
          Import
        </Button>
        <Button size="small" variant="outlined" startIcon={<FileUploadIcon />} onClick={handleExport}>
          Export
        </Button>
        <Button
          size="small"
          variant="outlined"
          color="error"
          startIcon={<DeleteOutlinedIcon />}
          disabled={activeTheme.builtin}
          onClick={handleDelete}
        >
          Delete
        </Button>
        <input
          ref={fileInputRef}
          type="file"
          accept=".ron,.json"
          multiple
          style={{ display: "none" }}
          onChange={(event) => void handleFiles(event)}
        />
      </Stack>
    </Stack>
  );
}
