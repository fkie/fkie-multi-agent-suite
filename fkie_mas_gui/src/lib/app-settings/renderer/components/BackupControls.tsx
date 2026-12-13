import FileDownloadIcon from "@mui/icons-material/FileDownload";
import FileUploadIcon from "@mui/icons-material/FileUpload";
import RestartAltIcon from "@mui/icons-material/RestartAlt";
import { IconButton, Stack, Tooltip } from "@mui/material";
import React, { useMemo, useRef, useState } from "react";
import type { JSONValue } from "../../shared";
import { getPersistenceConfig } from "../config";
import { SETTINGS_VERSION } from "../context/SettingsContext";
import { useAppStateContext } from "../hooks/useAppStateContext";
import { useSettingsContext } from "../hooks/useSettingsContext";
import { SelectStatesDialog } from "./SelectStatesDialog";

const BACKUP_VERSION = 1;

export interface PanelLogger {
  info: (message: string, details: string, title: string) => void;
  error: (message: string, details: string, title: string) => void;
}

interface ExportPayload {
  _meta: {
    type: "full-backup";
    version: number;
    /** Version of the settings format at export time */
    settingsVersion?: number;
    exportedAt: string;
    appVersion: string;
  };
  settings?: Record<string, JSONValue>;
  appState?: Record<string, Record<string, JSONValue>>;
}

function toggleIn(setter: React.Dispatch<React.SetStateAction<Set<string>>>, ns: string): void {
  setter((prev) => {
    const next = new Set(prev);
    if (next.has(ns)) next.delete(ns);
    else next.add(ns);
    return next;
  });
}

export interface BackupControlsProps {
  logger: PanelLogger;
  /** Namespaces that are not preselected in the reset dialog (e.g. imported user data) */
  preserveOnReset?: string[];
}

/** Export / import / reset buttons including the hidden file input and all dialogs. */
export function BackupControls({ logger, preserveOnReset = [] }: BackupControlsProps): React.JSX.Element {
  const appStateCtx = useAppStateContext();
  const settingsCtx = useSettingsContext();
  const fileInputRef = useRef<HTMLInputElement>(null);
  const [exportDialogOpen, setExportDialogOpen] = useState(false);
  const [importDialogOpen, setImportDialogOpen] = useState(false);
  const [confirmResetOpen, setConfirmResetOpen] = useState(false);

  const namespaces = useMemo(() => appStateCtx.getAllNamespaces(), [appStateCtx]);

  const [exportSettings, setExportSettings] = useState(true);
  const [exportSelectedNamespaces, setExportSelectedNamespaces] = useState<Set<string>>(new Set());

  const [importPreview, setImportPreview] = useState<ExportPayload | null>(null);
  const [importSettings, setImportSettings] = useState(true);
  const [importSelectedNamespaces, setImportSelectedNamespaces] = useState<Set<string>>(new Set());

  const [resetSettings, setResetSettings] = useState(true);
  const [resetSelectedNamespaces, setResetSelectedNamespaces] = useState<Set<string>>(new Set());

  /* ================ Export ================ */

  const handleOpenExportDialog = (): void => {
    setExportSelectedNamespaces(new Set(namespaces));
    setExportSettings(true);
    setExportDialogOpen(true);
  };

  const handleExport = async (): Promise<void> => {
    try {
      const cfg = getPersistenceConfig();
      const payload: ExportPayload = {
        _meta: {
          type: "full-backup",
          version: BACKUP_VERSION,
          settingsVersion: SETTINGS_VERSION,
          exportedAt: new Date().toISOString(),
          appVersion: cfg.appVersion ?? "unknown",
        },
      };

      if (exportSettings) {
        const parsed = JSON.parse(await settingsCtx.exportSettings());
        payload.settings = parsed.data ?? parsed.settings ?? parsed;
      }

      if (exportSelectedNamespaces.size > 0) {
        const appState: Record<string, Record<string, JSONValue>> = {};
        for (const ns of exportSelectedNamespaces) {
          const entries = appStateCtx.getNamespace(ns);
          if (Object.keys(entries).length > 0) appState[ns] = entries;
        }
        if (Object.keys(appState).length > 0) payload.appState = appState;
      }

      const blob = new Blob([JSON.stringify(payload, null, 2)], { type: "application/json" });
      const url = URL.createObjectURL(blob);
      const a = document.createElement("a");
      a.href = url;
      a.download = `${cfg.names.backupFilePrefix}${new Date().toISOString().slice(0, 10)}.json`;
      a.click();
      // Revoke later: an immediate revoke can abort the download in some browsers
      setTimeout(() => URL.revokeObjectURL(url), 1000);

      setExportDialogOpen(false);
      logger.info("Settings exported successfully.", "", "Settings exported successfully.");
    } catch (error) {
      console.error("[BackupControls] Export failed:", error);
      logger.error("Export failed.", `${error}`, "Export failed.");
    }
  };

  /* ================ Import ================ */

  const handleFileChange = async (event: React.ChangeEvent<HTMLInputElement>): Promise<void> => {
    const input = event.target;
    const file = input.files?.[0];
    if (!file) return;

    try {
      const parsed = JSON.parse(await file.text()) as ExportPayload & { data?: Record<string, JSONValue> };
      const isEnvelope = Boolean(parsed._meta || parsed.settings || parsed.appState || parsed.data);

      // Normalize: plain key/value file = settings only; "data" = single settings export
      const preview: ExportPayload = {
        _meta: parsed._meta ?? { type: "full-backup", version: BACKUP_VERSION, exportedAt: "", appVersion: "" },
        settings: isEnvelope ? (parsed.settings ?? parsed.data) : (parsed as unknown as Record<string, JSONValue>),
        appState: isEnvelope ? parsed.appState : undefined,
      };

      setImportPreview(preview);
      setImportSettings(Boolean(preview.settings));
      setImportSelectedNamespaces(new Set(Object.keys(preview.appState ?? {})));
      setImportDialogOpen(true);
    } catch (error) {
      console.error("[BackupControls] File parse failed:", error);
      logger.error("File parse failed.", `${error}`, "File parse failed.");
    } finally {
      // Reset input so the same file can be re-selected
      input.value = "";
    }
  };

  const handleImport = async (): Promise<void> => {
    if (!importPreview) return;
    const results: string[] = [];

    try {
      if (importSettings && importPreview.settings) {
        const payload = JSON.stringify({
          _meta: { type: "settings", version: importPreview._meta.settingsVersion ?? 1 },
          data: importPreview.settings,
        });
        const { imported, skipped } = await settingsCtx.importSettings(payload);
        results.push(`Settings: ${imported} imported${skipped.length > 0 ? `, ${skipped.length} skipped` : ""}`);
      }

      if (importPreview.appState) {
        for (const ns of importSelectedNamespaces) {
          const nsData = importPreview.appState[ns];
          if (!nsData) continue;
          const { imported, skipped } = await appStateCtx.importState(JSON.stringify(nsData), {
            replace: true,
            namespace: ns,
          });
          results.push(`${ns}: ${imported} imported${skipped.length > 0 ? `, ${skipped.length} skipped` : ""}`);
        }
      }

      setImportDialogOpen(false);
      setImportPreview(null);
      logger.info("Settings imported successfully.", JSON.stringify(results), "Settings imported successfully.");
    } catch (error) {
      console.error("[BackupControls] Import failed:", error);
      logger.error("Import failed.", `${error}`, "Import failed.");
    }
  };

  /* ================ Reset ================ */

  const handleOpenResetDialog = (): void => {
    setResetSelectedNamespaces(new Set(namespaces.filter((ns) => !preserveOnReset.includes(ns))));
    setResetSettings(true);
    setConfirmResetOpen(true);
  };

  const handleReset = async (): Promise<void> => {
    try {
      if (resetSettings) await settingsCtx.resetAll();
      for (const ns of resetSelectedNamespaces) await appStateCtx.removeNamespace(ns);
      setConfirmResetOpen(false);
      logger.info("Settings/state reset according to selection.", "", "Settings/state reset according to selection.");
    } catch (error) {
      console.error("[BackupControls] Reset failed:", error);
      logger.error("Reset failed.", `${error}`, "Reset failed.");
    }
  };

  const importNamespaces = useMemo(() => Object.keys(importPreview?.appState ?? {}), [importPreview]);

  return (
    <>
      <Stack direction="row" spacing={0.5} sx={{ alignItems: "center" }}>
        <Tooltip title="Export" placement="left" disableInteractive>
          <IconButton size="small" onClick={handleOpenExportDialog}>
            <FileUploadIcon sx={{ fontSize: "inherit" }} />
          </IconButton>
        </Tooltip>
        <Tooltip title="Import" placement="left" disableInteractive>
          <IconButton size="small" onClick={() => fileInputRef.current?.click()}>
            <FileDownloadIcon sx={{ fontSize: "inherit" }} />
          </IconButton>
        </Tooltip>
        <Tooltip title="Reset" placement="left" disableInteractive>
          <IconButton size="small" onClick={handleOpenResetDialog}>
            <RestartAltIcon sx={{ fontSize: "inherit" }} />
          </IconButton>
        </Tooltip>
      </Stack>
      <input
        ref={fileInputRef}
        type="file"
        accept=".json"
        style={{ display: "none" }}
        onChange={(event) => void handleFileChange(event)}
      />

      <SelectStatesDialog
        open={exportDialogOpen}
        title="Export Configuration"
        description="Select which data to include in the export file."
        mode="export"
        showSettings={true}
        settingsChecked={exportSettings}
        onToggleSettings={setExportSettings}
        settingsChipLabel={`${settingsCtx.getChangedCount()} values`}
        namespaces={namespaces}
        selectedNamespaces={exportSelectedNamespaces}
        onToggleNamespace={(ns) => toggleIn(setExportSelectedNamespaces, ns)}
        getEntryCount={(ns) => Object.keys(appStateCtx.getNamespace(ns)).length}
        onClose={() => setExportDialogOpen(false)}
        onConfirm={() => void handleExport()}
        disableConfirm={!exportSettings && exportSelectedNamespaces.size === 0}
      />
      <SelectStatesDialog
        open={importDialogOpen}
        title="Import Configuration"
        description="Select which data to import. Existing values will be replaced."
        mode="import"
        showSettings={Boolean(importPreview?.settings)}
        settingsChecked={importSettings}
        onToggleSettings={setImportSettings}
        settingsChipLabel={importPreview?.settings ? `${Object.keys(importPreview.settings).length} values` : undefined}
        namespaces={importNamespaces}
        selectedNamespaces={importSelectedNamespaces}
        onToggleNamespace={(ns) => toggleIn(setImportSelectedNamespaces, ns)}
        getEntryCount={(ns) => Object.keys(importPreview?.appState?.[ns] ?? {}).length}
        onClose={() => {
          setImportDialogOpen(false);
          setImportPreview(null);
        }}
        onConfirm={() => void handleImport()}
        disableConfirm={!importSettings && importSelectedNamespaces.size === 0}
      />
      <SelectStatesDialog
        open={confirmResetOpen}
        title="Reset configuration"
        description="Select which settings and application state should be reset. This action cannot be undone."
        mode="reset"
        showSettings={true}
        settingsChecked={resetSettings}
        onToggleSettings={setResetSettings}
        settingsChipLabel={`${settingsCtx.getChangedCount()} values`}
        namespaces={namespaces}
        selectedNamespaces={resetSelectedNamespaces}
        onToggleNamespace={(ns) => toggleIn(setResetSelectedNamespaces, ns)}
        getEntryCount={(ns) => Object.keys(appStateCtx.getNamespace(ns)).length}
        onClose={() => setConfirmResetOpen(false)}
        onConfirm={() => void handleReset()}
        disableConfirm={!resetSettings && resetSelectedNamespaces.size === 0}
      />
    </>
  );
}
