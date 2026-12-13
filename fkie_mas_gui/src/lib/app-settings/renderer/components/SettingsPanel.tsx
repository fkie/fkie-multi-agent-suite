import ArrowForwardIosSharpIcon from "@mui/icons-material/ArrowForwardIosSharp";
import FileDownloadIcon from "@mui/icons-material/FileDownload";
import FileUploadIcon from "@mui/icons-material/FileUpload";
import RestartAltIcon from "@mui/icons-material/RestartAlt";
import { Box, IconButton, Stack, Tooltip, Typography } from "@mui/material";
import MuiAccordion, { AccordionProps } from "@mui/material/Accordion";
import MuiAccordionDetails from "@mui/material/AccordionDetails";
import MuiAccordionSummary, { AccordionSummaryProps } from "@mui/material/AccordionSummary";
import { styled } from "@mui/material/styles";
import { useMemo, useRef, useState } from "react";
import { JSONValue } from "../../shared";
import { getPersistenceConfig } from "../config";
import { ISettingsParam, SETTINGS_VERSION } from "../context/SettingsContext";
import { useAppStateContext } from "../hooks/useAppStateContext";
import { useSettingsContext } from "../hooks/useSettingsContext";
import { getChromeColor } from "./chrome";
import SearchBar from "./SearchBar";
import { SelectStatesDialog } from "./SelectStatesDialog";
import { getFieldKind, SettingsEntry, SettingsField } from "./SettingsFields";
import { findWidget, SettingsWidget } from "./widgets";

const BACKUP_VERSION = 1;

const Accordion = styled((props: AccordionProps) => <MuiAccordion disableGutters elevation={0} square {...props} />)(
  ({ theme }) => ({
    border: `1px solid ${theme.palette.divider}`,
    "&:not(:last-child)": { borderBottom: 0 },
    "&::before": { display: "none" },
  })
);

const AccordionSummary = styled((props: AccordionSummaryProps) => (
  <MuiAccordionSummary expandIcon={<ArrowForwardIosSharpIcon sx={{ fontSize: "0.9rem" }} />} {...props} />
))(({ theme }) => ({
  backgroundColor: getChromeColor(theme, theme.palette.background.default),
  flexDirection: "row-reverse",
  "& .MuiAccordionSummary-expandIconWrapper.Mui-expanded": { transform: "rotate(90deg)" },
  "& .MuiAccordionSummary-content": { marginLeft: theme.spacing(1) },
  "&:hover": { fontWeight: "bolder" },
}));

const AccordionDetails = styled(MuiAccordionDetails)(({ theme }) => ({ padding: theme.spacing(1) }));

/** Matches the (lower-cased) filter against name, label, group, keywords of the param and of its widget */
function matchesFilter(widgets: SettingsWidget[], name: string, param: ISettingsParam, filter: string): boolean {
  if (filter.length <= 1) return true;
  const haystack = [
    name,
    param.label ?? "",
    param.group ?? "",
    ...(param.keywords ?? []),
    ...(findWidget(widgets, name, param)?.keywords ?? []),
  ];
  return haystack.some((s) => s.toLocaleLowerCase().includes(filter));
}

/* ======================== Group items =========================== */

type WidgetItem = { kind: "widget"; widget: SettingsWidget; entries: SettingsEntry[] };
type GroupItem = WidgetItem | { kind: "param"; entry: SettingsEntry };

/** Params claimed by a widget are collected into one item, all others use the standard renderer */
function buildItems(widgets: SettingsWidget[], params: SettingsEntry[]): GroupItem[] {
  const items: GroupItem[] = [];
  const widgetItems = new Map<string, WidgetItem>();
  for (const entry of params) {
    const widget = findWidget(widgets, entry.name, entry.param);
    if (!widget) {
      if (getFieldKind(entry.param)) items.push({ kind: "param", entry });
      continue;
    }
    let item = widgetItems.get(widget.id);
    if (!item) {
      item = { kind: "widget", widget, entries: [] };
      widgetItems.set(widget.id, item);
      items.push(item); // placed at the first occurrence
    }
    item.entries.push(entry);
  }
  return items;
}

/* ======================== Export / import types =========================== */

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

export interface IGroupEntry {
  group: string;
  params: { name: string; param: ISettingsParam }[];
  forceExpanded: boolean;
}

function toggleIn(setter: React.Dispatch<React.SetStateAction<Set<string>>>, ns: string): void {
  setter((prev) => {
    const next = new Set(prev);
    if (next.has(ns)) next.delete(ns);
    else next.add(ns);
    return next;
  });
}

/* ======================== Component =========================== */

export interface PanelLogger {
  info: (message: string, details: string, title: string) => void;
  error: (message: string, details: string, title: string) => void;
}

export interface SettingsPanelProps {
  widgets?: SettingsWidget[];
  logger: PanelLogger;
  /** "LEFT" or "RIGHT": location of the export/import/reset buttons */
  buttonLocation: string;
  /** Group for params without `group` */
  defaultGroup?: string;
  /** Namespaces that are not preselected in the reset dialog (e.g. imported user data) */
  preserveOnReset?: string[];
}

export function SettingsPanel({
  widgets = [],
  logger,
  buttonLocation,
  defaultGroup = "Application",
  preserveOnReset = ["themes"],
}: SettingsPanelProps) {
  const appStateCtx = useAppStateContext();
  const settingsCtx = useSettingsContext();
  const fileInputRef = useRef<HTMLInputElement>(null);
  const [expanded, setExpanded] = useState<string[]>([]);
  const [filter, setFilter] = useState("");
  const [exportDialogOpen, setExportDialogOpen] = useState(false);
  const [importDialogOpen, setImportDialogOpen] = useState(false);
  const [confirmResetOpen, setConfirmResetOpen] = useState(false);

  // Available namespaces from AppState
  const namespaces = useMemo(() => appStateCtx.getAllNamespaces(), [appStateCtx]);

  // Export selection state
  const [exportSettings, setExportSettings] = useState(true);
  const [exportSelectedNamespaces, setExportSelectedNamespaces] = useState<Set<string>>(new Set());

  // Import preview state
  const [importPreview, setImportPreview] = useState<ExportPayload | null>(null);
  const [importSettings, setImportSettings] = useState(true);
  const [importSelectedNamespaces, setImportSelectedNamespaces] = useState<Set<string>>(new Set());

  // Reset selection state
  const [resetSettings, setResetSettings] = useState(true);
  const [resetSelectedNamespaces, setResetSelectedNamespaces] = useState<Set<string>>(new Set());

  const toggleGroup = (panel: string): void => {
    setExpanded((prev) => (prev.includes(panel) ? prev.filter((item) => item !== panel) : [...prev, panel]));
  };

  /* ================ Groups ================ */

  const grouped = useMemo<IGroupEntry[]>(() => {
    const dict = new Map<string, SettingsEntry[]>();
    for (const item of settingsCtx.getParamList()) {
      if (!matchesFilter(widgets, item.name, item.param, filter)) continue;
      const group = item.param.group ?? defaultGroup;
      if (group === "hidden") continue;
      const list = dict.get(group) ?? [];
      list.push(item);
      dict.set(group, list);
    }
    return [...dict].map(([group, params]) => ({ group, params, forceExpanded: filter.length > 1 }));
  }, [settingsCtx.getParamList, filter, defaultGroup, widgets]);

  /* ================ Export ================ */

  const handleOpenExportDialog = (): void => {
    // Preselect all namespaces
    setExportSelectedNamespaces(new Set(namespaces));
    setExportSettings(true);
    setExportDialogOpen(true);
  };

  const handleExport = async (): Promise<void> => {
    try {
      const payload: ExportPayload = {
        _meta: {
          type: "full-backup",
          version: BACKUP_VERSION,
          settingsVersion: SETTINGS_VERSION,
          exportedAt: new Date().toISOString(),
          appVersion: getPersistenceConfig().appVersion ?? "unknown",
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
      a.download = `${getPersistenceConfig().names.backupFilePrefix}${new Date().toISOString().slice(0, 10)}.json`;
      a.click();
      // Revoke later: an immediate revoke can abort the download in some browsers
      setTimeout(() => URL.revokeObjectURL(url), 1000);

      setExportDialogOpen(false);
      logger.info("Settings exported successfully.", "", "Settings exported successfully.");
    } catch (error) {
      console.error("[SettingsImportExport] Export failed:", error);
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
      // Preselect everything that is available in the file
      setImportSettings(Boolean(preview.settings));
      setImportSelectedNamespaces(new Set(Object.keys(preview.appState ?? {})));
      setImportDialogOpen(true);
    } catch (error) {
      console.error("[SettingsImportExport] File parse failed:", error);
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
      console.error("[SettingsImportExport] Import failed:", error);
      logger.error("Import failed.", `${error}`, "Import failed.");
    }
  };

  /* ================ Reset ================ */

  const handleOpenResetDialog = (): void => {
    // Do not preselect "themes": imported user themes should survive a reset
    setResetSelectedNamespaces(new Set(namespaces.filter((ns) => !preserveOnReset.includes(ns))));
    setResetSettings(true);
    setConfirmResetOpen(true);
  };

  const handleReset = async (): Promise<void> => {
    try {
      if (resetSettings) await settingsCtx.resetAll();
      for (const ns of resetSelectedNamespaces) {
        await appStateCtx.removeNamespace(ns);
      }
      setConfirmResetOpen(false);
      logger.info("Settings/state reset according to selection.", "", "Settings/state reset according to selection.");
    } catch (error) {
      console.error("[SettingsImportExport] Reset failed:", error);
      logger.error("Reset failed.", `${error}`, "Reset failed.");
    }
  };

  const importNamespaces = useMemo(() => Object.keys(importPreview?.appState ?? {}), [importPreview]);

  /* ================ Rendering ================ */

  const renderItem = (item: GroupItem): React.ReactNode => {
    if (item.kind === "widget") {
      const Widget = item.widget.component;
      return (
        <Widget
          key={`widget-${item.widget.id}`}
          entries={item.entries}
          get={settingsCtx.get}
          getDefault={settingsCtx.getDefault}
          set={settingsCtx.set}
          setDebounced={settingsCtx.setDebounced}
          reset={settingsCtx.resetToDefault}
        />
      );
    }

    const { name, param } = item.entry;
    return (
      <SettingsField
        key={`param-${name}`}
        param={param}
        value={settingsCtx.get(name)}
        defaultValue={settingsCtx.getDefault(name)}
        onChange={(value) => settingsCtx.set(name, value)}
      />
    );
  };

  const buttons = (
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
  );

  return (
    <Stack sx={{ height: "100%", width: "99%" }}>
      <Stack direction="row" spacing={0.5} sx={{ alignItems: "center" }}>
        {buttonLocation === "LEFT" && buttons}
        <SearchBar
          onSearch={(value) => setFilter(value.toLocaleLowerCase())}
          placeholder="Filter Parameter"
          defaultValue=""
        />
        {buttonLocation === "RIGHT" && buttons}
        {/* Hidden file input for import */}
        <input
          ref={fileInputRef}
          type="file"
          accept=".json"
          style={{ display: "none" }}
          onChange={(event) => void handleFileChange(event)}
        />
      </Stack>

      <Box sx={{ height: "100%", width: "100%", overflow: "auto" }}>
        {grouped.map(({ group, params, forceExpanded }) => (
          <Accordion
            key={`${group}-accordion`}
            expanded={expanded.includes(group) || forceExpanded}
            onChange={() => toggleGroup(group)}
          >
            <AccordionSummary aria-controls={`${group}-content`} id={`${group}-header`}>
              <Typography style={{ fontWeight: "inherit" }}>{group}</Typography>
            </AccordionSummary>
            <AccordionDetails>
              <Stack spacing="0.7em" sx={{ margin: 0 }}>
                {buildItems(widgets, params).map(renderItem)}
              </Stack>
            </AccordionDetails>
          </Accordion>
        ))}
      </Box>

      {/* ================ Export Dialog ================ */}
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

      {/* ================ Import Dialog ================ */}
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

      {/* ================ Reset Dialog ================ */}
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
    </Stack>
  );
}
