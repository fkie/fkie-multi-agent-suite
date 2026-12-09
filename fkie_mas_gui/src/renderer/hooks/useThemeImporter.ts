import { useCallback } from "react";
import { useSetting } from "@/renderer/hooks/useSetting";
import { ThemeValidationError } from "@/renderer/themes/cosmicTheme";
import { parseThemeText, readThemeFiles, readThemeFolder, ThemeSource } from "@/renderer/themes/themeIO";
import { useAppThemeContext } from "../context/AppThemeContext";
import { useLoggingActions } from "../context/LoggingContext";

export interface ThemeImportReport {
  added: string[];
  replaced: string[];
  unchanged: string[];
  rejected: { source: string; reason: string }[];
  /** Id of the last successfully processed theme (added, replaced or unchanged). */
  lastThemeId?: string;
}

function applySources(
  sources: ThemeSource[],
  addTheme: (theme: ReturnType<typeof parseThemeText>) => "added" | "replaced" | "unchanged"
): ThemeImportReport {
  const report: ThemeImportReport = { added: [], replaced: [], unchanged: [], rejected: [] };
  for (const source of sources) {
    if (source.text === undefined) {
      report.rejected.push({ source: source.name, reason: source.error ?? "unreadable" });
      continue;
    }
    try {
      const theme = parseThemeText(source.name, source.text);
      const result = addTheme(theme); // throws if invalid or reserved id
      report[result].push(`${theme.name}-${theme.mode}`);
      // Only set after addTheme succeeded, so rejected themes are never selected
      report.lastThemeId = theme.id;
    } catch (error) {
      const reason = error instanceof ThemeValidationError ? error.message : `Unexpected error: ${String(error)}`;
      report.rejected.push({ source: source.name, reason });
    }
  }
  return report;
}

export interface UseThemeImporterReturn {
  /** Import files chosen by the user (.ron or exported .json). Invalid themes are rejected. */
  importFiles: (files: File[]) => Promise<void>;
  /** Scan the configured theme folder. `manual` = user triggered, always reports a result. */
  scanFolder: (manual: boolean) => Promise<void>;
}

export function useThemeImporter(): UseThemeImporterReturn {
  const { addTheme, setActiveThemeId } = useAppThemeContext();
  const [themeFolder] = useSetting<string>("themeFolder");
  const logCtx = useLoggingActions();

  const report = useCallback(
    (r: ThemeImportReport, manual: boolean): void => {
      const changed = r.added.length + r.replaced.length;
      if (changed > 0) {
        const title = `Themes imported: ${r.added.length} added, ${r.replaced.length} replaced`;
        logCtx.info(title, [...r.added, ...r.replaced].join(", "), title);
      }
      if (r.rejected.length > 0) {
        const title = `${r.rejected.length} theme file(s) rejected`;
        logCtx.error(title, r.rejected.map((x) => `${x.source}: ${x.reason}`).join("\n"), title);
      }
      if (changed === 0 && r.rejected.length === 0 && manual) {
        const title = r.unchanged.length > 0 ? "Themes are up to date." : "No theme files found.";
        logCtx.info(title, "", title);
      }
    },
    [logCtx]
  );

  const importFiles = useCallback(
    async (files: File[]): Promise<void> => {
      try {
        const result = applySources(await readThemeFiles(files), addTheme);
        report(result, true);
        // Manual import only: activate the last successfully imported theme.
        // The folder scan must not change the user's selection.
        if (result.lastThemeId) setActiveThemeId(result.lastThemeId);
      } catch (error) {
        console.error("[useThemeImporter] Import failed:", error);
        logCtx.error("Theme import failed.", `${error}`, "Theme import failed.");
      }
    },
    [addTheme, setActiveThemeId, report, logCtx]
  );

  const scanFolder = useCallback(
    async (manual: boolean): Promise<void> => {
      if (!themeFolder) return;
      try {
        const folder = await readThemeFolder(themeFolder);
        if (!folder) {
          if (manual) logCtx.warn("Folder scan is only available in the desktop app.", "", "Folder scan unavailable.");
          return;
        }
        if (folder.sources.length === 0 && folder.message) {
          if (manual) logCtx.warn("Theme folder scan", folder.message, folder.message);
          return;
        }
        report(applySources(folder.sources, addTheme), manual);
      } catch (error) {
        console.error("[useThemeImporter] Scan failed:", error);
        if (manual) logCtx.error("Theme folder scan failed.", `${error}`, "Theme folder scan failed.");
      }
    },
    [themeFolder, addTheme, report, logCtx]
  );

  return { importFiles, scanFolder };
}
