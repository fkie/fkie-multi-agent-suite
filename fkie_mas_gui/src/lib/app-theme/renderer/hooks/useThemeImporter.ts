import { useCallback } from "react";
import { type ThemeLogger } from "../config";
import { useAppThemeContext } from "../context/AppThemeContext";
import { AppTheme, ThemeValidationError } from "../themes/cosmicTheme";
import { parseThemeText, readThemeFiles, readThemeFolder, ThemeSource } from "../themes/themeIO";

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
  builtinIds: ReadonlySet<string>,
  addTheme: (theme: AppTheme) => "added" | "replaced" | "unchanged"
): ThemeImportReport {
  const report: ThemeImportReport = { added: [], replaced: [], unchanged: [], rejected: [] };
  for (const source of sources) {
    if (source.text === undefined) {
      report.rejected.push({ source: source.name, reason: source.error ?? "unreadable" });
      continue;
    }
    try {
      const theme = parseThemeText(source.name, source.text, builtinIds);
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

export interface UseThemeImporterOptions {
  logger: ThemeLogger;
  /** Folder for scanFolder() */
  themeFolder?: string;
}

export interface UseThemeImporterReturn {
  /** Import files chosen by the user (.ron or exported .json). Invalid themes are rejected. */
  importFiles: (files: File[]) => Promise<void>;
  /** Scan the configured theme folder. `manual` = user triggered, always reports a result. */
  scanFolder: (manual: boolean) => Promise<void>;
}

export function useThemeImporter({ logger, themeFolder }: UseThemeImporterOptions): UseThemeImporterReturn {
  const { addTheme, setActiveThemeId, builtinThemeIds } = useAppThemeContext();

  const report = useCallback(
    (r: ThemeImportReport, manual: boolean): void => {
      const changed = r.added.length + r.replaced.length;
      if (changed > 0) {
        const title = `Themes imported: ${r.added.length} added, ${r.replaced.length} replaced`;
        logger.info(title, [...r.added, ...r.replaced].join(", "), title);
      }
      if (r.rejected.length > 0) {
        const title = `${r.rejected.length} theme file(s) rejected`;
        logger.error(title, r.rejected.map((x) => `${x.source}: ${x.reason}`).join("\n"), title);
      }
      if (changed === 0 && r.rejected.length === 0 && manual) {
        const title = r.unchanged.length > 0 ? "Themes are up to date." : "No theme files found.";
        logger.info(title, "", title);
      }
    },
    [logger]
  );

  const importFiles = useCallback(
    async (files: File[]): Promise<void> => {
      try {
        const result = applySources(await readThemeFiles(files), builtinThemeIds, addTheme);
        report(result, true);
        // Manual import only: activate the last successfully imported theme.
        // The folder scan must not change the user's selection.
        if (result.lastThemeId) setActiveThemeId(result.lastThemeId);
      } catch (error) {
        console.error("[useThemeImporter] Import failed:", error);
        logger.error("Theme import failed.", `${error}`, "Theme import failed.");
      }
    },
    [addTheme, setActiveThemeId, report, logger, builtinThemeIds]
  );

  const scanFolder = useCallback(
    async (manual: boolean): Promise<void> => {
      if (!themeFolder) return;
      try {
        const folder = await readThemeFolder(themeFolder);
        if (!folder) {
          if (manual) logger.warn("Folder scan is only available in the desktop app.", "", "Folder scan unavailable.");
          return;
        }
        if (folder.sources.length === 0 && folder.message) {
          if (manual) logger.warn("Theme folder scan", folder.message, folder.message);
          return;
        }
        report(applySources(folder.sources, builtinThemeIds, addTheme), manual);
      } catch (error) {
        console.error("[useThemeImporter] Scan failed:", error);
        if (manual) logger.error("Theme folder scan failed.", `${error}`, "Theme folder scan failed.");
      }
    },
    [themeFolder, addTheme, report, logger, builtinThemeIds]
  );

  return { importFiles, scanFolder };
}
