import { getThemeConfig, type ThemeFolderApi } from "../config";
import {
  APP_THEME_VERSION,
  AppTheme,
  MAX_THEME_FILE_SIZE,
  parseCosmicTheme,
  ThemeValidationError,
  validateAppTheme,
} from "./cosmicTheme";
/* ======================== Types =========================== */

/** A theme file that was read (text) or could not be read (error). */
export type ThemeSource = { name: string; text?: string; error?: string };

const MAX_IMPORT_FILES = 50;

/* ======================== Parsing =========================== */

/**
 * Accepts COSMIC RON text or the JSON produced by themeToExportJson().
 * @param builtinIds ids that are reserved for built-in themes
 * @throws ThemeValidationError
 */
export function parseThemeText(fileName: string, text: string, builtinIds: ReadonlySet<string>): AppTheme {
  if (text.length > MAX_THEME_FILE_SIZE) {
    throw new ThemeValidationError(`file: too large (max ${MAX_THEME_FILE_SIZE} characters)`);
  }
  if (text.trimStart().startsWith("{")) {
    let json: unknown;
    try {
      json = JSON.parse(text);
    } catch {
      throw new ThemeValidationError("Invalid JSON");
    }
    const wrapped = typeof json === "object" && json !== null && "_meta" in json && "theme" in json;
    return validateAppTheme(wrapped ? (json as { theme: unknown }).theme : json, builtinIds);
  }
  return parseCosmicTheme(fileName, text, builtinIds);
}

/* ======================== Export =========================== */

/** Built-in themes are exported as a copy, because built-in ids are rejected on import. */
function exportable(theme: AppTheme): AppTheme {
  const base = theme.builtin ? { ...theme, id: `${theme.id}-copy`, name: `${theme.name} (copy)` } : theme;
  return { ...base, builtin: false };
}

export function themeToExportJson(theme: AppTheme): string {
  return JSON.stringify(
    {
      _meta: {
        type: "app-theme",
        version: APP_THEME_VERSION,
        exportedAt: new Date().toISOString(),
        appVersion: getThemeConfig().appVersion ?? "unknown",
      },
      theme: exportable(theme),
    },
    null,
    2
  );
}

export function themeExportFileName(theme: AppTheme): string {
  return `theme-${exportable(theme).id}.json`; // ids are validated slugs: safe as file name
}

export function downloadTextFile(fileName: string, text: string): void {
  const url = URL.createObjectURL(new Blob([text], { type: "application/json" }));
  const a = document.createElement("a");
  a.href = url;
  a.download = fileName;
  a.click();
  // revoke later: some browsers cancel the download if the URL disappears immediately
  setTimeout(() => URL.revokeObjectURL(url), 10_000);
}

/* ======================== Reading =========================== */

/** Reads files of an <input type="file">. */
export async function readThemeFiles(files: File[]): Promise<ThemeSource[]> {
  const sources: ThemeSource[] = [];
  for (const file of files.slice(0, MAX_IMPORT_FILES)) {
    if (file.size > MAX_THEME_FILE_SIZE) {
      sources.push({ name: file.name, error: `file: too large (max ${MAX_THEME_FILE_SIZE} bytes)` });
      continue;
    }
    try {
      sources.push({ name: file.name, text: await file.text() });
    } catch (error) {
      sources.push({ name: file.name, error: String(error) });
    }
  }
  if (files.length > MAX_IMPORT_FILES) {
    sources.push({ name: "(skipped)", error: `only the first ${MAX_IMPORT_FILES} files are imported` });
  }
  return sources;
}

/**
 * Reads all .ron files of a folder through the main process.
 * @returns null if the desktop API is not available (browser / headless mode)
 */
export async function readThemeFolder(
  folder: string,
  api: ThemeFolderApi | undefined = getThemeConfig().folderApi
): Promise<{ sources: ThemeSource[]; message: string } | null> {
  if (!api) return null;
  if (!api.listDirectory || !api.readTextFile) return null;

  const listing = await api.listDirectory(folder, ".ron");
  if (!listing.result) return { sources: [], message: listing.message };

  const sources: ThemeSource[] = [];
  for (const entry of listing.entries) {
    const file = await api.readTextFile(entry.path);
    sources.push(file.result ? { name: entry.name, text: file.content } : { name: entry.name, error: file.message });
  }
  return { sources, message: listing.message };
}
