export interface ThemeFolderListing {
  result: boolean;
  entries: { name: string; path: string }[];
  message: string;
}

export interface ThemeFileResult {
  result: boolean;
  content: string;
  message: string;
}

/** Desktop only: scanning a folder of theme files goes through the main process. */
export interface ThemeFolderApi {
  listDirectory: (dirPath: string, extension: string) => Promise<ThemeFolderListing>;
  readTextFile: (filePath: string) => Promise<ThemeFileResult>;
  openDirectory?: (defaultPath: string) => Promise<string | null>;
}

export interface ThemeLogger {
  info: (message: string, details: string, title: string) => void;
  warn: (message: string, details: string, title: string) => void;
  error: (message: string, details: string, title: string) => void;
}

export interface ThemeConfig {
  /** Written into exported theme files */
  appVersion?: string;
  /** Not available in the browser: the folder scan is hidden then */
  folderApi?: ThemeFolderApi;
}

let current: ThemeConfig = {};

/** Call once before the first render. */
export function configureThemes(config: ThemeConfig): void {
  current = { ...config };
}

export function getThemeConfig(): ThemeConfig {
  return current;
}
