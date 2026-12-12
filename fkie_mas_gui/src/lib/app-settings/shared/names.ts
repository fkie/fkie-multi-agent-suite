// shared/names.ts
export interface StorageNames {
  /** "mas" */
  slug: string;
  /** "mas-" -> mas-settings.json, mas-state.json */
  filePrefix: string;
  /** "MAS_CONFIG_DIR" */
  configDirEnv: string;
  /** "MAS_API_TOKEN" */
  apiTokenEnv: string;
  /** "mas.apiToken" (browser localStorage) */
  tokenStorageKey: string;
  /** "mas-backup-" (export file name) */
  backupFilePrefix: string;
}

export function deriveNames(appName: string): StorageNames {
  const slug = appName
    .trim()
    .toLowerCase()
    .replace(/[^a-z0-9]+/g, "-")
    .replace(/^-+|-+$/g, "");
  if (!slug) throw new Error("appName must not be empty");
  const env = slug.toUpperCase().replace(/-/g, "_");
  return {
    slug,
    filePrefix: `${slug}-`,
    configDirEnv: `${env}_CONFIG_DIR`,
    apiTokenEnv: `${env}_API_TOKEN`,
    tokenStorageKey: `${slug}.apiToken`,
    backupFilePrefix: `${slug}-backup-`,
  };
}
