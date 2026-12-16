export interface WindowNames {
  /** "mas" */
  slug: string;
  /** "mas-window-prefs.json" */
  prefsFile: string;
  /** Name used before the package existed */
  legacyPrefsFile: string;
}

export function deriveWindowNames(appName: string): WindowNames {
  const slug = appName
    .trim()
    .toLowerCase()
    .replace(/[^a-z0-9]+/g, "-")
    .replace(/^-+|-+$/g, "");
  if (!slug) throw new Error("appName must not be empty");
  return { slug, prefsFile: `${slug}-window-prefs.json`, legacyPrefsFile: "window-prefs.json" };
}
