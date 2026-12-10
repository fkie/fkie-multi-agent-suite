import { Monaco } from "@monaco-editor/react";
import { languages } from "monaco-editor";

import { PathItem, RosPackage } from "@/renderer/models";
import { TFileRange } from "@/types";

export type TPathSubstitution = "find-pkg-share" | "find-pkg-prefix";

export type TPathContext = {
  substitution: TPathSubstitution;
  /** Raw (unresolved) package expression, e.g. "my_pkg" or "$(var pkg)" */
  pkgExpr: string;
  /** Directory typed so far after the substitution, e.g. "/launch/sub/" (starts and ends with "/") */
  dirPart: string;
  /** Range of the path segment which is replaced by a suggestion */
  range: TFileRange;
};

// $(find-pkg-share <pkg>)/<typed path>  directly in front of the cursor
// <pkg> may contain one level of nested substitution, e.g. $(var pkg)
const PKG_PATH_REGEX = /\$\(\s*(find-pkg-share|find-pkg-prefix)\s+((?:\$\([^()]*\)|[^()\s])+)\s*\)(\/[^"'\s$<>]*)$/;

/** Detects if the cursor is behind "$(find-pkg-share|find-pkg-prefix <pkg>)/..." */
export function detectPathContext(lineContent: string, lineNumber: number, column: number): TPathContext | null {
  const before = lineContent.slice(0, column - 1);
  const match = PKG_PATH_REGEX.exec(before);
  if (!match) return null;

  const typed = match[3];
  const lastSlash = typed.lastIndexOf("/");
  const dirPart = typed.slice(0, lastSlash + 1);
  const partial = typed.slice(lastSlash + 1);
  // replace also the rest of the current segment behind the cursor
  const rest = /^[^"'\s/$<>]*/.exec(lineContent.slice(column - 1))?.[0] ?? "";

  return {
    substitution: match[1] as TPathSubstitution,
    pkgExpr: match[2].trim(),
    dirPart,
    range: {
      startLineNumber: lineNumber,
      endLineNumber: lineNumber,
      startColumn: column - partial.length,
      endColumn: column + rest.length,
    },
  };
}

/** Returns the directory a substitution points to: share directory or install prefix */
export function packageBasePath(pkg: RosPackage, substitution: TPathSubstitution): string {
  // RosPackage.path is <prefix>/share/<name>
  const sharePath = pkg.path.replace(/\/+$/, "");
  if (substitution === "find-pkg-share") return sharePath;
  const suffix = `/share/${pkg.name}`;
  return sharePath.endsWith(suffix) ? sharePath.slice(0, -suffix.length) : sharePath.replace(/\/[^/]+\/[^/]+$/, "");
}

function baseName(path: string): string {
  return (
    path
      .split("/")
      .filter((s) => s.length > 0)
      .pop() ?? ""
  );
}

export async function createPathProposals(
  monaco: Monaco,
  ctx: TPathContext,
  packages: RosPackage[],
  listDirectory: (path: string) => Promise<PathItem[]>
): Promise<languages.CompletionItem[]> {
  const items = new Map<string, languages.CompletionItem>();
  for (const pkg of packages) {
    let entries: PathItem[] = [];
    try {
      entries = await listDirectory(`${packageBasePath(pkg, ctx.substitution)}${ctx.dirPart}`);
    } catch (error) {
      console.warn(`Could not list directory of '${pkg.name}': ${error}`);
    }
    for (const entry of entries) {
      const name = baseName(entry.path);
      if (!name) continue;
      const isDir = entry.type === "dir" || entry.type === "package";
      const key = `${isDir ? "d" : "f"}:${name}`;
      if (items.has(key)) continue;
      items.set(key, {
        label: isDir ? `${name}/` : name,
        filterText: name,
        sortText: `${isDir ? "0" : "1"}_${name}`,
        detail: packages.length > 1 ? pkg.name : undefined,
        kind: isDir ? monaco.languages.CompletionItemKind.Folder : monaco.languages.CompletionItemKind.File,
        insertText: isDir ? `${name}/` : name,
        // open the next level directly after a folder was selected
        command: isDir ? { id: "editor.action.triggerSuggest", title: "Suggest next path segment" } : undefined,
        range: ctx.range,
      });
    }
  }
  return [...items.values()];
}
