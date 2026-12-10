import { Monaco } from "@monaco-editor/react";
import { languages } from "monaco-editor";

import { TFileRange } from "@/types";

export type TExecLanguage = "ros2xml" | "python";

export type TExecContext = {
  /** Raw (unresolved) package expression of the same tag/line, e.g. "my_pkg" or "$(var pkg)" */
  pkgExpr: string;
  /** Range replaced by a suggestion (the whole attribute value) */
  range: TFileRange;
};

const XML_EXEC_TAGS = /^<(?:node|node_container)(?=[\s/>]|$)/;

/**
 * Detects if the cursor is inside the value of exec="..." (ROS 2 XML) or executable='...' (Python).
 * The package is searched in the same tag (XML) or in the same line (Python).
 */
export function detectExecContext(
  language: TExecLanguage,
  lineContent: string,
  lineNumber: number,
  column: number
): TExecContext | null {
  const before = lineContent.slice(0, column - 1);
  let scopeStart = 0;
  let scopeEnd = lineContent.length;
  let execAttr = "executable";
  let pkgAttr = "package";

  if (language === "ros2xml") {
    execAttr = "exec";
    pkgAttr = "pkg";
    scopeStart = before.lastIndexOf("<");
    if (scopeStart < 0) return null;
    const tagBefore = before.slice(scopeStart);
    // cursor must be inside an open <node ...> or <node_container ...> tag
    if (tagBefore.includes(">") || !XML_EXEC_TAGS.test(tagBefore)) return null;
    const gt = lineContent.indexOf(">", column - 1);
    if (gt >= 0) scopeEnd = gt;
  }

  const execMatch = new RegExp(`(?<![\\w-])${execAttr}\\s*=\\s*(["'])([^"']*)$`).exec(before.slice(scopeStart));
  if (!execMatch) return null;
  const quote = execMatch[1];
  const prefix = execMatch[2];
  // user is typing a substitution, no executable proposals
  if (prefix.includes("$")) return null;

  const scope = lineContent.slice(scopeStart, scopeEnd);
  const pkgMatch = new RegExp(`(?<![\\w-])${pkgAttr}\\s*=\\s*(["'])(.*?)\\1`).exec(scope);
  const pkgExpr = pkgMatch ? pkgMatch[2].trim() : "";

  // replace the complete value up to the closing quote
  const closing = lineContent.slice(column - 1).indexOf(quote);
  const restLength = Math.max(closing, 0);

  return {
    pkgExpr,
    range: {
      startLineNumber: lineNumber,
      endLineNumber: lineNumber,
      startColumn: before.length - prefix.length + 1,
      endColumn: column + restLength,
    },
  };
}

export async function createExecutableProposals(
  monaco: Monaco,
  ctx: TExecContext,
  packageNames: string[],
  getExecutables: (pkg: string) => Promise<string[]>
): Promise<languages.CompletionItem[]> {
  const items = new Map<string, languages.CompletionItem>();
  for (const pkg of packageNames) {
    let executables: string[] = [];
    try {
      executables = await getExecutables(pkg);
    } catch (error) {
      console.warn(`Could not get executables of '${pkg}': ${error}`);
    }
    for (const name of executables) {
      const key = `${pkg}/${name}`;
      if (items.has(key)) continue;
      items.set(key, {
        label: name,
        detail: pkg,
        kind: monaco.languages.CompletionItemKind.Function,
        documentation: `Executable of package \`${pkg}\``,
        insertText: name,
        sortText: name,
        range: ctx.range,
      });
    }
  }
  return [...items.values()];
}
