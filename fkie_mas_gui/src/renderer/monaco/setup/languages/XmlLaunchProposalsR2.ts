import { Monaco } from "@monaco-editor/react";
import { editor, languages } from "monaco-editor";

import { RosPackage } from "@/renderer/models";
import { TFileRange } from "@/types";
import { getTagAttributeProposals, getTagProposals } from "./Proposals/ProposalsR2";

export async function createXMLDependencyProposalsR2(
  monaco: Monaco | null,
  range: TFileRange,
  lineContent: string,
  packages: RosPackage[]
): Promise<languages.CompletionItem[]> {
  if (!monaco) return [];
  // List of suggestions
  return [
    ...(await createAttributeSuggestionsFromTag(monaco, range, lineContent)),
    ...(await getTagProposals(monaco, range, lineContent)),
    ...createPackageList(packages, monaco, range),
  ];
}

function createPackageList(packages: RosPackage[], monaco: Monaco, range: TFileRange): languages.CompletionItem[] {
  const result = packages?.map((item: RosPackage) => {
    return {
      label: `${item.name}`,
      kind: monaco.languages.CompletionItemKind.Field,
      insertText: `${item.name}`,
      insertTextRules: monaco.languages.CompletionItemInsertTextRule.InsertAsSnippet,
      range,
    };
  });
  return result ? result : [];
}

async function createAttributeSuggestionsFromTag(
  monaco: Monaco,
  range: TFileRange,
  lineContent: string
): Promise<languages.CompletionItem[]> {
  const before = lineContent.slice(0, range.startColumn - 1);
  const tagStart = before.lastIndexOf("<");
  if (tagStart < 0) return [];

  // remove complete quoted values, e.g. if="$(eval 'a > b')"
  const tagBefore = before.slice(tagStart).replace(/"[^"]*"|'[^']*'/g, "");
  // the tag is already closed or the cursor is inside of an attribute value
  if (tagBefore.includes(">") || tagBefore.includes('"') || tagBefore.includes("'")) return [];

  const tagName = /^<([A-Za-z_][\w-]*)/.exec(tagBefore)?.[1];
  if (!tagName) return [];

  const proposals = await getTagAttributeProposals(monaco, range);
  return proposals.find((item) => item.tag === tagName)?.proposals ?? [];
}

// numeric values are the same as before (monaco SymbolKind)
const SYMBOL_KIND = { node: 5, param: 13, arg: 13, let: 14, set_env: 12, unset_env: 12 } as const;
type TSymbolTag = keyof typeof SYMBOL_KIND;

// tag body may contain '>' inside of quoted attribute values
const SYMBOL_TAG_REGEX = /<(node|param|arg|let|set_env|unset_env)(?=[\s/>])((?:"[^"]*"|'[^']*'|[^>"'])*)>/g;
const ATTRIBUTE_REGEX = /([\w:.-]+)\s*=\s*(?:"([^"]*)"|'([^']*)')/g;

function parseAttributes(body: string): Map<string, string> {
  const attrs = new Map<string, string>();
  for (const m of body.matchAll(ATTRIBUTE_REGEX)) {
    attrs.set(m[1], m[2] ?? m[3] ?? "");
  }
  return attrs;
}

function symbolName(tag: TSymbolTag, attrs: Map<string, string>): string | undefined {
  const name = attrs.get("name");
  if (!name) return undefined;
  switch (tag) {
    case "node":
      return `<node> ${name} exec="${attrs.get("exec") ?? ""}" pkg="${attrs.get("pkg") ?? ""}"`;
    case "param":
      return `<param> ${name}: ${attrs.get("value") ?? ""}`;
    case "arg":
      return `<arg> ${name}: ${attrs.get("value") || attrs.get("default") || ""}`;
    case "let":
      return `<let> ${name}: ${attrs.get("value") ?? ""}`;
    case "set_env":
      return `<set_env> ${name}: ${attrs.get("value") ?? ""}`;
    case "unset_env":
      return `<unset_env> ${name}`;
    default:
      return undefined;
  }
}

export function createDocumentSymbolsR2(model: editor.ITextModel /*, token*/): languages.DocumentSymbol[] {
  // blank out comments, but keep offsets and line breaks
  const text = model.getValue().replace(/<!--[\s\S]*?-->/g, (comment) => comment.replace(/[^\n]/g, " "));
  const symbolList: languages.DocumentSymbol[] = [];

  for (const match of text.matchAll(SYMBOL_TAG_REGEX)) {
    const tag = match[1] as TSymbolTag;
    const name = symbolName(tag, parseAttributes(match[2]));
    if (!name) continue;

    const index = match.index ?? 0;
    const start = model.getPositionAt(index);
    const end = model.getPositionAt(index + match[0].length);
    const selectionEnd = model.getPositionAt(index + tag.length + 1);
    symbolList.push({
      range: {
        startLineNumber: start.lineNumber,
        startColumn: start.column,
        endLineNumber: end.lineNumber,
        endColumn: end.column,
      },
      name,
      kind: SYMBOL_KIND[tag],
      detail: "",
      containerName: "",
      tags: [],
      selectionRange: {
        startLineNumber: start.lineNumber,
        startColumn: start.column,
        endLineNumber: selectionEnd.lineNumber,
        endColumn: selectionEnd.column,
      },
    });
  }

  return symbolList;
}
