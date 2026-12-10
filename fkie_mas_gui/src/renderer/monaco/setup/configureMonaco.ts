import { editor, IDisposable, IMarkdownString, IPosition, languages, Position } from "monaco-editor";

import { IMonacoContext } from "@/renderer/context/MonacoContext";
import { IRosContext } from "@/renderer/context/RosContext";
import { getFileName, RosPackage } from "@/renderer/models";
import { createUriPath, fileFromUriPath, providerIdFromEditorId, providerIdFromUriPath } from "../utils";
import { createExecutableProposals, detectExecContext } from "./languages/ExecutableProposals";
import { createPathProposals, detectPathContext } from "./languages/PathProposals";
import { PythonLanguage } from "./languages/PythonLaunchHighlighter";
import { createPythonLaunchProposals } from "./languages/PythonLaunchProposals";
import XmlBeautify from "./languages/XmlBeautify";
import { Ros1XmlLanguage } from "./languages/XmlLaunchHighlighter";
import { Ros2XmlLanguage } from "./languages/XmlLaunchHighlighterR2";
import { createDocumentSymbols, createXMLDependencyProposals } from "./languages/XmlLaunchProposals";
import { createDocumentSymbolsR2, createXMLDependencyProposalsR2 } from "./languages/XmlLaunchProposalsR2";
import { ResolverCacheEntry, replaceAllXmlVars } from "./resolveUtils";

export const SUPPORTED_FILES = ["ros2xml", "ros1xml", "launch", "python", "yaml"];

/** Languages for which completion proposals are available */
const COMPLETION_LANGUAGES = ["ros1xml", "ros2xml", "python"];

export type PackagesMap = Map<string, RosPackage[]>;

type RuntimeState = {
  initialized: boolean;
  disposables: IDisposable[];
};

const runtimeState: RuntimeState = {
  initialized: false,
  disposables: [],
};

function formatXml(xml: string, tab = 2): string {
  return new XmlBeautify().beautify(xml, tab);
}

function initLanguages(
  monacoCtxRef: React.RefObject<IMonacoContext | null>,
  rosCtxRef: React.RefObject<IRosContext>
): IDisposable[] {
  // JS/TS aggressive sync
  if (!monacoCtxRef.current) return [];
  const m = monacoCtxRef.current.monaco;
  if (!m) return [];
  const newDisposables: IDisposable[] = [];
  // m.languages.typescript.javascriptDefaults.setEagerModelSync(true);
  // m.languages.typescript.typescriptDefaults.setEagerModelSync(true);

  // ros2xml
  m.languages.register({ id: "ros2xml" });
  newDisposables.push(m.languages.setMonarchTokensProvider("ros2xml", Ros2XmlLanguage));
  newDisposables.push(
    m.languages.setLanguageConfiguration("ros2xml", {
      comments: { blockComment: ["<!--", "-->"] },
      autoClosingPairs: [
        { open: "<", close: ">" },
        { open: '"', close: '"' },
        { open: "'", close: "'" },
      ],
      brackets: [["<", ">"]],
      onEnterRules: [{ beforeText: />/, afterText: /<\//, action: { indentAction: 2 } }],
    })
  );
  newDisposables.push(
    m.languages.registerDocumentFormattingEditProvider("ros2xml", {
      provideDocumentFormattingEdits(model) {
        return [
          {
            range: model.getFullModelRange(),
            text: formatXml(model.getValue()),
          },
        ];
      },
    })
  );
  newDisposables.push(
    m.languages.registerHoverProvider("ros2xml", {
      provideHover(model, position) {
        const wordInfo = model.getWordAtPosition(position);
        if (!wordInfo) return null;
        if (wordInfo.word === "false" || wordInfo.word === "true") {
          return {
            range: new m.Range(position.lineNumber, wordInfo.startColumn, position.lineNumber, wordInfo.endColumn),
            contents: [{ value: "Use uppercase True/False, otherwise some eval statements may fail." }],
          };
        }
        return null;
      },
    })
  );

  // ros1xml
  m.languages.register({ id: "ros1xml" });
  newDisposables.push(m.languages.setMonarchTokensProvider("ros1xml", Ros1XmlLanguage));
  newDisposables.push(
    m.languages.setLanguageConfiguration("ros1xml", {
      comments: { blockComment: ["<!--", "-->"] },
      autoClosingPairs: [
        { open: "<", close: ">" },
        { open: '"', close: '"' },
      ],
      brackets: [["<", ">"]],
      onEnterRules: [{ beforeText: />/, afterText: /<\//, action: { indentAction: 2 } }],
    })
  );
  newDisposables.push(
    m.languages.registerDocumentFormattingEditProvider("ros1xml", {
      provideDocumentFormattingEdits(model) {
        return [
          {
            range: model.getFullModelRange(),
            text: formatXml(model.getValue()),
          },
        ];
      },
    })
  );

  // python
  // python (the built-in language is reused, only the tokenizer is replaced)
  if (!m.languages.getLanguages().some((l) => l.id === "python")) {
    m.languages.register({ id: "python" });
  }
  newDisposables.push(m.languages.setMonarchTokensProvider("python", PythonLanguage));

  // Add symbols XML and launch files
  newDisposables.push(
    m.languages.registerDocumentSymbolProvider("ros2xml", {
      displayName: "ROS Symbols",
      provideDocumentSymbols: (model: editor.ITextModel /*, token: CancellationToken */) => {
        return createDocumentSymbolsR2(model);
      },
    })
  );
  newDisposables.push(
    m.languages.registerDocumentSymbolProvider("ros1xml", {
      displayName: "ROS Symbols",
      provideDocumentSymbols: (model: editor.ITextModel /*, token: CancellationToken */) => {
        return createDocumentSymbols(model);
      },
    })
  );

  // add proposals
  for (const e of COMPLETION_LANGUAGES) {
    newDisposables.push(
      m.languages.registerCompletionItemProvider(e, {
        // "/" opens the path proposals directly after "$(find-pkg-share pkg)/" (ROS 2 XML only)
        triggerCharacters: e === "ros2xml" ? ["/"] : undefined,
        provideCompletionItems: async (model, position, context) => {
          const word = model.getWordUntilPosition(position);
          const range = {
            startLineNumber: position.lineNumber,
            endLineNumber: position.lineNumber,
            startColumn: word.startColumn,
            endColumn: word.endColumn,
          };

          const lineContent = model.getLineContent(position.lineNumber);
          const providerId = providerIdFromUriPath(model.uri.path);
          const provider = rosCtxRef.current.getProviderById(providerId);
          let packages: RosPackage[] = [];
          if (provider) {
            packages = provider.packages;
          }

          // 1. path proposals behind $(find-pkg-share <pkg>)/ and $(find-pkg-prefix <pkg>)/
          if (e === "ros2xml") {
            const pathCtx = detectPathContext(lineContent, position.lineNumber, position.column);
            if (pathCtx) {
              if (!provider) return { suggestions: [] };
              const names = resolvePackageExpr(monacoCtxRef, model, position.lineNumber, pathCtx.pkgExpr);
              const pkgs = packages.filter((p) => names.includes(p.name));
              return {
                suggestions: await createPathProposals(m, pathCtx, pkgs, (path) => provider.getDirectoryList(path)),
              };
            }
          }

          // 2. "/" was typed, but not inside a path context (e.g. "</node>"): no proposals
          if (
            context.triggerKind === m.languages.CompletionTriggerKind.TriggerCharacter &&
            context.triggerCharacter === "/"
          ) {
            return { suggestions: [] };
          }

          // 3. executable proposals inside exec="..." (ROS 2 XML) or executable='...' (Python)
          if (e === "ros2xml" || e === "python") {
            const execCtx = detectExecContext(e, lineContent, position.lineNumber, position.column);
            if (execCtx) {
              if (!provider) return { suggestions: [] };
              const known = new Set(packages.map((p) => p.name));
              // if the package list is not loaded yet, ask the daemon anyway
              const pkgNames = resolvePackageExpr(monacoCtxRef, model, position.lineNumber, execCtx.pkgExpr).filter(
                (name) => known.size === 0 || known.has(name)
              );
              return {
                suggestions: await createExecutableProposals(m, execCtx, pkgNames, (pkg) =>
                  provider.getPackageExecutables(pkg)
                ),
              };
            }
          }

          // 4. default proposals
          switch (e) {
            case "python":
              return {
                suggestions: await createPythonLaunchProposals(m, range, model.getValue(), packages),
              };
            case "ros1xml":
              return {
                suggestions: await createXMLDependencyProposals(m, range, lineContent, packages),
              };
            case "ros2xml":
              return {
                suggestions: await createXMLDependencyProposalsR2(m, range, lineContent, packages),
              };
            default:
              return {
                suggestions: [],
              };
          }
        },
      })
    );
  }
  return newDisposables;
}

export function registerLaunchLinkProvider(monacoCtxRef: React.RefObject<IMonacoContext | null>): IDisposable[] {
  const monacoCtx = monacoCtxRef.current;
  if (!monacoCtx) return [];
  if (!monacoCtx.monaco) return [];

  const newDisposables: IDisposable[] = [];

  for (const e of SUPPORTED_FILES) {
    newDisposables.push(
      monacoCtx.monaco.languages.registerLinkProvider(e, {
        provideLinks(model) {
          if (!monacoCtxRef.current) return;
          // async link computation may run after the model was disposed
          if (model.isDisposed()) return { links: [] };
          const text = model.getValue();
          const currentFile = fileFromUriPath(model.uri.path);
          const links: languages.ILink[] = [];
          const editorIds = monacoCtxRef.current.modelRegistry()?.getEditorsByModels([model]);
          const providerId = providerIdFromUriPath(model.uri.path);
          for (const editorId of editorIds || []) {
            const resolver = monacoCtxRef.current.getResolver(editorId);
            if (!resolver) {
              console.log(`no resolver for ${editorId}`);
              continue;
            }
            // TODO: Should the cache be created when the resolver is created?
            const cache: ResolverCacheEntry[] = [];
            for (const match of resolver.extractIncludes(text, e, currentFile)) {
              const start = model.getPositionAt(match.offset);
              const end = model.getPositionAt(match.offset + match.value.length);
              cache.push({ start, end, match });

              if (providerId) {
                links.push({
                  range: {
                    startLineNumber: start.lineNumber,
                    startColumn: start.column,
                    endLineNumber: end.lineNumber,
                    endColumn: end.column,
                  },
                  url: createUriPath(providerId, match.resolved),
                });
              }
            }
            resolver.cache.set(currentFile, cache);
          }

          return { links };
        },
      })
    );
  }
  return newDisposables;
}

function getVarAtPosition(model: editor.ITextModel, position: Position): string | undefined {
  const lineContent = model.getLineContent(position.lineNumber);

  // Example: $(var myVar)
  const regex = /\$\(\s*var\s+([^)]+?)\s*\)/g;
  let match: RegExpExecArray | null = regex.exec(lineContent);

  while (match !== null) {
    const fullMatch = match[0];
    const varName = match[1];

    const startColumn = match.index + 1; // Monaco columns are 1-based
    const endColumn = startColumn + fullMatch.length; // exclusive end, cursor behind ')' is accepted

    if (position.column >= startColumn && position.column <= endColumn) {
      return varName.trim();
    }
    match = regex.exec(lineContent);
  }

  return undefined;
}

export function registerLaunchHoverProvider(monacoCtxRef: React.RefObject<IMonacoContext | null>): IDisposable[] {
  const monacoCtx = monacoCtxRef.current;
  if (!monacoCtx?.monaco) return [];

  const newDisposables: IDisposable[] = [];

  for (const e of SUPPORTED_FILES) {
    newDisposables.push(
      monacoCtx.monaco.languages.registerHoverProvider(e, {
        provideHover(model, position) {
          const ctx = monacoCtxRef.current;
          if (!ctx) return;
          const currentFile = fileFromUriPath(model.uri.path);
          const editorIds = ctx.modelRegistry()?.getEditorsByModels([model]) ?? [];

          // several editors can share one model, avoid duplicated entries
          const contents: IMarkdownString[] = [];
          const seen = new Set<string>();
          const addContent = (value: string): void => {
            if (seen.has(value)) return;
            seen.add(value);
            contents.push({ value });
          };

          // 1. resolve the name of $(var myVar)
          const hoveredVar = getVarAtPosition(model, position);
          if (hoveredVar) {
            for (const editorId of editorIds) {
              const argVar = ctx.getResolver(editorId)?.getArgs(currentFile);
              if (!argVar) continue;

              let from = "";
              let arg = argVar.args.find((a) => a.name === hoveredVar);
              if (arg) {
                from = getFileName(argVar.from);
              } else {
                arg = argVar.topLevel.find((a) => a.name === hoveredVar);
                if (arg) {
                  from = "top level";
                } else {
                  arg = argVar.defaults.find((a) => a.name === hoveredVar);
                  if (arg) from = "default";
                }
              }
              if (arg) {
                addContent(`\`${hoveredVar}\` = **\`${String(arg.value ?? "")}\`** (${from})`);
                continue;
              }

              // search for <let .../> declarations
              // remove XML comments, but keep the line structure
              const textWithoutComments = stripXmlComments(model.getValue());
              const allLines = textWithoutComments.split("\n");
              // text up to the current line
              const textUpToPos = allLines.slice(0, position.lineNumber).join("\n");
              // regex for <let ... name="..." value="..."/>
              const letRegex = /<let\b([^>]*)\/>/g;
              let match: RegExpExecArray | null = letRegex.exec(textUpToPos);
              while (match !== null) {
                const attrs = match[1];
                const nameMatch = /name\s*=\s*"([^"]+)"/.exec(attrs);
                const valueMatch = /value\s*=\s*"([^"]+)"/.exec(attrs);
                if (nameMatch && valueMatch && nameMatch[1] === hoveredVar) {
                  const foundLine = textUpToPos.slice(0, match.index).split("\n").length;
                  const valueLines = allLines.slice(0, foundLine).join("\n");
                  const values = replaceAllXmlVars(valueMatch[1], currentFile, argVar, valueLines);
                  for (const value of values) {
                    addContent(`__${foundLine}__: \`${hoveredVar}\` = **\`${value}\`**`);
                  }
                }
                match = letRegex.exec(textUpToPos);
              }
            }
          }

          // 2. add include files
          for (const editorId of editorIds) {
            const cache = ctx.getResolver(editorId)?.cache.get(currentFile);
            for (const cached of cache ?? []) {
              if (!isInCachedRange(cached.start, cached.end, position)) continue;
              if (contents.length === 0) {
                addContent(`**${providerIdFromUriPath(model.uri.path)}**`);
              }
              const existsStr = cached.match.exists ? "" : "(**missing**)";
              addContent(
                `- ${cached.match.resolver === "daemon" ? "Resolved" : "⎇"}: ${existsStr}\`${cached.match.resolved}\``
              );
              if (cached.match.realpath && cached.match.resolved !== cached.match.realpath) {
                addContent(` -> Realpath: \`${cached.match.realpath}\``);
              }
            }
          }

          return contents.length > 0 ? { contents } : null;
        },
      })
    );
  }
  return newDisposables;
}

export function registerLaunchDefinitionProvider(monacoCtxRef: React.RefObject<IMonacoContext | null>): IDisposable[] {
  const monacoCtx = monacoCtxRef.current;
  if (!monacoCtx?.monaco) return [];
  const newDisposables: IDisposable[] = [];

  for (const e of SUPPORTED_FILES) {
    newDisposables.push(
      monacoCtx.monaco.languages.registerDefinitionProvider(e, {
        async provideDefinition(model, position) {
          const ctx = monacoCtxRef.current;
          if (!ctx?.monaco) return;
          const currentFile = fileFromUriPath(model.uri.path);
          const editorIds = ctx.modelRegistry()?.getEditorsByModels([model]) ?? [];
          for (const editorId of editorIds) {
            const providerId = providerIdFromEditorId(editorId);
            if (!providerId) continue;
            const cache = ctx.getResolver(editorId)?.cache.get(currentFile) ?? [];
            for (const cached of cache) {
              if (!isInCachedRange(cached.start, cached.end, position)) continue;
              // make sure the target model exists (loads it if necessary)
              const targetModel = await ctx.getModel(editorId, cached.match.resolved);
              if (!targetModel) continue;
              return {
                uri: ctx.monaco.Uri.file(createUriPath(providerId, cached.match.resolved)),
                range: new ctx.monaco.Range(1, 1, 1, 1),
              };
            }
          }
          return;
        },
      })
    );
  }
  return newDisposables;
}

/** Removes XML comments but keeps offsets and line structure */
function stripXmlComments(text: string): string {
  return text.replace(/<!--[\s\S]*?-->/g, (comment) => "\n".repeat(comment.split("\n").length - 1));
}

/** Checks if a position is inside of the range start..end (also for multi-line ranges) */
function isInCachedRange(start: IPosition, end: IPosition, pos: IPosition): boolean {
  if (pos.lineNumber < start.lineNumber || pos.lineNumber > end.lineNumber) return false;
  if (pos.lineNumber === start.lineNumber && pos.column < start.column) return false;
  if (pos.lineNumber === end.lineNumber && pos.column > end.column) return false;
  return true;
}

/** Resolves a package expression (may contain $(var ...)) to a list of package names */
function resolvePackageExpr(
  monacoCtxRef: React.RefObject<IMonacoContext | null>,
  model: editor.ITextModel,
  lineNumber: number,
  expr: string
): string[] {
  if (!expr) return [];
  if (!expr.includes("$(")) return [expr];
  const ctx = monacoCtxRef.current;
  if (!ctx) return [];

  const currentFile = fileFromUriPath(model.uri.path);
  const editorIds = ctx.modelRegistry()?.getEditorsByModels([model]) ?? [];
  const textUpToLine = stripXmlComments(
    model.getValueInRange({
      startLineNumber: 1,
      startColumn: 1,
      endLineNumber: lineNumber,
      endColumn: model.getLineMaxColumn(lineNumber),
    })
  );
  const result = new Set<string>();
  for (const editorId of editorIds) {
    const argVar = ctx.getResolver(editorId)?.getArgs(currentFile);
    if (!argVar) continue;
    for (const resolved of replaceAllXmlVars(expr, currentFile, argVar, textUpToLine)) {
      const value = `${resolved}`.trim();
      // ignore values which could not be fully resolved
      if (value && !value.includes("$(")) result.add(value);
    }
  }
  return [...result];
}

export function initMonacoRuntime(
  monacoCtxRef: React.RefObject<IMonacoContext | null>,
  rosCtxRef: React.RefObject<IRosContext>
): boolean {
  if (runtimeState.initialized) return true;
  if (!monacoCtxRef.current) return false;
  if (!monacoCtxRef.current.monaco) return false;

  runtimeState.disposables.push(...initLanguages(monacoCtxRef, rosCtxRef));
  runtimeState.disposables.push(...registerLaunchLinkProvider(monacoCtxRef));
  runtimeState.disposables.push(...registerLaunchHoverProvider(monacoCtxRef));
  runtimeState.disposables.push(...registerLaunchDefinitionProvider(monacoCtxRef));

  runtimeState.initialized = true;
  return true;
}

export function disposeMonacoRuntime(): void {
  // Only global disposables, NOT models (they belong to the model layer)
  for (const d of runtimeState.disposables) {
    d.dispose();
  }
  runtimeState.disposables = [];
  runtimeState.initialized = false;
}
