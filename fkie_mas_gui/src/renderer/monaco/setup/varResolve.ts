import { getFileName } from "@/renderer/models";
import { TLaunchArg } from "@/types";
import { ResolverIncludeArgs, replaceAllXmlVars } from "./resolveUtils";

export type TVarValue = { value: string; source: string };
export type TVarResolution = {
  /** Value(s) which are valid at the hovered position */
  values: TVarValue[];
  /** Earlier <let> definitions, which are overridden by a later one */
  overridden: TVarValue[];
};

type TVarTag = { raw: string; index: number; line: number };

// tag body may contain '>' inside of quoted attribute values
const VAR_TAG_REGEX = /<(let|arg)(?=[\s/>])((?:"[^"]*"|'[^']*'|[^>"'])*)>/g;
const ATTRIBUTE_REGEX = /([\w:.-]+)\s*=\s*(?:"([^"]*)"|'([^']*)')/g;

/** Blanks XML comments, but keeps offsets and line breaks */
function blankXmlComments(text: string): string {
  return text.replace(/<!--[\s\S]*?-->/g, (comment) => comment.replace(/[^\n]/g, " "));
}

function parseAttributes(body: string): Map<string, string> {
  const attrs = new Map<string, string>();
  for (const m of body.matchAll(ATTRIBUTE_REGEX)) {
    attrs.set(m[1], m[2] ?? m[3] ?? "");
  }
  return attrs;
}

/** Value of an argument, falls back to its default value */
function argValue(arg: TLaunchArg): string | undefined {
  const value = arg.value as unknown;
  if (value !== undefined && value !== null && `${value}` !== "") return `${value}`;
  const defaultValue = arg.default_value as unknown;
  if (defaultValue !== undefined && defaultValue !== null && `${defaultValue}` !== "") return `${defaultValue}`;
  return undefined;
}

function findArg(list: TLaunchArg[], name: string): string | undefined {
  for (const arg of list) {
    if (arg.name !== name) continue;
    const value = argValue(arg);
    if (value !== undefined) return value;
  }
  return undefined;
}

function addUnique(list: TVarValue[], item: TVarValue): void {
  if (!list.some((i) => i.value === item.value && i.source === item.source)) list.push(item);
}

/**
 * Determines the current value of the launch variable `name` at `offset`.
 * @param text   Full text of the file
 * @param offset Offset of the hovered $(var ...) expression
 */
export function resolveVar(params: {
  name: string;
  text: string;
  offset: number;
  currentFile: string;
  includeArgsList: ResolverIncludeArgs[];
}): TVarResolution {
  const { name, text, offset, currentFile, includeArgsList } = params;
  const blanked = blankXmlComments(text);

  const lets: TVarTag[] = [];
  const defaults: TVarTag[] = [];
  for (const m of blanked.matchAll(VAR_TAG_REGEX)) {
    const index = m.index ?? 0;
    if (index >= offset) break;
    // skip the tag which contains the hovered expression itself (self reference)
    if (index + m[0].length > offset) continue;
    const attrs = parseAttributes(m[2]);
    if (attrs.get("name") !== name) continue;
    const isLet = m[1] === "let";
    const raw = attrs.get(isLet ? "value" : "default");
    if (raw === undefined) continue;
    const line = blanked.slice(0, index).split("\n").length;
    (isLet ? lets : defaults).push({ raw, index, line });
  }

  // resolves nested $(var ...) of a raw value, using only the text in front of its tag
  const resolveRaw = (tag: TVarTag, label: string, target: TVarValue[]): void => {
    const before = blanked.slice(0, tag.index);
    const variants: (ResolverIncludeArgs | undefined)[] = includeArgsList.length > 0 ? includeArgsList : [undefined];
    for (const args of variants) {
      for (const value of replaceAllXmlVars(tag.raw, currentFile, args, before)) {
        addUnique(target, { value, source: `${label}, line ${tag.line}` });
      }
    }
  };

  const values: TVarValue[] = [];
  const overridden: TVarValue[] = [];

  // 1. the last <let> wins
  if (lets.length > 0) {
    resolveRaw(lets[lets.length - 1], "<let>", values);
    for (const tag of lets.slice(0, -1).reverse()) resolveRaw(tag, "<let>", overridden);
    return { values, overridden };
  }

  // 2. arguments passed to this file
  for (const args of includeArgsList) {
    const passed = findArg(args.args, name);
    if (passed !== undefined) {
      addUnique(values, { value: passed, source: `argument from ${getFileName(args.from)}` });
    }
  }
  if (values.length > 0) return { values, overridden };

  // 3. <arg name="..." default="..."/> of this file
  if (defaults.length > 0) {
    resolveRaw(defaults[defaults.length - 1], "<arg> default", values);
    return { values, overridden };
  }

  // 4. defaults of the included file, 5. top level arguments
  for (const args of includeArgsList) {
    const fromDefaults = findArg(args.defaults, name);
    if (fromDefaults !== undefined) {
      addUnique(values, { value: fromDefaults, source: "default" });
      continue;
    }
    const fromTopLevel = findArg(args.topLevel, name);
    if (fromTopLevel !== undefined) addUnique(values, { value: fromTopLevel, source: "top level argument" });
  }
  return { values, overridden };
}
