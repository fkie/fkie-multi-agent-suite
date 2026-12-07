import { RosNode } from "../models";

export function generateUniqueId(): string {
  return Date.now().toString(36) + Math.random().toString(36).substr(2);
}

export function extractSubstring(data: string, s1: string, s2: string): string {
  if (!data || data.length === 0) return "";

  let indexS1 = 0;
  let indexS2 = data.length;

  if (s1 && s1.length > 0) indexS1 = data.lastIndexOf(s1);
  if (s2 && s2.length > 0) indexS2 = data.lastIndexOf(s2);

  return data.substring(indexS1 + s1.length, indexS2);
}

export function delay(ms: number): Promise<string> {
  return new Promise((resolve) => {
    setTimeout(() => {
      resolve("");
    }, ms);
  });
}

export function splitOrSearchTerm(searchTerm: string): string[] {
  return searchTerm.split(" ").filter((item) => item.length > 0);
}

export function splitAndSearchTerm(searchTerm: string): string[] {
  return searchTerm.split("+").filter((item) => item.length > 0);
}

/** Search for a given search term in given word without split the term.
 * Returns true if one of the words contains the search term.
 */
export function findTerm(searchTerm: string, words: string[]): boolean {
  for (const w of words) {
    if (Array.isArray(w)) {
      for (const sw of w) {
        if (sw.toLowerCase().includes(searchTerm.toLowerCase())) {
          return true;
        }
      }
    } else if (w) {
      if (w.toLowerCase().includes(searchTerm.toLowerCase())) {
        return true;
      }
    }
  }
  return false;
}

/** Splits the search term first by <space> for OR and then by "+" for AND.
 */
export function findIn(searchTerms: string, words: string[]): boolean {
  let invert = false;
  const searchOrTerms = splitOrSearchTerm(searchTerms);
  for (const sO of searchOrTerms) {
    const searchAndTerms = splitAndSearchTerm(sO);
    if (searchAndTerms.length === 1) {
      invert = searchAndTerms[0].startsWith("!");
      const searchFor = invert ? searchAndTerms[0].slice(1) : searchAndTerms[0];
      const found = findTerm(searchFor, words);
      if (invert && found) {
        return false;
      }
      if (!invert && found) {
        return true;
      }
    } else {
      // returns only true if all search terms are found
      let foundAnd = true;
      for (const sA of searchAndTerms) {
        const sInvert = sA.startsWith("!");
        const searchFor = sInvert ? sA.slice(1) : sA;
        const found = findTerm(searchFor, words);
        if (sInvert && found) {
          // if inverted and found whole entry will not be shown
          return false;
        }
        if (!sInvert && !found) {
          foundAnd = false;
        }
      }
      if (foundAnd) {
        return true;
      }
    }
  }
  return invert;
}

export function removeDDSuid(item: string): string {
  if (item) {
    const lastIndex = item.lastIndexOf("-");
    return lastIndex === -1 ? item : item.substring(0, lastIndex);
  }
  return item;
}

/**
 * Return the first and last letter of the base name
 */
export function getRosNameAbb(name: string): string {
  if (!name) return name;
  const base = name.replace(/^.*[\\/]/, "").replace(/@.*/, "");
  if (base.length <= 5) return base;
  if (base) {
    let result = base
      .split("_")
      .map((item) => item[0])
      .join("");
    // check if ends with number
    const lastMatch = base.match(/[^0-9]*([0-9]+)$/);
    let lastChars = base[base.length - 1];
    if (lastMatch && lastMatch[1].length <= 2) {
      lastChars = lastMatch[1];
    }
    result += `..${lastChars}`;
    return result;
  }
  return name;
}

export function xor(a1: boolean, a2: boolean): boolean {
  return (a1 && !a2) || (!a1 && a2);
}

export function nodeNameWithoutNamespace(node: RosNode): string {
  const name = node.namespace && node.namespace !== "/" ? node.name.replace(node.namespace, "") : node.name;
  return name[0] === "/" ? name.slice(1) : name;
}

/**
 * Returns the last segment of a path (supports "/" and "\").
 * If a suffix is given, it is stripped from the name.
 * Otherwise the last extension (".xxx") is stripped.
 */
export function basename(path: string, suffix?: string): string {
  if (typeof path !== "string") {
    console.warn(`basename: invalid input (${String(path)})`);
    return "";
  }

  // Remove trailing separators, then take everything after the last separator
  const trimmed = path.replace(/[\\/]+$/, "");
  const idx = Math.max(trimmed.lastIndexOf("/"), trimmed.lastIndexOf("\\"));
  const name = trimmed.slice(idx + 1);

  // Explicit suffix: strip it only if it is not the whole name
  if (suffix !== undefined) {
    return suffix && name !== suffix && name.endsWith(suffix) ? name.slice(0, -suffix.length) : name;
  }

  // No suffix: strip the last extension; a dot at position 0 (dotfile) is not an extension
  const dot = name.lastIndexOf(".");
  return dot > 0 ? name.slice(0, dot) : name;
}

export function idFromDDSLocations(locations: string[]): string {
  for (const l of locations) {
    if (l) {
      if (!l.includes("SHM")) {
        const items = l.split(":");
        items.pop();
        return items.join(":");
      }
    }
  }
  return `${locations}`;
}

export function tsStr(date: Date): string {
  const hours = String(date.getHours()).padStart(2, "0"); // Stunden (00-23)
  const minutes = String(date.getMinutes()).padStart(2, "0"); // Minuten (00-59)
  const seconds = String(date.getSeconds()).padStart(2, "0"); // Sekunden (00-59)
  const ms = String(date.getMilliseconds()).padStart(3, "0"); // Millisekunden (00-999)
  return `${hours}:${minutes}:${seconds}.${ms}`;
}

export function errorToMessage(error: Error | string | unknown, onUnknown: string = "unknown error"): string {
  // TS-konforme Typisierung des Fehlers
  let message: string;
  if (error instanceof Error) {
    message = error.message;
  } else if (typeof error === "string") {
    message = error;
  } else {
    message = onUnknown;
  }
  return message;
}

export function areArraysEqual<T>(a: T[], b: T[]): boolean {
  if (a.length !== b.length) return false;
  for (let i = 0; i < a.length; i++) {
    if (a[i] !== b[i]) return false;
  }
  return true;
}
