/**
 * Minimal RON (Rusty Object Notation) parser.
 *
 * Supported: structs, tuples, lists, maps, Option (Some/None), enum variants,
 * numbers (dec/hex/bin/oct, underscores, exponent), strings, raw strings,
 * chars, booleans, line/nested block comments and `#![...]` attributes.
 *
 * Mapping:
 * - `Some(x)` -> x, `None` and `()` -> null
 * - `(a: 1, b: 2)` -> { a: 1, b: 2 }
 * - `(1, 2)` and `[1, 2]` -> [1, 2]
 * - `Name(x)` / `Name` -> { $variant: "Name", $value: x | null }
 *   (a tuple with exactly one element is unwrapped)
 *
 * Not supported: `implicit_some` and other RON extensions.
 */

export type RonStruct = { [key: string]: RonValue };
// A variant is a struct with the reserved fields $variant/$value.
// Identifiers cannot contain "$", so there is no clash with real struct fields.
export type RonVariant = RonStruct & { $variant: string; $value: RonValue };
export type RonValue = null | boolean | number | string | RonValue[] | RonStruct;

export class RonParseError extends Error {
  readonly line: number;
  readonly column: number;

  constructor(message: string, line: number, column: number) {
    super(`${message} (line ${line}, column ${column})`);
    this.name = "RonParseError";
    this.line = line;
    this.column = column;
  }
}

export function isRonVariant(value: RonValue | undefined): value is RonVariant {
  return typeof value === "object" && value !== null && !Array.isArray(value) && typeof value.$variant === "string";
}

export function isRonStruct(value: RonValue | undefined): value is RonStruct {
  return typeof value === "object" && value !== null && !Array.isArray(value) && !isRonVariant(value);
}

const MAX_DEPTH = 64;
const IDENT_START = /[A-Za-z_]/;
const IDENT_PART = /[A-Za-z0-9_]/;
const NUMBER_RE =
  /([+-]?)(0x[0-9a-f_]+|0b[01_]+|0o[0-7_]+|\d[\d_]*(?:\.[\d_]*)?(?:e[+-]?\d+)?|\.\d[\d_]*(?:e[+-]?\d+)?)/iy;
const RAW_START_RE = /r(#*)"/y;

class RonParser {
  private pos = 0;
  private depth = 0;
  private readonly src: string;

  constructor(src: string) {
    this.src = src;
  }

  parseDocument(): RonValue {
    this.skipTrivia();
    // Skip attributes such as #![enable(unwrap_newtypes)]
    while (this.src.startsWith("#!", this.pos) || this.src.startsWith("#[", this.pos)) {
      this.skipAttribute();
      this.skipTrivia();
    }
    const value = this.parseValue();
    this.skipTrivia();
    if (this.pos < this.src.length) this.fail("Unexpected trailing content");
    return value;
  }

  /* ================ Low level helpers ================ */

  private fail(message: string): never {
    const before = this.src.slice(0, this.pos);
    const line = before.split("\n").length;
    const column = this.pos - before.lastIndexOf("\n");
    throw new RonParseError(message, line, column);
  }

  private peek(): string | undefined {
    return this.src[this.pos];
  }

  private expect(ch: string): void {
    if (this.peek() !== ch) this.fail(`Expected '${ch}'`);
    this.pos++;
  }

  private skipTrivia(): void {
    for (;;) {
      const ch = this.peek();
      if (ch === undefined) return;
      if (/\s/.test(ch)) {
        this.pos++;
      } else if (ch === "/" && this.src[this.pos + 1] === "/") {
        const end = this.src.indexOf("\n", this.pos);
        this.pos = end === -1 ? this.src.length : end + 1;
      } else if (ch === "/" && this.src[this.pos + 1] === "*") {
        this.skipBlockComment();
      } else {
        return;
      }
    }
  }

  private skipBlockComment(): void {
    let level = 0;
    while (this.pos < this.src.length) {
      if (this.src.startsWith("/*", this.pos)) {
        level++;
        this.pos += 2;
      } else if (this.src.startsWith("*/", this.pos)) {
        level--;
        this.pos += 2;
        if (level === 0) return;
      } else {
        this.pos++;
      }
    }
    this.fail("Unterminated block comment");
  }

  private skipAttribute(): void {
    const open = this.src.indexOf("[", this.pos);
    if (open === -1) this.fail("Malformed attribute");
    let level = 0;
    for (let i = open; i < this.src.length; i++) {
      const ch = this.src[i];
      if (ch === "[") level++;
      else if (ch === "]" && --level === 0) {
        this.pos = i + 1;
        return;
      }
    }
    this.fail("Unterminated attribute");
  }

  private tryReadIdent(): string | null {
    const first = this.peek();
    if (first === undefined || !IDENT_START.test(first)) return null;
    let end = this.pos + 1;
    while (end < this.src.length && IDENT_PART.test(this.src[end])) end++;
    const ident = this.src.slice(this.pos, end);
    this.pos = end;
    return ident;
  }

  private consumeSeparator(close: string): void {
    this.skipTrivia();
    const ch = this.peek();
    if (ch === ",") this.pos++;
    else if (ch !== close) this.fail(`Expected ',' or '${close}'`);
  }

  // private setField(target: RonStruct, key: string, value: RonValue): void {
  //   if (key === "__proto__") this.fail("Forbidden key '__proto__'");
  //   if (key.startsWith("$")) this.fail("Keys starting with '$' are reserved");
  //   if (Object.prototype.hasOwnProperty.call(target, key)) this.fail(`Duplicate key '${key}'`);
  //   target[key] = value;
  // }

  private setField(target: RonStruct, key: string, value: RonValue): void {
    // '__proto__' would change the prototype instead of creating a key
    if (key === "__proto__") this.fail("Forbidden key '__proto__'");
    if (key.startsWith("$")) this.fail("Keys starting with '$' are reserved");
    // Object.hasOwn only checks own properties, inherited ones are ignored
    if (Object.hasOwn(target, key)) this.fail(`Duplicate key '${key}'`);
    target[key] = value;
  }
  /* ================ Values ================ */

  private parseValue(): RonValue {
    if (++this.depth > MAX_DEPTH) this.fail("Maximum nesting depth exceeded");
    try {
      return this.parseValueInner();
    } finally {
      this.depth--;
    }
  }

  private parseValueInner(): RonValue {
    this.skipTrivia();
    const ch = this.peek();
    if (ch === undefined) return this.fail("Unexpected end of input");
    if (ch === "(") return this.parseParen();
    if (ch === "[") return this.parseList();
    if (ch === "{") return this.parseMap();
    if (ch === '"' || ch === "'") return this.readQuoted(ch);
    if (ch === "r" && this.isRawStringStart()) return this.readRawString();
    if (ch === "-" || ch === "+" || ch === "." || (ch >= "0" && ch <= "9")) return this.parseNumber();
    if (IDENT_START.test(ch)) return this.parseIdentifier();
    return this.fail(`Unexpected character '${ch}'`);
  }

  private parseParen(): RonValue {
    this.expect("(");
    this.skipTrivia();
    if (this.peek() === ")") {
      this.pos++;
      return null;
    }
    return this.looksLikeStruct() ? this.parseStructBody() : this.parseTupleBody();
  }

  private looksLikeStruct(): boolean {
    const save = this.pos;
    let result = false;
    if (this.tryReadIdent() !== null) {
      this.skipTrivia();
      result = this.peek() === ":";
    }
    this.pos = save;
    return result;
  }

  private parseStructBody(): RonStruct {
    const obj: RonStruct = {};
    for (;;) {
      this.skipTrivia();
      if (this.peek() === ")") {
        this.pos++;
        return obj;
      }
      const key = this.tryReadIdent();
      if (key === null) return this.fail("Expected field name");
      this.skipTrivia();
      this.expect(":");
      this.setField(obj, key, this.parseValue());
      this.consumeSeparator(")");
    }
  }

  private parseTupleBody(): RonValue[] {
    const items: RonValue[] = [];
    for (;;) {
      this.skipTrivia();
      if (this.peek() === ")") {
        this.pos++;
        return items;
      }
      items.push(this.parseValue());
      this.consumeSeparator(")");
    }
  }

  private parseList(): RonValue[] {
    this.expect("[");
    const items: RonValue[] = [];
    for (;;) {
      this.skipTrivia();
      if (this.peek() === "]") {
        this.pos++;
        return items;
      }
      items.push(this.parseValue());
      this.consumeSeparator("]");
    }
  }

  private parseMap(): RonStruct {
    this.expect("{");
    const obj: RonStruct = {};
    for (;;) {
      this.skipTrivia();
      if (this.peek() === "}") {
        this.pos++;
        return obj;
      }
      const key = this.parseValue();
      if (typeof key !== "string" && typeof key !== "number") return this.fail("Map keys must be strings or numbers");
      this.skipTrivia();
      this.expect(":");
      this.setField(obj, String(key), this.parseValue());
      this.consumeSeparator("}");
    }
  }

  private parseIdentifier(): RonValue {
    const name = this.tryReadIdent();
    if (name === null) return this.fail("Expected identifier");
    if (name === "true") return true;
    if (name === "false") return false;
    if (name === "None") return null;

    const save = this.pos;
    this.skipTrivia();
    if (this.peek() === "(") {
      const body = this.parseParen();
      const payload = Array.isArray(body) && body.length === 1 ? body[0] : body;
      return name === "Some" ? payload : { $variant: name, $value: payload };
    }
    this.pos = save;
    return { $variant: name, $value: null };
  }

  private parseNumber(): number {
    NUMBER_RE.lastIndex = this.pos;
    const match = NUMBER_RE.exec(this.src);
    if (!match) return this.fail("Invalid number");
    const value = Number(match[2].replace(/_/g, ""));
    if (Number.isNaN(value)) return this.fail("Invalid number");
    this.pos += match[0].length;
    return match[1] === "-" ? -value : value;
  }

  private readQuoted(quote: string): string {
    this.pos++; // opening quote
    let out = "";
    for (;;) {
      const ch = this.peek();
      if (ch === undefined) return this.fail("Unterminated string");
      this.pos++;
      if (ch === quote) return out;
      out += ch === "\\" ? this.readEscape() : ch;
    }
  }

  private readEscape(): string {
    const esc = this.peek();
    if (esc === undefined) return this.fail("Unterminated escape sequence");
    this.pos++;
    switch (esc) {
      case "n":
        return "\n";
      case "r":
        return "\r";
      case "t":
        return "\t";
      case "0":
        return "\0";
      case "\\":
      case '"':
      case "'":
        return esc;
      case "x": {
        const hex = this.src.slice(this.pos, this.pos + 2);
        if (!/^[0-9a-fA-F]{2}$/.test(hex)) return this.fail("Invalid \\x escape");
        this.pos += 2;
        return String.fromCharCode(Number.parseInt(hex, 16));
      }
      case "u": {
        this.expect("{");
        const close = this.src.indexOf("}", this.pos);
        const hex = close === -1 ? "" : this.src.slice(this.pos, close);
        if (!/^[0-9a-fA-F]{1,6}$/.test(hex)) return this.fail("Invalid \\u escape");
        const codePoint = Number.parseInt(hex, 16);
        if (codePoint > 0x10ffff) return this.fail("Invalid \\u escape");
        this.pos = close + 1;
        return String.fromCodePoint(codePoint);
      }
      case "\n":
      case "\r":
        // Line continuation: skip following whitespace
        while (/\s/.test(this.peek() ?? "")) this.pos++;
        return "";
      default:
        return this.fail(`Unknown escape sequence '\\${esc}'`);
    }
  }

  private isRawStringStart(): boolean {
    RAW_START_RE.lastIndex = this.pos;
    return RAW_START_RE.test(this.src);
  }

  private readRawString(): string {
    RAW_START_RE.lastIndex = this.pos;
    const match = RAW_START_RE.exec(this.src);
    if (!match) return this.fail("Invalid raw string");
    const terminator = `"${match[1]}`;
    const start = this.pos + match[0].length;
    const end = this.src.indexOf(terminator, start);
    if (end === -1) return this.fail("Unterminated raw string");
    this.pos = end + terminator.length;
    return this.src.slice(start, end);
  }
}

/**
 * Parse a RON document.
 * @throws RonParseError with line/column on invalid input.
 */
export function parseRon(text: string): RonValue {
  const src = text.charCodeAt(0) === 0xfeff ? text.slice(1) : text; // strip BOM
  return new RonParser(src).parseDocument();
}
