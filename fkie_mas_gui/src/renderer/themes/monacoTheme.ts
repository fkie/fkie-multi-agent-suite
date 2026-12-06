import * as MonacoReact from "@monaco-editor/react";
import { editor } from "monaco-editor";
import { withAlpha } from "./colorUtils";
import { AppTheme } from "./cosmicTheme";

/** Single theme name: it is redefined whenever the active AppTheme changes. */
export const MONACO_THEME_NAME = "vs-ros";

export function buildMonacoTheme(theme: AppTheme): editor.IStandaloneThemeData {
  const c = theme.colors;
  const h = c.hues;
  return {
    base: theme.mode === "dark" ? "vs-dark" : "vs",
    inherit: true,
    colors: {
      "editor.background": c.background,
      "editor.foreground": c.text,
      "editorGutter.background": c.background,
      "editorLineNumber.foreground": c.neutral[6],
      "editorLineNumber.activeForeground": c.text,
      "editor.lineHighlightBackground": withAlpha(c.text, 0.06),
      "editor.selectionBackground": withAlpha(c.accent, 0.35),
      "editorCursor.foreground": c.accent,
      "editorWidget.background": c.surface,
      "editorWidget.border": c.neutral[4],
      "editorSuggestWidget.background": c.surface,
      "editorSuggestWidget.selectedBackground": c.neutral[4],
      "scrollbarSlider.background": withAlpha(c.neutralTint, 0.4),
    },
    rules: [
      { token: "delimiter.start", foreground: h.green, fontStyle: "bold" },
      { token: "delimiter.end", foreground: h.green, fontStyle: "bold" },
      { token: "tag", foreground: h.green, fontStyle: "bold" },
      { token: "tag.unknown", foreground: h.orange, fontStyle: "bold" },
      { token: "attribute.name", foreground: h.yellow },
      { token: "attribute.value", foreground: h.red },
      { token: "subst.key", foreground: h.green, fontStyle: "bold" },
      { token: "subst.arg", foreground: h.orange, fontStyle: "bold" },
      { token: "comment", foreground: c.neutral[7], fontStyle: "italic" },
      { token: "error-token", foreground: c.error, fontStyle: "bold underline" },
    ],
  };
}

export function applyMonacoTheme(monaco: MonacoReact.Monaco, theme: AppTheme): void {
  monaco.editor.defineTheme(MONACO_THEME_NAME, buildMonacoTheme(theme));
  monaco.editor.setTheme(MONACO_THEME_NAME);
}
