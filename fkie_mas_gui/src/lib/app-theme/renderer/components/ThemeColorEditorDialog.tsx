import {
  Box,
  Button,
  Dialog,
  DialogActions,
  DialogContent,
  DialogTitle,
  Stack,
  TextField,
  Typography,
} from "@mui/material";
import React, { useState } from "react";
import { type ThemeLogger } from "../config";
import { useAppThemeContext } from "../context/AppThemeContext";
import {
  AppTheme,
  AppThemeColors,
  AppThemeHues,
  buildNeutralScale,
  slugify,
  ThemeValidationError,
  validateAppTheme,
} from "../themes/cosmicTheme";

const HEX_RE = /^#[0-9a-f]{6}(?:[0-9a-f]{2})?$/i;
const MAX_NAME_LENGTH = 100;

type BaseColorKey = Exclude<keyof AppThemeColors, "neutral" | "hues">;

const BASE_KEYS: readonly BaseColorKey[] = [
  "background",
  "surface",
  "surfaceAlt",
  "text",
  "accent",
  "success",
  "warning",
  "error",
  "windowHint",
  "neutralTint",
];
const HUE_KEYS: readonly (keyof AppThemeHues)[] = ["red", "green", "yellow", "blue", "orange", "purple", "pink"];

/** Deep copy of the color set (no shared references with the stored theme). */
function cloneColors(colors: AppThemeColors): AppThemeColors {
  return { ...colors, neutral: [...colors.neutral], hues: { ...colors.hues } };
}

interface ColorRowProps {
  label: string;
  value: string;
  onChange: (value: string) => void;
}

function ColorRow({ label, value, onChange }: ColorRowProps): React.JSX.Element {
  const valid = HEX_RE.test(value);
  return (
    <Stack direction="row" spacing={1} sx={{ alignItems: "center" }}>
      <input
        type="color"
        aria-label={`${label} color picker`}
        // <input type="color"> supports #rrggbb only
        value={valid ? value.slice(0, 7).toLowerCase() : "#000000"}
        // Keep an existing alpha channel (#rrggbbaa) when picking a new color
        onChange={(event) => onChange(event.target.value + (valid ? value.slice(7) : ""))}
        style={{ width: 32, height: 32, padding: 0, border: "none", background: "none", cursor: "pointer" }}
      />
      <Typography variant="body2" sx={{ width: "8em", flexShrink: 0 }}>
        {label}
      </Typography>
      <TextField
        size="small"
        value={value}
        error={!valid}
        helperText={valid ? undefined : "#rrggbb or #rrggbbaa"}
        onChange={(event) => onChange(event.target.value.trim())}
        sx={{ width: "11em" }}
        slotProps={{ htmlInput: { "aria-label": `${label} hex value` } }}
      />
    </Stack>
  );
}

function Section({ title, children }: { title: string; children: React.ReactNode }): React.JSX.Element {
  return (
    <Stack spacing={1}>
      <Typography sx={{ fontWeight: "bold" }}>{title}</Typography>
      <Box sx={{ display: "grid", gridTemplateColumns: "repeat(auto-fill, minmax(21em, 1fr))", gap: 1 }}>
        {children}
      </Box>
    </Stack>
  );
}

export interface ThemeColorEditorDialogProps {
  /** Theme to edit. Mount the dialog with key={theme.id} so the draft is re-initialized. */
  theme: AppTheme;
  logger: ThemeLogger;
  onClose: () => void;
}

export function ThemeColorEditorDialog({ theme, logger, onClose }: ThemeColorEditorDialogProps): React.JSX.Element {
  const { themes, addTheme, setActiveThemeId, builtinThemeIds } = useAppThemeContext();
  const initialName = theme.builtin ? `${theme.name} (custom)` : theme.name;
  const [name, setName] = useState(initialName);
  const [colors, setColors] = useState<AppThemeColors>(() => cloneColors(theme.colors));
  const [error, setError] = useState<string | undefined>();

  const trimmedName = name.trim();
  const nameInvalid = trimmedName.length === 0 || trimmedName.length > MAX_NAME_LENGTH;
  const hasInvalidColor = [
    ...BASE_KEYS.map((k) => colors[k]),
    ...HUE_KEYS.map((k) => colors.hues[k]),
    ...colors.neutral,
  ].some((value) => !HEX_RE.test(value));
  const dirty = trimmedName !== theme.name || JSON.stringify(colors) !== JSON.stringify(theme.colors);
  const canRegenerateNeutral = HEX_RE.test(colors.background) && HEX_RE.test(colors.text);

  const setBase = (key: BaseColorKey, value: string): void => setColors((prev) => ({ ...prev, [key]: value }));
  const setHue = (key: keyof AppThemeHues, value: string): void =>
    setColors((prev) => ({ ...prev, hues: { ...prev.hues, [key]: value } }));
  const setNeutral = (index: number, value: string): void =>
    setColors((prev) => ({ ...prev, neutral: prev.neutral.map((c, i) => (i === index ? value : c)) }));

  const handleRegenerateNeutral = (): void => {
    if (!canRegenerateNeutral) return;
    setColors((prev) => ({ ...prev, neutral: buildNeutralScale(prev.background, prev.text) }));
  };

  const handleReset = (): void => {
    setName(initialName);
    setColors(cloneColors(theme.colors));
    setError(undefined);
  };

  const handleSave = (): void => {
    setError(undefined);
    try {
      // Same name of a user theme -> overwrite. Otherwise a new theme (copy) is created.
      const overwrite = !theme.builtin && trimmedName === theme.name;
      const id = overwrite ? theme.id : slugify(trimmedName);
      if (!overwrite) {
        if (builtinThemeIds.has(id)) {
          throw new ThemeValidationError(`name: '${trimmedName}' is reserved by a built-in theme`);
        }
        if (themes.some((t) => t.id === id)) {
          throw new ThemeValidationError(`name: a theme named '${trimmedName}' already exists`);
        }
      }

      // Same validation as for imported files, so no invalid theme can be stored
      const validated = validateAppTheme({ ...theme, id, name: trimmedName, builtin: false, colors }, builtinThemeIds);
      const result = addTheme(validated);
      setActiveThemeId(validated.id);
      logger.info(`Theme "${validated.name}" saved (${result}).`, "", `Theme "${validated.name}" saved.`);
      onClose();
    } catch (err) {
      const message = err instanceof ThemeValidationError ? err.message : `Unexpected error: ${String(err)}`;
      console.error("[ThemeColorEditorDialog] Save failed:", err);
      setError(message);
    }
  };

  return (
    <Dialog open onClose={onClose} maxWidth="md" fullWidth scroll="paper">
      <DialogTitle>Edit theme colors</DialogTitle>
      <DialogContent dividers>
        <Stack spacing={3}>
          <Stack spacing={0.5}>
            <TextField
              size="small"
              label="Theme name"
              value={name}
              error={nameInvalid}
              helperText={
                nameInvalid
                  ? `1 to ${MAX_NAME_LENGTH} characters required`
                  : theme.builtin || trimmedName !== theme.name
                    ? "A new theme is created, the original stays unchanged."
                    : "The existing theme is overwritten."
              }
              onChange={(event) => setName(event.target.value)}
            />
          </Stack>

          <Section title="Base colors">
            {BASE_KEYS.map((key) => (
              <ColorRow key={key} label={key} value={colors[key]} onChange={(v) => setBase(key, v)} />
            ))}
          </Section>

          <Section title="Hues">
            {HUE_KEYS.map((key) => (
              <ColorRow key={key} label={key} value={colors.hues[key]} onChange={(v) => setHue(key, v)} />
            ))}
          </Section>

          <Stack spacing={1}>
            <Section title="Neutral scale (0 = background ... 10 = text)">
              {colors.neutral.map((value, i) => (
                // biome-ignore lint/suspicious/noArrayIndexKey: fixed-size scale, the index is the identity
                <ColorRow key={i} label={`neutral_${i}`} value={value} onChange={(v) => setNeutral(i, v)} />
              ))}
            </Section>
            <Box>
              <Button
                size="small"
                variant="outlined"
                disabled={!canRegenerateNeutral}
                onClick={handleRegenerateNeutral}
              >
                Generate neutral from background and text
              </Button>
            </Box>
          </Stack>

          {error && (
            <Typography color="error" role="alert" variant="body2">
              {error}
            </Typography>
          )}
        </Stack>
      </DialogContent>
      <DialogActions>
        <Button onClick={handleReset} disabled={!dirty && !error}>
          Reset
        </Button>
        <Button onClick={onClose}>Cancel</Button>
        <Button variant="contained" onClick={handleSave} disabled={!dirty || nameInvalid || hasInvalidColor}>
          Save
        </Button>
      </DialogActions>
    </Dialog>
  );
}
