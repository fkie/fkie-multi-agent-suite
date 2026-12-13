import CheckBoxIcon from "@mui/icons-material/CheckBox";
import CheckBoxOutlineBlankIcon from "@mui/icons-material/CheckBoxOutlineBlank";
import DeleteOutlinedIcon from "@mui/icons-material/DeleteOutlined";
import UndoIcon from "@mui/icons-material/Undo";
import {
  Autocomplete,
  Box,
  Button,
  Checkbox,
  FormControlLabel,
  IconButton,
  MenuItem,
  Select,
  Slider,
  Stack,
  Switch,
  TextField,
  Tooltip,
  Typography,
} from "@mui/material";
import React, { useEffect, useState } from "react";
import { JSONValue } from "../../shared";
import { ISettingsParam } from "../context/SettingsContext";
import NumberField from "./NumberField";

export interface SettingsEntry {
  name: string;
  param: ISettingsParam;
}

/** Props every settings widget receives */
export interface SettingsWidgetProps {
  /** Claimed entries that passed the current filter */
  entries: SettingsEntry[];
  get: (key: string) => JSONValue | undefined;
  getDefault: (key: string) => JSONValue | undefined;
  set: (key: string, value: JSONValue) => void;
  /** Updates the UI immediately, persists after a delay (default 300 ms) */
  setDebounced: (key: string, value: JSONValue, delayMs?: number) => void;
  reset: (key: string) => void;
}

export interface SettingsFieldProps {
  param: ISettingsParam;
  value: JSONValue | undefined;
  defaultValue: JSONValue | undefined;
  onChange: (value: JSONValue) => void;
  /** Debounced variant for fast changing inputs (slider). Falls back to onChange. */
  onChangeDebounced?: (value: JSONValue) => void;
  /** Recently used values, offered in addition to the options */
  history?: JSONValue[];
  onRemoveHistory?: (value: JSONValue) => void;
}

export type SettingsFieldKind =
  | "button"
  | "slider"
  | "multiSelect"
  | "freeSolo"
  | "select"
  | "boolean"
  | "number"
  | "string";

const icon = <CheckBoxOutlineBlankIcon fontSize="small" />;
const checkedIcon = <CheckBoxIcon fontSize="small" />;

export const sameValue = (a: JSONValue | undefined, b: JSONValue | undefined): boolean =>
  JSON.stringify(a) === JSON.stringify(b);

/** Resolves which field component is responsible for a param (null = not editable here) */
export function getFieldKind(param: ISettingsParam): SettingsFieldKind | null {
  if (param.type === "button") return "button";
  if (param.type === "slider") return "slider";
  if (Array.isArray(param.options)) {
    if (param.type.endsWith("[]")) return "multiSelect";
    return param.freeSolo ? "freeSolo" : "select";
  }
  if (param.type === "boolean") return "boolean";
  if (param.type === "number") return "number";
  if (param.type === "string") return "string";
  return null;
}

/* ======================== Shared building blocks =========================== */

/** History first, duplicates removed */
function withHistory(options: JSONValue[], history: JSONValue[] = []): JSONValue[] {
  const seen = new Set<string>();
  const result: JSONValue[] = [];
  for (const option of [...history, ...options]) {
    const id = JSON.stringify(option);
    if (seen.has(id)) continue;
    seen.add(id);
    result.push(option);
  }
  return result;
}

function RestoreButton({
  value,
  defaultValue,
  onChange,
}: Pick<SettingsFieldProps, "value" | "defaultValue" | "onChange">): React.JSX.Element | null {
  if (sameValue(value, defaultValue)) return null;
  return (
    <Tooltip title="Restore default value" placement="bottom" disableInteractive>
      <IconButton size="small" onClick={() => onChange(defaultValue as JSONValue)}>
        <UndoIcon fontSize="inherit" />
      </IconButton>
    </Tooltip>
  );
}

function FieldShell({
  param,
  inlineLabel = false,
  children,
}: {
  param: ISettingsParam;
  /** The label is rendered by the child itself (e.g. switch) */
  inlineLabel?: boolean;
  children: React.ReactNode;
}): React.JSX.Element {
  const description = param.description ? (
    <Typography sx={{ typography: "body2" }}>{param.description}</Typography>
  ) : null;
  return (
    <Stack spacing={0} sx={{ "&:hover": { backgroundColor: (theme) => theme.palette.action.hover } }}>
      {!inlineLabel && <Typography sx={{ fontWeight: "bold" }}>{param.label}</Typography>}
      {!inlineLabel && description}
      {children}
      {inlineLabel && description}
    </Stack>
  );
}

/* ======================== Field components =========================== */

function BooleanField({ param, value, onChange }: SettingsFieldProps): React.JSX.Element {
  return (
    <FieldShell param={param} inlineLabel>
      <FormControlLabel
        sx={{ margin: 0 }}
        label={param.label}
        control={<Switch checked={Boolean(value)} onChange={(event) => onChange(event.target.checked)} />}
      />
    </FieldShell>
  );
}

function NumberSetting(props: SettingsFieldProps): React.JSX.Element {
  const { param, value, onChange } = props;
  return (
    <FieldShell param={param}>
      <Stack direction="row" sx={{ alignItems: "center" }}>
        <NumberField
          value={value as number}
          min={param.min}
          max={param.max}
          step={param.step}
          onChange={(v) => onChange(v)}
        />
        <RestoreButton {...props} />
      </Stack>
    </FieldShell>
  );
}

function StringField(props: SettingsFieldProps): React.JSX.Element {
  const { param, value, onChange } = props;
  // Local draft: invalid input is shown (marked as error) but not persisted
  const [draft, setDraft] = useState(String(value ?? ""));
  useEffect(() => {
    setDraft(String(value ?? ""));
  }, [value]);

  const invalid = param.isValid ? !param.isValid(draft) : false;

  return (
    <FieldShell param={param}>
      <Stack direction="row" sx={{ alignItems: "center" }}>
        <TextField
          size="small"
          variant="outlined"
          fullWidth
          error={invalid}
          value={draft}
          onChange={(event) => {
            const text = event.target.value;
            setDraft(text);
            if (!param.isValid || param.isValid(text)) {
              onChange(param.validate ? param.validate(text) : text);
            }
          }}
        />
        <RestoreButton {...props} />
      </Stack>
    </FieldShell>
  );
}

function SelectField(props: SettingsFieldProps): React.JSX.Element {
  const { param, value, onChange } = props;
  return (
    <FieldShell param={param}>
      <Stack direction="row" sx={{ alignItems: "center" }}>
        <Select
          size="small"
          displayEmpty
          value={String(value ?? "")}
          onChange={(event) => onChange(event.target.value)}
          sx={{ minWidth: "15em" }}
        >
          {(param.options as JSONValue[]).map((option) => (
            <MenuItem key={String(option)} value={String(option)}>
              {String(option)}
            </MenuItem>
          ))}
        </Select>
        <RestoreButton {...props} />
      </Stack>
    </FieldShell>
  );
}

function FreeSoloField(props: SettingsFieldProps): React.JSX.Element {
  const { param, value, defaultValue, history, onChange, onRemoveHistory } = props;
  const baseOptions = param.options as JSONValue[];
  // Local draft: typed text is shown immediately, invalid input is marked but not persisted
  const [draft, setDraft] = useState(String(value ?? ""));
  useEffect(() => {
    setDraft(String(value ?? ""));
  }, [value]);

  const invalid = param.isValid ? !param.isValid(draft) : false;

  const commit = (text: string): void => {
    if (text === "") return; // empty falls back to the default on blur
    if (param.isValid && !param.isValid(text)) return;
    onChange(param.validate ? param.validate(text) : text);
  };

  return (
    <FieldShell param={param}>
      <Stack direction="row" sx={{ alignItems: "center" }}>
        <Autocomplete
          freeSolo
          fullWidth
          size="small"
          options={withHistory(baseOptions, history)}
          value={(value ?? "") as string}
          inputValue={draft}
          getOptionLabel={(option) => String(option)}
          renderInput={(inputParams) => (
            <TextField
              {...inputParams}
              variant="outlined"
              size="small"
              error={invalid}
              placeholder={param.placeholder ?? param.label}
            />
          )}
          renderOption={({ key, ...liProps }, option) => (
            <li key={key} {...liProps}>
              <Box component="span" sx={{ flexGrow: 1 }}>
                {String(option)}
              </Box>
              {onRemoveHistory && !baseOptions.some((o) => sameValue(o, option as JSONValue)) && (
                <Tooltip title="Remove from history" placement="bottom" disableInteractive>
                  <IconButton
                    size="small"
                    onClick={(event) => {
                      // do not select the option while deleting it
                      event.stopPropagation();
                      onRemoveHistory(option as JSONValue);
                    }}
                  >
                    <DeleteOutlinedIcon fontSize="inherit" />
                  </IconButton>
                </Tooltip>
              )}
            </li>
          )}
          // Only real typing is committed; "reset" (value changed from outside) and "clear" just update the draft
          onInputChange={(_event, text, reason) => {
            setDraft(text);
            if (reason === "input") commit(text);
          }}
          // Selected option, Enter, or the clear button (null -> default)
          onChange={(_event, newValue) => {
            if (newValue === null || newValue === "") {
              onChange(defaultValue ?? "");
              return;
            }
            commit(String(newValue));
          }}
          onBlur={() => {
            if (draft === "") {
              setDraft(String(defaultValue ?? ""));
              onChange(defaultValue ?? "");
            } else if (invalid) {
              setDraft(String(value ?? ""));
            }
          }}
        />
        <RestoreButton {...props} />
      </Stack>
    </FieldShell>
  );
}

function MultiSelectField(props: SettingsFieldProps): React.JSX.Element {
  const { param, value, history, onChange } = props;
  const current = (Array.isArray(value) ? value : []) as JSONValue[];
  return (
    <FieldShell param={param}>
      <Stack direction="row" sx={{ alignItems: "center" }}>
        <Autocomplete
          multiple
          fullWidth
          disableCloseOnSelect
          handleHomeEndKeys={false}
          size="small"
          sx={{ margin: 0 }}
          freeSolo={param.freeSolo}
          clearOnBlur={param.freeSolo}
          options={withHistory(param.options as JSONValue[], history)}
          value={current}
          getOptionLabel={(option) => String(option)}
          renderInput={(inputParams) => (
            <TextField
              {...inputParams}
              variant="outlined"
              size="small"
              placeholder={param.placeholder ?? "..."}
              onBlur={(event) => {
                // typed text that was not confirmed with Enter is added on blur
                const text = event.target.value;
                if (param.freeSolo && text && !current.includes(text)) onChange([...current, text]);
              }}
            />
          )}
          onChange={(_event, newValue) => onChange(newValue as JSONValue[])}
          renderOption={({ key, ...liProps }, option, { selected }) => (
            <li key={key} {...liProps} style={{ height: "1.5em" }}>
              <Checkbox icon={icon} checkedIcon={checkedIcon} checked={selected} size="small" />
              {String(option)}
            </li>
          )}
        />
        <RestoreButton {...props} />
      </Stack>
    </FieldShell>
  );
}

function ButtonField({ param, onChange }: SettingsFieldProps): React.JSX.Element {
  return (
    <Stack
      direction="row"
      spacing="1em"
      sx={{ alignItems: "center", "&:hover": { backgroundColor: (theme) => theme.palette.action.hover } }}
    >
      <Typography sx={{ typography: "body2" }}>{param.description}</Typography>
      <Button variant="outlined" size="small" onClick={() => onChange(true)}>
        {param.label}
      </Button>
    </Stack>
  );
}

function SliderField(props: SettingsFieldProps): React.JSX.Element {
  const { param, value, onChange, onChangeDebounced } = props;
  const num = Number(value ?? param.default);
  const current = Number.isFinite(num) ? num : 0;
  return (
    <FieldShell param={param}>
      <Stack direction="row" spacing={2} sx={{ alignItems: "center", paddingX: "0.5em" }}>
        <Slider
          size="small"
          min={param.min}
          max={param.max}
          step={param.step}
          value={current}
          valueLabelDisplay="auto"
          onChange={(_event, v) => (onChangeDebounced ?? onChange)(v as number)}
          sx={{ maxWidth: "15em" }}
        />
        <Typography sx={{ typography: "body2", minWidth: "2.5em" }}>{current}</Typography>
        <RestoreButton {...props} />
      </Stack>
    </FieldShell>
  );
}

/* ======================== Registry =========================== */

const FIELD_COMPONENTS: Record<SettingsFieldKind, React.ComponentType<SettingsFieldProps>> = {
  button: ButtonField,
  multiSelect: MultiSelectField,
  freeSolo: FreeSoloField,
  select: SelectField,
  boolean: BooleanField,
  number: NumberSetting,
  string: StringField,
  slider: SliderField,
};

/** Generic field: picks the component by param metadata, no per-param widget needed */
export function SettingsField(props: SettingsFieldProps): React.JSX.Element | null {
  const kind = getFieldKind(props.param);
  if (!kind) return null;
  const Component = FIELD_COMPONENTS[kind];
  return <Component {...props} />;
}
