import UndoIcon from "@mui/icons-material/Undo";
import {
  Checkbox,
  IconButton,
  MenuItem,
  Select,
  Stack,
  Table,
  TableBody,
  TableCell,
  TableContainer,
  TableHead,
  TableRow,
  Tooltip,
  Typography,
} from "@mui/material";
import React, { useMemo } from "react";
import { JSONValue } from "../../shared";
import NumberField from "./NumberField";
import { SettingsEntry, SettingsWidgetProps, sameValue } from "./SettingsFields";

/** Fixed width keeps the column stable when the selection changes */
const SELECT_WIDTH = "6.5em";

/** "BORDER_RIGHT" -> "Right", "CENTER" -> "Center" */
function formatOption(option: JSONValue): string {
  const text = String(option)
    .replace(/^BORDER_/, "")
    .replace(/_/g, " ")
    .toLowerCase();
  return text.charAt(0).toUpperCase() + text.slice(1);
}

interface CellProps {
  entry: SettingsEntry | undefined;
  value: JSONValue | undefined;
  defaultValue: JSONValue | undefined;
  onChange: (value: JSONValue) => void;
  onReset: () => void;
}

function MatrixCell({ entry, value, defaultValue, onChange, onReset }: CellProps): React.JSX.Element {
  const empty = <Typography sx={{ color: "text.disabled" }}>–</Typography>;
  if (!entry) return empty;
  const { param } = entry;

  let control: React.ReactNode = null;
  if (param.type === "boolean") {
    control = (
      <Checkbox
        size="small"
        sx={{ p: 0.25 }}
        checked={Boolean(value)}
        onChange={(event) => onChange(event.target.checked)}
      />
    );
  } else if (Array.isArray(param.options) && !param.type.endsWith("[]")) {
    control = (
      <Select
        size="small"
        value={String(value ?? "")}
        onChange={(event) => onChange(event.target.value)}
        sx={{
          width: SELECT_WIDTH,
          "& .MuiSelect-select": { py: 0.25, pl: 1 },
        }}
      >
        {param.options.map((option) => (
          <MenuItem key={String(option)} value={String(option)}>
            {formatOption(option)}
          </MenuItem>
        ))}
      </Select>
    );
  } else if (param.type === "number") {
    control = (
      <NumberField
        value={value as number}
        min={param.min}
        max={param.max}
        step={param.step}
        onChange={(v) => onChange(v)}
      />
    );
  }
  if (!control) return empty;

  const changed = !sameValue(value, defaultValue);
  return (
    <Stack direction="row" sx={{ alignItems: "center" }}>
      {/* The tooltip also provides the accessible name of the control */}
      <Tooltip title={param.label ?? entry.name} placement="top" disableInteractive>
        <span>{control}</span>
      </Tooltip>
      {/* Space is reserved to avoid layout shifts */}
      <Tooltip title="Restore default value" placement="bottom" disableInteractive>
        <IconButton
          size="small"
          onClick={onReset}
          sx={{ p: 0.25, ml: 0.25, visibility: changed ? "visible" : "hidden" }}
        >
          <UndoIcon sx={{ fontSize: "1rem" }} />
        </IconButton>
      </Tooltip>
    </Stack>
  );
}

export interface MatrixDef {
  description?: string;
  rowHeader: string;
  /** Order of columns and rows is defined here */
  columns: { id: string; label: string }[];
  rows: {
    id: string;
    label: string;
    /** column id -> setting key (missing column = empty cell) */
    cells: Record<string, string>;
  }[];
}

export default function SettingsMatrix({
  def,
  entries,
  get,
  getDefault,
  set,
  reset,
}: SettingsWidgetProps & { def: MatrixDef }): React.JSX.Element | null {
  const byName = useMemo(() => new Map(entries.map((e) => [e.name, e])), [entries]);
  const cellEntry = (row: MatrixDef["rows"][number], columnId: string): SettingsEntry | undefined => {
    const key = row.cells[columnId];
    return key ? byName.get(key) : undefined;
  };

  // Show only rows/columns that contain at least one (filtered) cell
  const rows = def.rows.filter((r) => def.columns.some((c) => cellEntry(r, c.id)));
  const columns = def.columns.filter((c) => rows.some((r) => cellEntry(r, c.id)));
  if (rows.length === 0) return null;

  return (
    <Stack spacing={0.5} sx={{ alignItems: "flex-start" }}>
      {def.description && <Typography sx={{ typography: "body2" }}>{def.description}</Typography>}
      <TableContainer sx={{ width: "fit-content", maxWidth: "100%" }}>
        <Table size="small" sx={{ width: "auto", "& .MuiTableCell-root": { px: 1, py: 0.25, whiteSpace: "nowrap" } }}>
          <TableHead>
            <TableRow>
              <TableCell sx={{ fontWeight: "bold" }}>{def.rowHeader}</TableCell>
              {columns.map((c) => (
                <TableCell key={c.id} sx={{ fontWeight: "bold" }}>
                  {c.label}
                </TableCell>
              ))}
            </TableRow>
          </TableHead>
          <TableBody>
            {rows.map((r) => (
              <TableRow key={r.id} hover>
                <TableCell component="th" scope="row">
                  {r.label}
                </TableCell>
                {columns.map((c) => {
                  const entry = cellEntry(r, c.id);
                  return (
                    <TableCell key={c.id}>
                      <MatrixCell
                        entry={entry}
                        value={entry ? get(entry.name) : undefined}
                        defaultValue={entry ? getDefault(entry.name) : undefined}
                        onChange={(value) => entry && set(entry.name, value)}
                        onReset={() => entry && reset(entry.name)}
                      />
                    </TableCell>
                  );
                })}
              </TableRow>
            ))}
          </TableBody>
        </Table>
      </TableContainer>
    </Stack>
  );
}
