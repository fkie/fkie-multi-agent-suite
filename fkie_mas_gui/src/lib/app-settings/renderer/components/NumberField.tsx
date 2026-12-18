import KeyboardArrowDownIcon from "@mui/icons-material/KeyboardArrowDown";
import KeyboardArrowUpIcon from "@mui/icons-material/KeyboardArrowUp";
import {
  IconButton,
  InputAdornment,
  type InputBaseComponentProps,
  type OutlinedInputProps,
  Stack,
  TextField,
  type TextFieldProps,
} from "@mui/material";
import { type ReactNode, useState } from "react";

/** Props that are controlled by NumberField itself and therefore cannot be passed through. */
type OwnedProps =
  | "value"
  | "defaultValue"
  | "onChange"
  | "type"
  | "slotProps"
  | "multiline"
  | "rows"
  | "maxRows"
  | "select";

export type NumberFieldProps = Omit<TextFieldProps, OwnedProps> & {
  value: number | undefined;
  label?: string;
  onChange: (value: number) => void;
  /** Called with the final value: after a spinner click and when leaving an edited field. */
  onCommit?: (value: number) => void;
  min?: number;
  max?: number;
  step?: number;
  /** Only object form is supported for htmlInput/input. Other slots are passed through unchanged. */
  slotProps?: {
    htmlInput?: InputBaseComponentProps;
    input?: Partial<OutlinedInputProps>;
  } & Record<string, unknown>;
};

/** Number of decimals of the step, used to avoid floating point artifacts (0.1 + 0.2). */
function decimalsOf(step: number): number {
  return step.toString().split(".")[1]?.length ?? 0;
}

/** Number input with themed spin buttons instead of the native browser ones. */
export default function NumberField({
  value,
  label,
  onChange,
  onCommit,
  min,
  max,
  step = 1,
  slotProps,
  sx,
  onBlur,
  disabled,
  ...rest
}: NumberFieldProps) {
  // Text while typing, so the field can be emptied without storing 0 or NaN
  const [draft, setDraft] = useState<string | null>(null);

  const { htmlInput, input, ...otherSlots } = slotProps ?? {};
  const { endAdornment, sx: inputSx, ...otherInput } = input ?? {};
  const readOnly = otherInput.readOnly === true;
  const locked = disabled === true || readOnly;

  const clamp = (v: number): number =>
    Math.min(max ?? Number.POSITIVE_INFINITY, Math.max(min ?? Number.NEGATIVE_INFINITY, v));

  // A value outside of min/max (or missing) is not displayed: the field stays empty
  const hasValidValue =
    typeof value === "number" &&
    Number.isFinite(value) &&
    (min === undefined || value >= min) &&
    (max === undefined || value <= max);

  // Ignore a draft that is a valid number but differs from the value (value was changed from outside, e.g. reset)
  const activeDraft =
    draft !== null && draft.trim() !== "" && Number.isFinite(Number(draft)) && Number(draft) !== value ? null : draft;

  const apply = (v: number): void => {
    setDraft(null);
    onChange(v);
    onCommit?.(v);
  };

  const stepBy = (direction: 1 | -1): void => {
    if (!hasValidValue) {
      // Empty field: up starts at the lower bound, down at the upper bound
      apply(clamp(direction === 1 ? (min ?? 0) : (max ?? 0)));
      return;
    }
    apply(clamp(Number((value + direction * step).toFixed(decimalsOf(step)))));
  };

  const canIncrease = !locked && (!hasValidValue || max === undefined || value < max);
  const canDecrease = !locked && (!hasValidValue || min === undefined || value > min);

  const spinner: ReactNode = (
    <Stack>
      <IconButton
        size="small"
        tabIndex={-1}
        disabled={!canIncrease}
        onClick={() => stepBy(1)}
        sx={{ padding: 0, borderRadius: 0.5 }}
      >
        <KeyboardArrowUpIcon fontSize="small" />
      </IconButton>
      <IconButton
        size="small"
        tabIndex={-1}
        disabled={!canDecrease}
        onClick={() => stepBy(-1)}
        sx={{ padding: 0, borderRadius: 0.5 }}
      >
        <KeyboardArrowDownIcon fontSize="small" />
      </IconButton>
    </Stack>
  );

  // The cast is needed because TextFieldProps is a union over "variant"
  const textFieldProps = {
    size: "small",
    label: label,
    variant: "outlined",
    fullWidth: false,
    ...rest,
    disabled,
    type: "number",
    value: activeDraft ?? (hasValidValue ? value : ""),
    onChange: (e: React.ChangeEvent<HTMLInputElement | HTMLTextAreaElement>) => {
      const text = e.target.value;
      setDraft(text);
      // An empty string would become 0 with Number(), so check it explicitly
      if (text.trim() === "") return;
      const v = Number(text);
      if (Number.isFinite(v)) onChange(v);
    },
    onBlur: (e: React.FocusEvent<HTMLInputElement | HTMLTextAreaElement>) => {
      if (activeDraft !== null) {
        const v = Number(activeDraft);
        if (activeDraft.trim() !== "" && Number.isFinite(v)) {
          // Commit a clamped value when leaving the field
          const clamped = clamp(v);
          onChange(clamped);
          onCommit?.(clamped);
        } else if (hasValidValue) {
          // Empty draft: the previous value is shown again, commit that one
          onCommit?.(value);
        }
      }
      setDraft(null);
      onBlur?.(e);
    },
    // Own defaults first, so the caller's sx wins
    sx: [
      {
        margin: 0,
        marginRight: "0.5em",
        // Hide native spin buttons, the themed buttons are used instead
        "& input[type=number]": { MozAppearance: "textfield", appearance: "textfield" },
        "& input[type=number]::-webkit-inner-spin-button, & input[type=number]::-webkit-outer-spin-button": {
          WebkitAppearance: "none",
          margin: 0,
        },
      },
      ...(Array.isArray(sx) ? sx : [sx]),
    ],
    slotProps: {
      ...otherSlots,
      htmlInput: { min, max, step, ...htmlInput },
      input: {
        ...otherInput,
        sx: [{ paddingRight: 0.5 }, ...(Array.isArray(inputSx) ? inputSx : [inputSx])],
        endAdornment: (
          <InputAdornment position="end" sx={{ marginLeft: 0 }}>
            {endAdornment}
            {spinner}
          </InputAdornment>
        ),
      },
    },
  } as TextFieldProps;

  return <TextField {...textFieldProps} />;
}
