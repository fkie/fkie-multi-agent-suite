import UndoIcon from "@mui/icons-material/Undo";
import { IconButton, Slider, Stack, Tooltip, Typography } from "@mui/material";
import React from "react";
import { SettingsWidgetProps, sameValue } from "./SettingsFields";

export default function FontSizeWidget({
  entries,
  get,
  getDefault,
  setDebounced,
  reset,
}: SettingsWidgetProps): React.JSX.Element {
  return (
    <Stack spacing={1}>
      {entries.map(({ name, param }) => {
        const changed = !sameValue(get(name), getDefault(name));
        return (
          <Stack key={name}>
            <Typography sx={{ fontWeight: "bold" }}>{param.label}</Typography>
            {param.description && <Typography sx={{ typography: "body2" }}>{param.description}</Typography>}
            <Stack direction="row" spacing={1} sx={{ alignItems: "center" }}>
              <Slider
                size="small"
                value={get(name) as number}
                min={param.min}
                max={param.max ?? 40}
                step={param.step ?? 1}
                valueLabelDisplay="auto"
                sx={{ maxWidth: "20em" }}
                onChange={(_event, v) => setDebounced(name, v as number, 500)}
              />
              {/* Space is reserved to avoid layout shifts */}
              <Tooltip title="Restore default value" placement="bottom" disableInteractive>
                <IconButton
                  size="small"
                  onClick={() => reset(name)}
                  sx={{ visibility: changed ? "visible" : "hidden" }}
                >
                  <UndoIcon fontSize="inherit" />
                </IconButton>
              </Tooltip>
            </Stack>
          </Stack>
        );
      })}
    </Stack>
  );
}
