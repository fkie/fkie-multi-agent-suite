import CloseIcon from "@mui/icons-material/Close";
import CropSquareIcon from "@mui/icons-material/CropSquare";
import FilterNoneIcon from "@mui/icons-material/FilterNone";
import MinimizeIcon from "@mui/icons-material/Minimize";
import PushPinIcon from "@mui/icons-material/PushPin";
import PushPinOutlinedIcon from "@mui/icons-material/PushPinOutlined";
import { Box, IconButton, Paper, Tooltip, Typography } from "@mui/material";
import type { Theme } from "@mui/material/styles";
import React from "react";
import type { TWindowState } from "../shared";

const DRAG = { WebkitAppRegion: "drag" } as React.CSSProperties;
const NO_DRAG = { WebkitAppRegion: "no-drag" } as React.CSSProperties;

export interface TitleBarProps {
  state: TWindowState;
  /** Icon URL shown on the left */
  icon: string;
  /** Centered title */
  title: string;
  /** Background color of the bar, e.g. slightly lighter (dark theme) or darker (light theme) than the paper */
  getBackground?: (theme: Theme) => string;
}

export function TitleBar({ state, icon, title, getBackground }: TitleBarProps): React.JSX.Element {
  const api = window.windowControls;

  return (
    <Paper
      square
      elevation={0}
      style={DRAG}
      sx={{
        position: "relative",
        display: "flex",
        alignItems: "center",
        justifyContent: "flex-end",
        height: 28,
        flexShrink: 0,
        userSelect: "none",
        bgcolor: (theme) => getBackground?.(theme) ?? theme.palette.background.paper,
      }}
    >
      {/* App icon on the left */}
      <Box
        component="img"
        src={icon}
        alt=""
        draggable={false}
        sx={{ position: "absolute", left: 8, width: 16, height: 16, pointerEvents: "none" }}
      />

      {/* Centered title: absolute, so the width of the buttons does not shift it */}
      <Typography
        variant="caption"
        noWrap
        sx={{
          position: "absolute",
          left: "50%",
          transform: "translateX(-50%)",
          maxWidth: "calc(100% - 320px)", // keep free space for the buttons on both sides
          pointerEvents: "none", // keep the drag area usable
        }}
      >
        {title}
      </Typography>
      <div style={NO_DRAG}>
        <Tooltip title={state.alwaysOnTop ? "Disable always on top" : "Keep on top"}>
          <IconButton
            size="small"
            color={state.alwaysOnTop ? "primary" : "default"}
            onClick={() => api?.setAlwaysOnTop(!state.alwaysOnTop)}
          >
            {state.alwaysOnTop ? <PushPinIcon fontSize="inherit" /> : <PushPinOutlinedIcon fontSize="inherit" />}
          </IconButton>
        </Tooltip>
        <IconButton size="small" onClick={() => api?.minimize()}>
          <MinimizeIcon fontSize="inherit" />
        </IconButton>
        <IconButton size="small" onClick={() => api?.toggleMaximize()}>
          {state.maximized ? <FilterNoneIcon fontSize="inherit" /> : <CropSquareIcon fontSize="inherit" />}
        </IconButton>
        <IconButton size="small" color="error" onClick={() => api?.close()}>
          <CloseIcon fontSize="inherit" />
        </IconButton>
      </div>
    </Paper>
  );
}
