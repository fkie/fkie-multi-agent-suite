import CloseIcon from "@mui/icons-material/Close";
import CropSquareIcon from "@mui/icons-material/CropSquare";
import FilterNoneIcon from "@mui/icons-material/FilterNone";
import MinimizeIcon from "@mui/icons-material/Minimize";
import PushPinIcon from "@mui/icons-material/PushPin";
import PushPinOutlinedIcon from "@mui/icons-material/PushPinOutlined";
import { Box, darken, IconButton, lighten, Paper, type Theme, Tooltip, Typography } from "@mui/material";
import React from "react";

import { useDocumentTitle } from "@/renderer/hooks/useDocumentTitle";
import type { TWindowState } from "@/types";

const DRAG = { WebkitAppRegion: "drag" } as React.CSSProperties;
const NO_DRAG = { WebkitAppRegion: "no-drag" } as React.CSSProperties;

export const getChromeColor = (theme: Theme): string =>
  theme.palette.mode === "dark"
    ? lighten(theme.palette.background.paper, 0.08)
    : darken(theme.palette.background.paper, 0.06);

export default function TitleBar({ state, icon }: { state: TWindowState; icon: string }): React.JSX.Element {
  const api = window.windowControls;
  const title = useDocumentTitle();
  /** Slightly lighter (dark theme) or darker (light theme) than the paper background */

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
        bgcolor: getChromeColor,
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
