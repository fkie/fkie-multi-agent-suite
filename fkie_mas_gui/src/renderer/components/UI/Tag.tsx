import { Chip, ChipPropsColorOverrides, Stack, Tooltip, Typography } from "@mui/material";
import { ResponsiveStyleValue } from "@mui/system";
import { OverridableStringUnion } from "@mui/types";

import CopyButton from "./CopyButton";

const chipDefaultColors = ["default", "primary", "secondary", "error", "info", "success", "warning"];

type TagColor =
  | OverridableStringUnion<
      "default" | "primary" | "secondary" | "error" | "info" | "success" | "warning",
      ChipPropsColorOverrides
    >
  | undefined;

interface TagProps {
  className?: string | undefined;
  title?: string | undefined;
  text: string;
  color?: string;
  copyButton?: string;
  copyButtonPrefix?: string;
  wrap?: boolean;
  direction?: ResponsiveStyleValue<"row" | "row-reverse" | "column" | "column-reverse"> | undefined;
  tooltip?: string | React.JSX.Element;
  onClick?: (event: React.MouseEvent) => void;
  onDoubleClick?: (event: React.MouseEvent) => void;
}

export default function Tag(props: TagProps): React.JSX.Element {
  const {
    className,
    title = "",
    text = "",
    color = "info",
    copyButton = "",
    copyButtonPrefix = "",
    wrap = true,
    direction = "row",
    tooltip = "",
  } = props;
  const isDefaultColor = chipDefaultColors.includes(color);

  const chipSX = {
    // fontSize: SettingsCtx.fontSize,
    height: "auto",
  };

  if (wrap) {
    chipSX["& .MuiChip-label"] = {
      display: "block",
      whiteSpace: "normal",
      wordWrap: "break-word",
    };
  }

  let newText = text;
  if (title) {
    newText = ` ${newText}`;
  }

  return (
    <Tooltip title={tooltip} disableInteractive>
      <Chip
        className={className}
        size="small"
        sx={{ ...chipSX, color: isDefaultColor ? (color as TagColor) : "default" }}
        style={isDefaultColor ? {} : { backgroundColor: color }}
        label={
          <Stack direction={direction} spacing="0.3em">
            <Typography variant="subtitle2" sx={{ fontWeight: "bold" }}>
              {title}
            </Typography>
            {copyButtonPrefix && <CopyButton value={copyButtonPrefix} fontSize="0.6em" />}
            <Typography variant="body2" align="justify" noWrap>
              {newText}
            </Typography>
            {copyButton && <CopyButton value={copyButton} fontSize="0.6em" />}
          </Stack>
        }
      />
    </Tooltip>
  );
}
