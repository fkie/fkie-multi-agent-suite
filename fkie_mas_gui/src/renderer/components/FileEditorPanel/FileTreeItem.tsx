import TurnSlightLeftIcon from "@mui/icons-material/TurnSlightLeft";
import { Box, Stack, Tooltip, Typography } from "@mui/material";
import { blue } from "@mui/material/colors";
import { alpha, styled } from "@mui/material/styles";
import {
  TreeItem,
  TreeItemSlotProps,
  treeItemClasses,
  UseTreeItemContentSlotOwnProps,
  UseTreeItemIconContainerSlotOwnProps,
} from "@mui/x-tree-view";
import React, { useRef } from "react";
import { FileIcon } from "react-file-icon";

import { emitEditorSelectRange } from "@/renderer/components/layout/events";
import { useLoggingContext } from "@/renderer/hooks/useLoggingContext";
import { getFileExtension, getFileName } from "@/renderer/models";
import { TLaunchArg } from "@/types";
import fileIconStyles from "../../monaco/setup/FileIconStyles";
import { TLaunchIncludeItem } from "./types";

const FileTreeItemRoot = styled(TreeItem)(({ theme }) => ({
  color: theme.palette.text.secondary,
  [`& .${treeItemClasses.content}`]: {
    color: theme.palette.text.secondary,
    borderTopRightRadius: theme.spacing(2),
    borderBottomRightRadius: theme.spacing(2),
    paddingRight: theme.spacing(1),
    fontWeight: theme.typography.fontWeightMedium,
    "&.Mui-expanded": {
      fontWeight: theme.typography.fontWeightRegular,
    },
    "&:hover": {
      backgroundColor: theme.palette.action.hover,
    },
    "&.Mui-focused, &.Mui-selected, &.Mui-selected.Mui-focused": {
      backgroundColor: `var(--tree-view-bg-color, ${theme.palette.action.selected})`,
      color: "var(--tree-view-color)",
    },
    [`& .${treeItemClasses.label}`]: {
      fontWeight: "inherit",
      color: "inherit",
      padding: theme.spacing(0),
    },
    [`& .${treeItemClasses.iconContainer}`]: {
      marginLeft: 0,
      marginRight: 0,
      padding: theme.spacing(0),
      width: 10,
    },
  },
  [`& .${treeItemClasses.groupTransition}`]: {
    marginLeft: 12,
    paddingLeft: 5,
    borderLeft: `1px dashed ${alpha(theme.palette.text.primary, 0.4)}`,
  },
  ...theme.applyStyles("light", {
    color: theme.palette.grey[800],
  }),
}));

interface FileTreeItemProps {
  editorId: string;
  itemId: string;
  item: TLaunchIncludeItem;
  selected: boolean;
  modified: boolean;
  children: React.ReactNode;
}

export default function FileTreeItem(props: FileTreeItemProps): React.JSX.Element {
  const { editorId, itemId, item, selected, modified, ...children } = props;
  const logCtx = useLoggingContext();
  const fileExtension = getFileExtension(item.file.inc_path as string);

  const isEditorResolved = item.file.resolver === "editor";

  function getLabelSx(): object {
    const sx: Record<string, unknown> = { flexGrow: 1 };
    if (selected) {
      sx.textDecoration = "underline";
      sx.fontWeight = 600;
    }
    if (modified) {
      sx.fontStyle = "italic";
    }
    // entry was resolved by the editor only, the daemon does not know it
    if (isEditorResolved) {
      sx.fontStyle = "italic";
      sx.opacity = 0.85;
    }
    return sx;
  }

  // avoid selection if collapse icon was clicked
  const toggledRef = useRef(false);
  const handleContentClick: UseTreeItemContentSlotOwnProps["onClick"] = (event) => {
    event.defaultMuiPrevented = toggledRef.current;
    toggledRef.current = false;
  };

  const handleLabelClick: UseTreeItemContentSlotOwnProps["onClick"] = () => {};

  const handleIconContainerClick: UseTreeItemIconContainerSlotOwnProps["onClick"] = () => {
    toggledRef.current = true;
  };

  return (
    <FileTreeItemRoot
      itemId={itemId}
      slotProps={
        {
          label: { onClick: handleLabelClick },
          content: { onClick: handleContentClick },
          iconContainer: { onClick: handleIconContainerClick },
        } as TreeItemSlotProps
      }
      label={
        <Stack direction="column">
          <Stack spacing={0.5} direction="row" sx={{ alignItems: "center", marginLeft: 1 }}>
            <Box sx={{ mr: 0.2, width: 15, color: blue[700], flex: "none" }}>
              <FileIcon extension={fileExtension} radius={10} {...fileIconStyles[fileExtension]} sx={{ mr: 1 }} />
            </Box>

            <Tooltip
              title={
                !item.file.exists
                  ? "file not found"
                  : item.file.conditional_excluded
                    ? "file conditional not loaded"
                    : isEditorResolved
                      ? "resolved by editor, not confirmed by daemon"
                      : ""
              }
              placement="top"
              disableInteractive
            >
              <Typography
                noWrap
                variant="body2"
                sx={{
                  ...getLabelSx(),
                  color: !item.file.exists ? "red" : item.file.conditional_excluded ? "orange" : "",
                }}
                onClick={() => {
                  emitEditorSelectRange({
                    editorId: editorId,
                    filePath: item.file.inc_path,
                    fileRange: null,
                    launchArgs: item.file.args as TLaunchArg[],
                  });
                }}
                onDoubleClick={() => {
                  navigator.clipboard.writeText(item.file.inc_path);
                  logCtx.success(`${item.file.inc_path} copied!`, "", "path copied");
                }}
              >
                {modified && "* "}
                {`${getFileName(item.file.inc_path)}`}
              </Typography>
            </Tooltip>

            {item.file.line_number >= 0 && (
              <Tooltip title={"Show include definition in parent file"} placement="right" disableInteractive>
                <Typography
                  variant="caption"
                  sx={{ color: "inherit" }}
                  onClick={() => {
                    emitEditorSelectRange({
                      editorId: editorId,
                      filePath: item.file.path,
                      fileRange: {
                        startLineNumber: item.file.line_number,
                        endLineNumber: item.file.line_number,
                        startColumn: 0,
                        endColumn: 0,
                      },
                      launchArgs: [],
                    });
                  }}
                >
                  {/* [{labelLine}] */}
                  <TurnSlightLeftIcon fontSize="inherit" />
                </Typography>
              </Tooltip>
            )}
          </Stack>
        </Stack>
      }
      {...children}
    />
  );
}
