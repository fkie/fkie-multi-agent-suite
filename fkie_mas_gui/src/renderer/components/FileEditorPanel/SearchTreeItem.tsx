import { Stack, Typography } from "@mui/material";
import { styled } from "@mui/material/styles";
import {
  TreeItem,
  TreeItemSlotProps,
  treeItemClasses,
  UseTreeItemContentSlotOwnProps,
  UseTreeItemIconContainerSlotOwnProps,
} from "@mui/x-tree-view";
import React, { useRef } from "react";

const SearchTreeItemRoot = styled(TreeItem)(({ theme }) => ({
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
}));

interface SearchFileTreeItemProps {
  itemId: string;
  fileName: string;
  countChildren: number;
  children: React.ReactNode;
}

export function SearchFileTreeItem(props: SearchFileTreeItemProps): React.JSX.Element {
  const { itemId, fileName, countChildren, ...children } = props;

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
    <SearchTreeItemRoot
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
          <Stack spacing={1} direction="row" sx={{ alignItems: "center", marginLeft: 1 }}>
            <Typography variant="body2" sx={{ flexGrow: 1, fontSize: "0.8em", fontWeight: "inherit" }}>
              {fileName}
            </Typography>

            <Typography variant="caption" sx={{ color: "inherit" }}>
              [{countChildren}]
            </Typography>
          </Stack>
        </Stack>
      }
      style={{ marginTop: 1 }}
      {...children}
    />
  );
}

interface SearchResultTreeItemProps {
  itemId: string;
  lineNumber: number;
  lineText: string;
  onClick: () => void;
  children?: React.ReactNode;
}

export function SearchResultTreeItem(props: SearchResultTreeItemProps): React.JSX.Element {
  const { itemId, lineNumber, lineText, onClick = (): void => {}, ...children } = props;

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
    <SearchTreeItemRoot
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
          <Stack spacing={1} direction="row" sx={{ alignItems: "center" }}>
            <Typography variant="body2" sx={{ fontWeight: "inherit" }}>
              {lineNumber}
            </Typography>

            <Typography noWrap variant="caption" sx={{ color: "inherit" }}>
              {lineText}
            </Typography>
          </Stack>
        </Stack>
      }
      onClick={() => {
        onClick();
      }}
      {...children}
    />
  );
}
