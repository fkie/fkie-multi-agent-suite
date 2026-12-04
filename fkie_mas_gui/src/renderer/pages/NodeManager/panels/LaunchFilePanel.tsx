import ChevronRightIcon from "@mui/icons-material/ChevronRight";
import ExpandMoreIcon from "@mui/icons-material/ExpandMore";
import { Alert, AlertTitle, Box, Chip, ListItem, ListItemButton, ListItemText, Stack, Typography } from "@mui/material";
import { SimpleTreeView, TreeItem } from "@mui/x-tree-view";
import { List, type RowComponentProps } from "react-window";

import { useSetting } from "@/renderer/hooks/useSetting";
import { LaunchContent, LaunchNodeInfo } from "@/renderer/models";

type NodeRowProps = {
  nodes: LaunchNodeInfo[];
};

// Defined outside of the component to keep a stable identity between renders
function NodeRow({ index, style, ariaAttributes, nodes }: RowComponentProps<NodeRowProps>): React.JSX.Element {
  // Guard against an out-of-range index
  const node = nodes[index];
  if (!node) return <div style={style} {...ariaAttributes} />;

  return (
    <ListItem style={style} component="div" disablePadding dense disableGutters {...ariaAttributes}>
      <ListItemButton dense disableGutters>
        <ListItemText primary={node.node_name} />
      </ListItemButton>
    </ListItem>
  );
}

type TComposableNodes = {
  manager: string;
  nodes: string[];
};

interface LaunchFilePanelProps {
  launchContent: LaunchContent;
}

export default function LaunchFilePanel(props: LaunchFilePanelProps): React.JSX.Element {
  const { launchContent } = props;

  const [backgroundColor] = useSetting<string>("backgroundColor");
  const nodes: LaunchNodeInfo[] = launchContent.nodes?.filter((e) => !e.composable_container) || [];
  const composableNodes: TComposableNodes[] = (launchContent.nodes || [])
    .filter((e: LaunchNodeInfo) => e.composable_container && e.composable_container !== e.node_name)
    .reduce((tree: TComposableNodes[], composableNode: LaunchNodeInfo) => {
      const manager = tree.find((n) => n.manager && n.manager === composableNode.composable_container);
      if (manager) {
        manager.nodes.push(composableNode.node_name as string);
      } else {
        tree.push({
          manager: composableNode.composable_container,
          nodes: [composableNode.node_name],
        } as TComposableNodes);
      }
      return tree;
    }, []);

  const chipSX = {
    // fontSize: SettingsCtx.fontSize,
    height: "auto",
    "& .MuiChip-label": {
      display: "block",
      whiteSpace: "normal",
    },
  };

  return (
    <Box
      // width="100%"
      sx={{ height: "100%", overflow: "auto", backgroundColor: backgroundColor }}
    >
      <Stack spacing={1}>
        <Stack direction="row" spacing={1}>
          {launchContent.host && launchContent.host.length > 0 && (
            <Chip
              size="small"
              label={
                <>
                  <strong>Host</strong>
                  {`  ${launchContent.host}  `}
                </>
              }
              sx={{ ...chipSX, color: "default" }}
            />
          )}

          {launchContent.host && launchContent.host.length > 0 && (
            <Chip
              size="small"
              sx={{ ...chipSX, color: "default" }}
              label={
                <>
                  <strong>MasterURI</strong>
                  {`  ${launchContent.masteruri}  `}
                </>
              }
            />
          )}
        </Stack>

        <Typography variant="body1">
          <strong>Path</strong>
          {`  ${launchContent.path}  `}
        </Typography>

        {/* TODO: Fix and add arguments of the launch file */}

        <Typography variant="body1">Arguments {`[${(launchContent.args || []).length}]`}</Typography>

        {launchContent?.args && launchContent.args.length > 0 && (
          <SimpleTreeView
            aria-label="file system navigator"
            slots={{ collapseIcon: ExpandMoreIcon, expandIcon: ChevronRightIcon }}
          >
            {launchContent.args.map((arg) => {
              return (
                <TreeItem key={`${arg.name}_${arg.name}`} itemId={arg.name} label={`${arg.name}: [${arg.value}]`} />
              );
            })}
          </SimpleTreeView>
        )}

        {launchContent && composableNodes.length > 0 && (
          <>
            <Typography variant="body1">Nodelets {`[${composableNodes.length}]`}</Typography>
            <SimpleTreeView
              aria-label="file system navigator"
              slots={{ collapseIcon: ExpandMoreIcon, expandIcon: ChevronRightIcon }}
            >
              {composableNodes.map((composableNode) => {
                return (
                  <TreeItem itemId={composableNode.manager} label={composableNode.manager} key={composableNode.manager}>
                    {composableNode.nodes.map((node) => {
                      return <TreeItem itemId={node} label={node} key={node} />;
                    })}
                  </TreeItem>
                );
              })}
            </SimpleTreeView>
          </>
        )}

        {launchContent && nodes.length > 0 && (
          <>
            <Typography variant="body1">Nodes {`[${nodes.length}]`}</Typography>
            <Box sx={{ width: "100%", height: 150 }}>
              <List
                rowComponent={NodeRow}
                rowCount={nodes.length}
                rowHeight={30}
                rowProps={{ nodes }}
                style={{ height: 150, width: "100%" }}
              />
            </Box>
          </>
        )}

        <Typography variant="body1">Parameters {`[${(launchContent.parameters || []).length}]`}</Typography>
      </Stack>

      {!launchContent && (
        <Alert severity="error" style={{ minWidth: 0 }}>
          <AlertTitle>Invalid Launch file</AlertTitle>
        </Alert>
      )}
    </Box>
  );
}
